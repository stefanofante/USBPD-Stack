/**
 * @file ptn5110.cpp
 * @brief Translate NXP PD engine events and commands to the shared C++ port API.
 *
 * The SDK may borrow VDM payload pointers until the command completes. Responder data is
 * kept in the instance through actual transmit completion. Run poll and commands in one task.
 */
#include "usbpd/ptn5110.hpp"
#include "usb_pd_interface.h"
#include "usb_pd_phy.h"

#if PD_CONFIG_TARGET_ARDUINO
#include "port/arduino/usb_pd_port_arduino.h"
#endif

namespace usbpd
{
Ptn5110::Ptn5110(pd_phy_config_t& phy, Ptn5110Board board, DisplayPortHardware* dp,
                 AlternateModeBackends extra)
    : AlternateModePolicy(dp, extra), phy_(phy), board_(board)
{
}

Ptn5110::~Ptn5110()
{
    if (!handle_)
        return;
    resetModes();
    powerPath(false, false);
    PD_InstanceDeinit(handle_);
}

bool Ptn5110::start(Identity identity)
{
    if (handle_ || identity.chip != Chip::Ptn5110 || !board_.millis ||
        board_.milliamps < 10 || board_.milliamps > 3000 ||
        (board_.source && !board_.source5v))
        return false;

    phy_.slaveAddress = identity.address;
    pdo_ = (100u << 10) | (board_.milliamps / 10u);
    power_.typecRole = board_.source ? kPowerConfig_SourceOnly : kPowerConfig_SinkOnly;
    power_.dataFunction = board_.source ? kDataConfig_DFP : kDataConfig_UFP;
    power_.typecSrcCurrent = board_.milliamps >= 3000 ? kCurrent_3A :
                            board_.milliamps >= 1500 ? kCurrent_1A5 : kCurrent_StdUSB;
    power_.vconnSupported = board_.source;
    if (board_.source)
    {
        power_.sourceCaps = &pdo_;
        power_.sourceCapCount = 1;
    }
    else
    {
        power_.sinkCaps = &pdo_;
        power_.sinkCapCount = 1;
    }

    config_ = {kDeviceType_NormalPowerPort, kPD_PhyPTN5110, &phy_, &power_};
    static pd_power_handle_callback_t callbacks = [] {
        pd_power_handle_callback_t table{};
        table.PD_SrcTurnOnTypeCVbus = sourceDefault;
        table.PD_SrcTurnOnRequestVbus = sourceRequested;
        table.PD_SrcTurnOffVbus = sourceOff;
        table.PD_SnkDrawTypeCVbus = sinkDefault;
        table.PD_SnkDrawRequestVbus = sinkRequested;
        table.PD_SnkStopDrawVbus = sinkOff;
        return table;
    }();
    return PD_InstanceInit(&handle_, callback, &callbacks, this, &config_) == kStatus_PD_Success;
}

State Ptn5110::state() const
{
    if (!handle_)
        return {};
    const auto& instance = *static_cast<const pd_instance_t*>(handle_);
    return {bool(instance.isConnected), bool(instance.isConnected && instance.psmExplicitContractExisted),
            instance.curPowerRole == kPD_PowerRoleSource, instance.curDataRole == kPD_DataRoleDFP,
            instance.ccUsed == kPD_CC2};
}

void Ptn5110::poll()
{
    if (!handle_)
        return;
#if PD_CONFIG_TARGET_ARDUINO
    PD_PortArduino_TaskTick();
#endif
    PD_InstanceTask(handle_);
    const auto link = state();
    if (!link.attached || (hadContract_ && (!link.contracted || link.dfp != previousDfp_)))
    {
        resetModes();
        pendingHeader_ = 0;
        recovery_ = false;
        cableResponded_ = false;
        cableTries_ = 0;
        cableAttemptAt_ = 0;
        if (!link.attached)
            sinkRequest_ = 0;
    }
    hadContract_ = link.contracted;
    previousDfp_ = link.dfp;
    if (pendingHeader_ && modeTime() - pendingSince_ >= modeQueueDeadlineMs)
    {
        // A failed native command may omit the VDM result. Retire the shared transaction.
        pd_svdm_command_result_t timeout{};
        timeout.vdmHeader.structuredVdmHeaderVal = pendingHeader_;
        timeout.vdmCommand = uint8_t(pendingHeader_ & 31u);
        timeout.vdoSop = uint8_t(pendingSop_);
        timeout.vdmCommandResult = kCommandResult_Error;
        completeMode(false, timeout);
    }
    if (recovery_)
    {
        if (link.contracted && PD_Command(handle_, PD_DPM_CONTROL_HARD_RESET, nullptr) == kStatus_PD_Success)
            recovery_ = false;
        return;
    }
    if (link.contracted)
        tickModes();
}

ModeLink Ptn5110::modeLink() const
{
    if (!handle_)
        return {};
    const auto& instance = *static_cast<const pd_instance_t*>(handle_);
    const auto port = state();
    ModeLink link{};
    link.contracted = port.contracted;
    link.dfp = port.dfp;
    link.flipped = port.reversed;
    link.busy = pendingHeader_ != 0 || instance.commandProcessing != PD_DPM_INVALID;
    link.ready = (instance.psmCurState == PSM_PE_SRC_READY || instance.psmCurState == PSM_PE_SNK_READY) &&
                 instance.commandProcessing == PD_DPM_INVALID;
    link.vconn = instance.psmPresentlyVconnSource;
    link.entered = entered_;
    link.cableResponded = cableResponded_;
    link.cableRetryAvailable = cableTries_ < 6; // At most six requests with three wire transmissions each.
    link.cableAttemptAllowed = !cableTries_ || modeTime() - cableAttemptAt_ >= 50;
    link.doublePrime = PD_CONFIG_CABLE_COMMUNICATION_ENABLE != 0;
    link.reply = lastReply_;
    return link;
}

bool Ptn5110::supportsMode(AlternateMode mode) const
{
    return mode != AlternateMode::None && mode != AlternateMode::Application &&
           (mode != AlternateMode::Thunderbolt3 || PD_CONFIG_CABLE_COMMUNICATION_ENABLE);
}

bool Ptn5110::sendMode(ModeSop sop, uint8_t command, uint16_t svid, uint8_t index,
                       AlternateModeEnter data)
{
    if (!handle_ || pendingHeader_)
        return false;
    static constexpr pd_command_t standard[] = {
        PD_DPM_CONTROL_DISCOVERY_IDENTITY, PD_DPM_CONTROL_DISCOVERY_SVIDS,
        PD_DPM_CONTROL_DISCOVERY_MODES, PD_DPM_CONTROL_ENTER_MODE,
        PD_DPM_CONTROL_EXIT_MODE, PD_DPM_CONTROL_SEND_ATTENTION
    };
    const auto sdkCommand = command >= 1 && command <= 6 ?
                            standard[command - 1] : PD_DPM_SEND_VENDOR_STRUCTURED_VDM;
    pd_svdm_command_param_t request{};
    request.vdmSop = static_cast<uint8_t>(sop);
    request.vdmHeader.bitFields.command = command;
    request.vdmHeader.bitFields.SVID = svid;
    request.vdmHeader.bitFields.objPos = index;
    request.vendorVDMNeedResponse = command != modeAttention;
    if (data.hasVdo)
    {
        pendingVdo_ = data.vdo;
        request.vdoData = &pendingVdo_;
        request.vdoCount = 1;
    }
    if (PD_Command(handle_, sdkCommand, &request) != kStatus_PD_Success)
        return false;

    pendingHeader_ = request.vdmHeader.structuredVdmHeaderVal;
    pendingSop_ = sop;
    pendingSince_ = modeTime();
    if (sop == ModeSop::Cable && command == modeDiscoverIdentity)
    {
        ++cableTries_;
        cableAttemptAt_ = modeTime();
    }
    return true;
}

bool Ptn5110::ownsDp(uint16_t svid) const
{
    return (svid == modeDisplayPortSvid && alternateModeOwner() == AlternateMode::DisplayPort) ||
           (svid == modeVirtualLinkSvid && alternateModeOwner() == AlternateMode::VirtualLink);
}

bool Ptn5110::replyMode(uint32_t header, bool ack, uint32_t vdo)
{
    if (!responder_ || responder_->vdmHeader.structuredVdmHeaderVal != header)
        return false;
    responder_->vdoData = words_;
    words_[0] = vdo;
    responder_->vdoCount = ack && (header & 31u) == modeDpStatus ? 1 : 0;
    responder_->requestResultStatus = ack ? kCommandResult_VDMACK : kCommandResult_VDMNAK;
    return true;
}

void Ptn5110::receiveMode(pd_svdm_command_request_t& request)
{
    if (request.vdoSop != kPD_MsgSOP)
        return;
    const auto header = request.vdmHeader;
    const auto command = header.bitFields.command;
    const auto svid = static_cast<uint16_t>(header.bitFields.SVID);
    const auto position = static_cast<uint8_t>(header.bitFields.objPos);
    const auto count = request.vdoCount;
    const auto vdo = count && request.vdoData ? request.vdoData[0] : 0;
    const bool dp = svid == modeDisplayPortSvid || svid == modeVirtualLinkSvid;
    request.requestResultStatus = kCommandResult_VDMNAK;
    request.vdoCount = 0;
    request.vdoData = words_;
    bool ack = false;
    switch (command)
    {
        case modeDiscoverIdentity:
            if (!count && svid == modeUsbIfSvid && board_.identityVdos &&
                board_.identityCount >= 3 && board_.identityCount <= 6)
            {
                for (unsigned i = 0; i < board_.identityCount; ++i)
                    words_[i] = board_.identityVdos[i];
                if (modeSvids().count)
                    words_[0] |= 1u << 26;
                else
                    words_[0] &= ~(1u << 26);
                request.vdoCount = board_.identityCount;
                ack = true;
            }
            break;
        case modeDiscoverSvids:
        {
            if (count || svid != modeUsbIfSvid)
                break;
            const auto response = modeSvids();
            const unsigned count = response.count <= 12U ? response.count : 12U;
            const unsigned words = count == 12U ? 6U : count / 2U + 1U;
            for (unsigned index = 0; index < 6U && index < words; ++index)
            {
                const unsigned first = index * 2U;
                const uint16_t high = first < count ? response.svids[first] : 0U;
                const uint16_t low = first + 1U < count ? response.svids[first + 1U] : 0U;
                words_[index] = uint32_t(high) << 16 | low;
            }
            request.vdoCount = uint8_t(words);
            ack = count != 0U;
            break;
        }
        case modeDiscoverModes:
        {
            if (count)
                break;
            const auto response = modeObjects(svid);
            if (response.count)
            {
                words_[0] = response.words[0];
                request.vdoCount = 1;
                ack = true;
            }
            break;
        }
        case modeEnter:
            ack = dp ? count == 0 && onDisplayPortEntry(position, svid) :
                       count <= 1 && onAlternateEntry(svid, position, {vdo, count == 1});
            break;
        case modeExit:
            ack = !count && (dp ? ownsDp(svid) && onDisplayPortExit(position) :
                             onAlternateExit(svid, position));
            break;
        case modeAttention:
        case modeDpStatus:
        case modeDpConfigure:
            if (dp && count == 1 && position > 0 && position < 7)
            {
                responder_ = &request;
                onDisplayPortVdm(header.structuredVdmHeaderVal, vdo, false);
                responder_ = nullptr;
            }
            return;
        default:
            return;
    }
    if (ack)
        request.requestResultStatus = kCommandResult_VDMACK;
}

void Ptn5110::completeMode(bool success, const pd_svdm_command_result_t& result)
{
    // SVID, object position and command identify the exchange on the pending SOP.
    constexpr uint32_t exchangeMask = 0xffff071fu;
    if (!pendingHeader_ || (pendingHeader_ & 31u) != result.vdmCommand ||
        result.vdoSop != uint8_t(pendingSop_) ||
        ((pendingHeader_ ^ result.vdmHeader.structuredVdmHeaderVal) & exchangeMask) != 0U)
        return;

    const auto request = pendingHeader_;
    const auto sop = pendingSop_;
    const auto svid = uint16_t(request >> 16);
    const auto index = uint8_t((request >> 8) & 7);
    const auto command = uint8_t(request & 31);
    const uint8_t count = success && result.vdoData && result.vdoCount <= 6 ? result.vdoCount : 0;
    const auto* words = result.vdoData;
    pendingHeader_ = 0;
    lastReply_ = success ? ModeReply::Ack :
                 result.vdmCommandResult == kCommandResult_VDMNAK ? ModeReply::Nak :
                 result.vdmCommandResult == kCommandResult_VDMBUSY ? ModeReply::Busy : ModeReply::Timeout;
    switch (command)
    {
        case modeDiscoverIdentity:
        {
            ModeIdentity identity{};
            if (count >= 3)
            {
                identity.modal = ((words[0] >> 26) & 1u) != 0;
                if (sop == ModeSop::Cable)
                {
                    const auto type = (words[0] >> 27) & 7u;
                    identity.passiveCable = type == 3;
                    identity.activeCable = type == 4;
                    identity.hasCable = count >= 4;
                    if (identity.hasCable)
                    {
                        identity.speed = words[3] & 7u;
                        identity.secondPlug = (words[3] & 8u) != 0;
                    }
                    cableResponded_ = true;
                }
            }
            modeIdentity(success && count >= 3, sop, identity);
            break;
        }
        case modeDiscoverSvids:
        {
            ModeSvids response{};
            for (unsigned i = 0; i < count; ++i)
            {
                response.svids[response.count++] = uint16_t(words[i] >> 16);
                response.svids[response.count++] = uint16_t(words[i]);
            }
            modeSvidResult(success, sop, response);
            break;
        }
        case modeDiscoverModes:
        {
            ModeObjects response{};
            response.svid = svid;
            for (unsigned i = 0; i < count; ++i)
                response.words[response.count++] = words[i];
            modeObjectsResult(success, sop, response);
            break;
        }
        case modeEnter:
        case modeExit:
            if (ownsDp(svid))
                onDisplayPortModeResult(command == modeEnter, success, index);
            else
                onAlternateModeResult(svid, index, command == modeEnter, success);
            break;
        case modeAttention:
            if (ownsDp(svid))
                onDisplayPortMessageSent(command, index, success);
            break;
        case modeDpStatus:
        case modeDpConfigure:
            if (ownsDp(svid))
            {
                const bool valid = success && count == (command == modeDpStatus ? 1 : 0);
                onDisplayPortVdm(request | (uint32_t(valid ? ModeReply::Ack : ModeReply::Nak) << 6),
                                 count ? words[0] : 0, lastReply_ == ModeReply::Timeout);
            }
            break;
    }
}

void Ptn5110::sentMode(const pd_svdm_sent_t& sent)
{
    const auto svid = uint16_t(sent.header >> 16);
    const auto command = uint8_t(sent.header & 31);
    const auto index = uint8_t((sent.header >> 8) & 7);
    if (ownsDp(svid))
        onDisplayPortMessageSent(command, index, sent.success);
    else if (command == modeEnter || command == modeExit)
        onAlternateMessageSent(svid, command, sent.success);
}

pd_status_t Ptn5110::callback(void* context, uint32_t event, void* data)
{
    auto& self = *static_cast<Ptn5110*>(context);
    switch (event)
    {
        case PD_DPM_SNK_RECEIVE_PARTNER_SRC_CAP:
        {
            const auto& cap = *static_cast<const pd_capabilities_t*>(data);
            self.sinkRequest_ = cap.capabilitiesCount && cap.capabilities ?
                fixed5vRequest(cap.capabilities[0], self.board_.milliamps) : 0;
            break;
        }
        case PD_DPM_SNK_GET_RDO:
            static_cast<pd_rdo_t*>(data)->rdoVal = self.sinkRequest_;
            return self.sinkRequest_ ? kStatus_PD_Success : kStatus_PD_Error;
        case PD_DPM_SRC_RDO_REQUEST:
        {
            auto& request = *static_cast<pd_negotiate_power_request_t*>(data);
            const auto current = self.board_.milliamps / 10u;
            request.negotiateResult = request.rdo.bitFields.objectPosition == 1 &&
                request.rdo.bitFields.operateValue <= current &&
                request.rdo.bitFields.maxOrMinOperateValue <= current ?
                kCommandResult_Accept : kCommandResult_Reject;
            break;
        }
        case PD_DPM_STRUCTURED_VDM_REQUEST:
            self.receiveMode(*static_cast<pd_svdm_command_request_t*>(data));
            break;
        case PD_DPM_STRUCTURED_VDM_SUCCESS:
        case PD_DPM_STRUCTURED_VDM_FAIL:
            self.completeMode(event == PD_DPM_STRUCTURED_VDM_SUCCESS,
                              *static_cast<pd_svdm_command_result_t*>(data));
            break;
        case PD_DPM_STRUCTURED_VDM_ACK_SENT:
            self.sentMode(*static_cast<pd_svdm_sent_t*>(data));
            break;
        default:
            break;
    }
    return kStatus_PD_Success;
}

pd_status_t Ptn5110::powerPath(bool source, bool sink)
{
    if (!source)
    {
        const bool supplyOff = !board_.source5v || board_.source5v(false);
        pd_ptn5110_ctrl_pin_t target{0, uint8_t(sink && supplyOff)};
        const auto status = PD_Control(handle_, PD_CONTROL_PHY_POWER_PIN, &target);
        return supplyOff ? status : kStatus_PD_Error;
    }

    pd_ptn5110_ctrl_pin_t off{};
    if (!board_.source5v || !board_.source5v(true))
    {
        (void)PD_Control(handle_, PD_CONTROL_PHY_POWER_PIN, &off);
        if (board_.source5v)
            (void)board_.source5v(false);
        return kStatus_PD_Error;
    }

    pd_ptn5110_ctrl_pin_t enable{1, 0};
    const auto status = PD_Control(handle_, PD_CONTROL_PHY_POWER_PIN, &enable);
    if (status != kStatus_PD_Success)
    {
        (void)PD_Control(handle_, PD_CONTROL_PHY_POWER_PIN, &off);
        (void)board_.source5v(false);
    }
    return status;
}

pd_status_t Ptn5110::sourceDefault(void* context, uint8_t)
{
    return static_cast<Ptn5110*>(context)->powerPath(true, false);
}

pd_status_t Ptn5110::sourceRequested(void* context, pd_rdo_t)
{
    return static_cast<Ptn5110*>(context)->powerPath(true, false);
}

pd_status_t Ptn5110::sourceOff(void* context, uint8_t)
{
    return static_cast<Ptn5110*>(context)->powerPath(false, false);
}

pd_status_t Ptn5110::sinkDefault(void* context, uint8_t, uint8_t)
{
    return static_cast<Ptn5110*>(context)->powerPath(false, true);
}

pd_status_t Ptn5110::sinkRequested(void* context, pd_rdo_t)
{
    return static_cast<Ptn5110*>(context)->powerPath(false, true);
}

pd_status_t Ptn5110::sinkOff(void* context, uint8_t)
{
    return static_cast<Ptn5110*>(context)->powerPath(false, false);
}
}
