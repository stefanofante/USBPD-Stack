/**
 * @file fusb302_modes.cpp
 * @brief Adapt onsemi payloads, link state and VDM transactions to the common C++ mode policy.
 */

#if defined(USBPD_ENABLE_FUSB302B)
#include "usbpd/fusb302_modes.hpp"

extern "C"
{
#include "core.h"
}

namespace
{
/**
 * @brief Recognize Hard Reset and Transition to Default policy states on either power role.
 * @param[in] port Bound port whose PolicyState is examined.
 * @return True during Hard Reset or Transition to Default for either power role.
 */
bool hardResetInProgress(const Port_t* port)
{
    switch (port->PolicyState)
    {
        case peSourceHardReset:
        case peSourceSendHardReset:
        case peSourceTransitionDefault:
        case peSinkHardReset:
        case peSinkSendHardReset:
        case peSinkTransitionDefault:
            return true;
        default:
            return false;
    }
}
}



Fusb302Modes::Fusb302Modes(Fusb302Transport transport, DisplayPortHardware* dp,
                           AlternateModeBackends extra, bool captive)
    : AlternateModePolicy(dp, extra, captive), transport_(transport)
{
}

bool Fusb302Modes::connected() const
{
    return port_ && port_->USBPDActive && port_->PolicyHasContract &&
           port_->CCPin != CCNone && !hardResetInProgress(port_);
}

Fusb302Transport fusb302Transport()
{
    return {platform_get_system_time, core_send_hard_reset, DPM_Retries,
            requestDiscoverIdentity, requestDiscoverSvids, requestDiscoverModes,
            requestEnterModeWithVdo, requestExitMode, requestSendAttentionWithVdo,
            requestEnterMode, requestDisplayPortVdm, replyDisplayPortVdm, requestDisplayPortVdmForSvid};
}

ModeLink Fusb302Modes::modeLink() const
{
    if (!port_)
        return {};
    ModeLink link{};
    link.contracted = connected();
    link.dfp = port_->PolicyIsDFP;
    link.flipped = port_->CCPin == CC2;
    link.ready = (port_->PolicyState == peSourceReady || port_->PolicyState == peSinkReady) &&
                 (port_->PolicyIsSource || port_->PdRevSop < USBPDSPECREV3p0 ||
                  port_->SinkCurrent == utcc3p0A);
    link.busy = port_->sendingVdmData || port_->vdm_expectingresponse;
    link.entered = port_->mode_entered;
    link.vconn = port_->IsVCONNSource;
    link.cableResponded = port_->cable_identity_good_crc;
    link.cableAttemptAllowed = !port_->discoverIdCounter ||
                               transport_.now() - port_->cable_identity_sent_at >= tDiscoverIdentity;
    link.cableRetryAvailable = port_->discoverIdCounter +
                               transport_.cableRetries(port_, SOP_TYPE_SOP1) + 1 <= nDiscoverIdentityCount;
    link.doublePrime = SOP_PP_Capable;
    link.reply = static_cast<ModeReply>(port_->vdm_response_type);
    return link;
}

bool Fusb302Modes::sendMode(ModeSop destination, uint8_t command, uint16_t svid, uint8_t index,
                           AlternateModeEnter data)
{
    const auto sop = static_cast<SopType>(destination);
    switch (command)
    {
        case modeDiscoverIdentity: return transport_.discoverIdentity(port_, sop) == FSC_SUCCESS;
        case modeDiscoverSvids: return transport_.discoverSvids(port_, sop) == FSC_SUCCESS;
        case modeDiscoverModes: return transport_.discoverModes(port_, sop, svid) == FSC_SUCCESS;
        case modeEnter:
            if (data.hasVdo)
                return transport_.enterMode(port_, sop, svid, index, data.vdo) == FSC_SUCCESS;
            return transport_.enterModeWithoutVdo(port_, sop, svid, index) == FSC_SUCCESS;
        case modeExit: return transport_.exitMode(port_, sop, svid, index) == FSC_SUCCESS;
        default:
            if (transport_.displayPortRequestForSvid)
                return transport_.displayPortRequestForSvid(port_, svid, command, index, data.vdo) == FSC_SUCCESS;
            return svid == DP_SID && transport_.displayPortRequest &&
                   transport_.displayPortRequest(port_, command, index, data.vdo) == FSC_SUCCESS;
    }
}

bool Fusb302Modes::replyMode(uint32_t header, bool ack, uint32_t vdo)
{
    return transport_.displayPortReply &&
           transport_.displayPortReply(port_, header, ack, vdo) == FSC_SUCCESS;
}

void Fusb302Modes::setModeEntered(bool entered)
{
    if (port_)
        port_->mode_entered = entered;
}

bool Fusb302Modes::supportsMode(AlternateMode mode) const
{
    if (!transport_.enterModeWithoutVdo)
        return false;
    if (mode == AlternateMode::DisplayPort || mode == AlternateMode::VirtualLink)
        return transport_.displayPortReply && (transport_.displayPortRequestForSvid ||
               (mode == AlternateMode::DisplayPort && transport_.displayPortRequest));
    return true;
}


bool Fusb302Modes::bind(Port_t& port, Identity identity)
{
    if (port.vdmm.app_context || port_)
        return false;

    port_ = &port;
    identity_ = identity;
    port.AutoModeEntryEnabled = FALSE;
    port.svid_enable = port.mode_enable = modeSvids().count != 0;
    port.vdmm.app_context = this;
    port.vdmm.managed_mode = [](Port_t* native, FSC_U16 svid) -> FSC_BOOL {
        return static_cast<Fusb302Modes*>(native->vdmm.app_context)->handlesAlternateSvid(svid);
    };
    port.vdmm.req_id_info = [](Port_t* native) {
        auto& self = *static_cast<Fusb302Modes*>(native->vdmm.app_context);
        auto id = self.identity_;
        id.nack = id.id_header.usb_vid == 0;
        id.id_header.modal_op_supported = self.modeSvids().count != 0;
        return id;
    };
    port.vdmm.req_svid_info = [](Port_t* native) {
        const auto page = static_cast<Fusb302Modes*>(native->vdmm.app_context)->modeSvids();
        SvidInfo reply{};
        reply.num_svids = page.count;
        reply.nack = page.count == 0;
        for (unsigned i = 0; i < page.count; ++i)
            reply.svids[i] = page.svids[i];
        return reply;
    };
    port.vdmm.req_modes_info = [](Port_t* native, FSC_U16 svid) {
        const auto page = static_cast<Fusb302Modes*>(native->vdmm.app_context)->modeObjects(svid);
        ModesInfo reply{};
        reply.svid = svid;
        reply.num_modes = page.count;
        reply.nack = page.count == 0;
        for (unsigned i = 0; i < page.count; ++i)
            reply.modes[i] = page.words[i];
        return reply;
    };
    port.vdmm.inform_id = [](Port_t* native, FSC_BOOL success, SopType sop, Identity id) {
        const ModeIdentity identity{
            bool(id.id_header.modal_op_supported),
            id.id_header.product_type_ufp == PASSIVE_CABLE,
            id.id_header.product_type_ufp == ACTIVE_CABLE,
            bool(id.has_cable_vdo),
            bool(id.cable_vdo.sop2_presence),
            uint8_t(id.cable_vdo.usb_ss_supp)
        };
        static_cast<Fusb302Modes*>(native->vdmm.app_context)->modeIdentity(
            success, static_cast<ModeSop>(sop), identity);
    };
    port.vdmm.inform_svids = [](Port_t* native, FSC_BOOL success, SopType sop, SvidInfo info) {
        ModeSvids page{};
        for (unsigned i = 0; i < info.num_svids && i < MAX_NUM_SVIDS; ++i)
            page.svids[page.count++] = info.svids[i];
        static_cast<Fusb302Modes*>(native->vdmm.app_context)->modeSvidResult(
            success, static_cast<ModeSop>(sop), page);
    };
    port.vdmm.inform_modes = [](Port_t* native, FSC_BOOL success, SopType sop, ModesInfo info) {
        ModeObjects page{};
        page.svid = info.svid;
        for (unsigned i = 0; i < info.num_modes && i < NUM_VDM_MODES; ++i)
            page.words[page.count++] = info.modes[i];
        static_cast<Fusb302Modes*>(native->vdmm.app_context)->modeObjectsResult(
            success, static_cast<ModeSop>(sop), page);
    };
    port.vdmm.req_mode_entry = [](Port_t* native, FSC_U16 svid, FSC_U32 index) -> FSC_BOOL {
        auto& self = *static_cast<Fusb302Modes*>(native->vdmm.app_context);
        return svid == DP_SID || svid == VLINK_SID ? self.onDisplayPortEntry(index, svid) :
                                                    self.onAlternateEntry(svid, index, {});
    };
    port.vdmm.req_mode_entry_with_vdo = [](Port_t* native, FSC_U16 svid, FSC_U8 index,
                                          FSC_U32 vdo) -> FSC_BOOL {
        auto& self = *static_cast<Fusb302Modes*>(native->vdmm.app_context);
        return self.onAlternateEntry(svid, index, {vdo, true});
    };
    port.vdmm.req_mode_exit = [](Port_t* native, FSC_U16 svid, FSC_U32 index) -> FSC_BOOL {
        auto& self = *static_cast<Fusb302Modes*>(native->vdmm.app_context);
        if (svid == DP_SID || svid == VLINK_SID)
        {
            const auto mode = svid == DP_SID ? AlternateMode::DisplayPort : AlternateMode::VirtualLink;
            return self.alternateModeOwner() == mode && self.onDisplayPortExit(index);
        }
        return self.onAlternateExit(svid, index);
    };
    port.vdmm.enter_mode_result = [](Port_t* native, FSC_BOOL ack, FSC_U16 svid,
                                    FSC_U32 index) -> FSC_BOOL {
        auto& self = *static_cast<Fusb302Modes*>(native->vdmm.app_context);
        return svid == DP_SID || svid == VLINK_SID ? self.onDisplayPortModeResult(true, ack, index) :
                                                    self.onAlternateModeResult(svid, index, true, ack);
    };
    port.vdmm.exit_mode_result = [](Port_t* native, FSC_BOOL ack, FSC_U16 svid, FSC_U32 index) {
        auto& self = *static_cast<Fusb302Modes*>(native->vdmm.app_context);
        if (svid == DP_SID || svid == VLINK_SID)
            self.onDisplayPortModeResult(false, ack, index);
        else
            self.onAlternateModeResult(svid, index, false, ack);
    };
    port.vdmm.displayport_vdm = [](Port_t* native, FSC_U32 header, FSC_U32 vdo, FSC_BOOL timeout) {
        static_cast<Fusb302Modes*>(native->vdmm.app_context)->onDisplayPortVdm(header, vdo, timeout);
    };
    port.vdmm.mode_message_sent = [](Port_t* native, FSC_U16 svid, FSC_U8 command,
                                    FSC_U8 index, FSC_BOOL success) {
        auto& self = *static_cast<Fusb302Modes*>(native->vdmm.app_context);
        if (svid == DP_SID || svid == VLINK_SID)
        {
            const auto mode = svid == DP_SID ? AlternateMode::DisplayPort : AlternateMode::VirtualLink;
            if (self.alternateModeOwner() == mode)
                self.onDisplayPortMessageSent(command, index, success);
        }
        else
            self.onAlternateMessageSent(svid, command, success);
    };
    return true;
}

void Fusb302Modes::poll()
{
    const auto link = modeLink();
    if (!link.contracted || (connected_ && link.dfp != dfp_))
    {
        resetModes();
        resetPending_ = false;
    }
    connected_ = link.contracted;
    dfp_ = link.dfp;
    if (link.contracted && resetPending_)
    {
        resetPending_ = false;
        transport_.hardReset(port_);
    }
    else if (link.contracted)
        tickModes();
}

#endif // USBPD_ENABLE_FUSB302B
