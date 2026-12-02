/**
 * @file fusb302_modes.cpp
 * @brief Adapt onsemi payloads, link state and VDM transactions to the common C++ mode policy.
 */

#if defined(USBPD_ENABLE_FUSB302B)
#include "usbpd/fusb302_modes.hpp"

extern "C"
{
#include "core.h"
#include "PDPolicy.h"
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


/** @brief Dispatch native C callbacks only while a matching mode policy is installed. */
struct Fusb302Modes::NativeCallbacks
{
    /** @brief Return the installed policy, or nullptr after teardown. */
    static Fusb302Modes* owner(Port_t* native)
    {
        return native ? static_cast<Fusb302Modes*>(native->vdmm.app_context) : nullptr;
    }

    /** @brief Check whether the common policy handles the received SVID. */
    static FSC_BOOL managedMode(Port_t* native, FSC_U16 svid)
    {
        auto* self = owner(native);
        if (!self)
        {
            return FALSE;
        }
        return self->handlesAlternateSvid(svid);
    }

    /** @brief Build the port Identity response. */
    static Identity reqIdInfo(Port_t* native)
    {
        auto* self = owner(native);
        if (!self)
        {
            Identity unavailable{};
            unavailable.nack = TRUE;
            return unavailable;
        }
        auto id = self->identity_;
        id.nack = id.id_header.usb_vid == 0;
        id.id_header.modal_op_supported = self->modeSvids().count != 0;
        return id;
    }

    /** @brief Copy the advertised SVIDs into the native response. */
    static SvidInfo reqSvidInfo(Port_t* native)
    {
        auto* self = owner(native);
        if (!self)
        {
            SvidInfo unavailable{};
            unavailable.nack = TRUE;
            return unavailable;
        }
        const auto page = self->modeSvids();
        SvidInfo reply{};
        reply.num_svids = page.count;
        reply.nack = page.count == 0;
        for (unsigned i = 0; i < page.count; ++i)
            reply.svids[i] = page.svids[i];
        return reply;
    }

    /** @brief Copy the advertised Mode VDOs into the native response. */
    static ModesInfo reqModesInfo(Port_t* native, FSC_U16 svid)
    {
        auto* self = owner(native);
        if (!self)
        {
            ModesInfo unavailable{};
            unavailable.nack = TRUE;
            return unavailable;
        }
        const auto page = self->modeObjects(svid);
        ModesInfo reply{};
        reply.svid = svid;
        reply.num_modes = page.count;
        reply.nack = page.count == 0;
        for (unsigned i = 0; i < page.count; ++i)
            reply.modes[i] = page.words[i];
        return reply;
    }

    /** @brief Normalize a completed Identity exchange. */
    static void informId(Port_t* native, FSC_BOOL success, SopType sop, Identity id)
    {
        auto* self = owner(native);
        if (!self)
        {
            return;
        }
        const ModeIdentity identity{
            bool(id.id_header.modal_op_supported),
            id.id_header.product_type_ufp == PASSIVE_CABLE,
            id.id_header.product_type_ufp == ACTIVE_CABLE,
            bool(id.has_cable_vdo),
            bool(id.cable_vdo.sop2_presence),
            uint8_t(id.cable_vdo.usb_ss_supp)
        };
        self->modeIdentity(
            success, static_cast<ModeSop>(sop), identity);
    }

    /** @brief Normalize a completed Discover SVIDs exchange. */
    static void informSvids(Port_t* native, FSC_BOOL success, SopType sop, SvidInfo info)
    {
        auto* self = owner(native);
        if (!self)
        {
            return;
        }
        ModeSvids page{};
        for (unsigned i = 0; i < info.num_svids && i < MAX_NUM_SVIDS; ++i)
            page.svids[page.count++] = info.svids[i];
        self->modeSvidResult(
            success, static_cast<ModeSop>(sop), page);
    }

    /** @brief Normalize a completed Discover Modes exchange. */
    static void informModes(Port_t* native, FSC_BOOL success, SopType sop, ModesInfo info)
    {
        auto* self = owner(native);
        if (!self)
        {
            return;
        }
        ModeObjects page{};
        page.svid = info.svid;
        for (unsigned i = 0; i < info.num_modes && i < NUM_VDM_MODES; ++i)
            page.words[page.count++] = info.modes[i];
        self->modeObjectsResult(
            success, static_cast<ModeSop>(sop), page);
    }

    /** @brief Admit a header-only Enter Mode request. */
    static FSC_BOOL reqModeEntry(Port_t* native, FSC_U16 svid, FSC_U32 index)
    {
        auto* self = owner(native);
        if (!self)
        {
            return FALSE;
        }
        return svid == DP_SID || svid == VLINK_SID ? self->onDisplayPortEntry(index, svid) :
                                                    self->onAlternateEntry(svid, index, {});
    }

    /** @brief Admit Enter Mode with one payload word. */
    static FSC_BOOL reqModeEntryWithVdo(Port_t* native, FSC_U16 svid, FSC_U8 index, FSC_U32 vdo)
    {
        auto* self = owner(native);
        if (!self)
        {
            return FALSE;
        }
        return self->onAlternateEntry(svid, index, {vdo, true});
    }

    /** @brief Match the wire SVID before processing a partner exit. */
    static FSC_BOOL reqModeExit(Port_t* native, FSC_U16 svid, FSC_U32 index)
    {
        auto* self = owner(native);
        if (!self)
        {
            return FALSE;
        }
        if (svid == DP_SID || svid == VLINK_SID)
        {
            const auto mode = svid == DP_SID ? AlternateMode::DisplayPort : AlternateMode::VirtualLink;
            return self->alternateModeOwner() == mode && self->onDisplayPortExit(index);
        }
        return self->onAlternateExit(svid, index);
    }

    /** @brief Match the wire SVID before completing a local entry. */
    static FSC_BOOL enterModeResult(Port_t* native, FSC_BOOL ack, FSC_U16 svid, FSC_U32 index)
    {
        auto* self = owner(native);
        if (!self)
        {
            return FALSE;
        }
        if (svid == DP_SID || svid == VLINK_SID)
        {
            const auto mode = svid == DP_SID ? AlternateMode::DisplayPort : AlternateMode::VirtualLink;
            return self->alternateModeOwner() == mode && self->onDisplayPortModeResult(true, ack, index);
        }
        return self->onAlternateModeResult(svid, index, true, ack);
    }

    /** @brief Match the wire SVID before completing a local exit. */
    static void exitModeResult(Port_t* native, FSC_BOOL ack, FSC_U16 svid, FSC_U32 index)
    {
        auto* self = owner(native);
        if (!self)
        {
            return;
        }
        if (svid == DP_SID || svid == VLINK_SID)
        {
            const auto mode = svid == DP_SID ? AlternateMode::DisplayPort : AlternateMode::VirtualLink;
            if (self->alternateModeOwner() == mode)
                self->onDisplayPortModeResult(false, ack, index);
        }
        else
            self->onAlternateModeResult(svid, index, false, ack);
    }

    /** @brief Dispatch a validated DisplayPort VDM to the shared policy. */
    static void displayportVdm(Port_t* native, FSC_U32 header, FSC_U32 vdo, FSC_BOOL timeout)
    {
        auto* self = owner(native);
        if (!self)
        {
            return;
        }
        self->onDisplayPortVdm(header, vdo, timeout);
    }

    /** @brief Report the completion of a mode response or Attention. */
    static void modeMessageSent(Port_t* native, FSC_U16 svid, FSC_U8 command, FSC_U8 index, FSC_BOOL success)
    {
        auto* self = owner(native);
        if (!self)
        {
            return;
        }
        if (svid == DP_SID || svid == VLINK_SID)
        {
            const auto mode = svid == DP_SID ? AlternateMode::DisplayPort : AlternateMode::VirtualLink;
            if (self->alternateModeOwner() == mode)
                self->onDisplayPortMessageSent(command, index, success);
        }
        else
            self->onAlternateMessageSent(svid, command, success);
    }
};

bool Fusb302Modes::bind(Port_t& port, Identity identity)
{
    if (port.vdmm.app_context || port_ || !transport_.now || !transport_.hardReset ||
        !transport_.cableRetries || !transport_.discoverIdentity || !transport_.discoverSvids ||
        !transport_.discoverModes || !transport_.enterMode || !transport_.enterModeWithoutVdo ||
        !transport_.exitMode)
        return false;

    port_ = &port;
    identity_ = identity;
    port.AutoModeEntryEnabled = FALSE;
    port.svid_enable = port.mode_enable = modeSvids().count != 0;
    port.vdmm.app_context = this;
    port.vdmm.managed_mode = &NativeCallbacks::managedMode;
    port.vdmm.req_id_info = &NativeCallbacks::reqIdInfo;
    port.vdmm.req_svid_info = &NativeCallbacks::reqSvidInfo;
    port.vdmm.req_modes_info = &NativeCallbacks::reqModesInfo;
    port.vdmm.inform_id = &NativeCallbacks::informId;
    port.vdmm.inform_svids = &NativeCallbacks::informSvids;
    port.vdmm.inform_modes = &NativeCallbacks::informModes;
    port.vdmm.req_mode_entry = &NativeCallbacks::reqModeEntry;
    port.vdmm.req_mode_entry_with_vdo = &NativeCallbacks::reqModeEntryWithVdo;
    port.vdmm.req_mode_exit = &NativeCallbacks::reqModeExit;
    port.vdmm.enter_mode_result = &NativeCallbacks::enterModeResult;
    port.vdmm.exit_mode_result = &NativeCallbacks::exitModeResult;
    port.vdmm.displayport_vdm = &NativeCallbacks::displayportVdm;
    port.vdmm.mode_message_sent = &NativeCallbacks::modeMessageSent;
    return true;
}

void Fusb302Modes::unbind()
{
    if (!port_)
        return;
    resetModes();
    InitializeVdmManager(port_);
    port_ = nullptr;
    connected_ = false;
    dfp_ = false;
    resetPending_ = false;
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
