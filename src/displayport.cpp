/**
 * @file displayport.cpp
 * @brief DisplayPort Alt Mode policy coordinated by AlternateModePolicy.
 *
 * @details The DFP discovers a DP sink, enters its mode, exchanges Status
 * and selects a shared C, D or E assignment for DP 1.3. The UFP advertises
 * only the sink assignments supplied by the board. It responds to Status
 * and Configure and sends HPD through Attention. The selected controller adapter owns
 * VDM framing and packet timers.
 *
 * DisplayPort reserves SBU before Enter Mode so there can be only one owner
 * of the AUX or the application route. The board performs actual mux, lane and HPD
 * operations through DisplayPortHardware. No DP capabilities are offered
 * without that backend and the additional VDM transport callbacks.
 */

#include "usbpd/alternate_mode_policy.hpp"
#include <initializer_list>

namespace
{
constexpr uint8_t cPins = static_cast<uint8_t>(DisplayPortPins::C);
constexpr uint8_t dPins = static_cast<uint8_t>(DisplayPortPins::D);
constexpr uint8_t ePins = static_cast<uint8_t>(DisplayPortPins::E);
constexpr uint8_t supportedPins = cPins | dPins | ePins;
constexpr uint8_t fPins = static_cast<uint8_t>(DisplayPortPins::F);
constexpr uint8_t localModePosition = 1;
constexpr uint32_t dpSource = 1u;
constexpr uint32_t dpSink = 2u;
constexpr uint32_t dp13Signaling = 1u << 2;
constexpr uint32_t receptacle = 1u << 6;
constexpr uint32_t dpEnabled = 1u << 3;
constexpr uint32_t usbRequested = 1u << 5;
constexpr uint32_t exitRequested = 1u << 6;
constexpr uint32_t hpdHigh = 1u << 7;
constexpr uint32_t hpdIrq = 1u << 8;
constexpr uint32_t assignmentBits = 0xffu << 8;

/**
 * @brief Identify a DP phase that has completed Enter Mode.
 * @param state Current DisplayPort state.
 * @return True when the mode remains entered, including during Status or Configure.
 */
bool entered(DisplayPortState state)
{
    return state == DisplayPortState::Entered || state == DisplayPortState::Status ||
           state == DisplayPortState::Configure || state == DisplayPortState::Active;
}
}

/** Read the board role and limit the advertisement to assignments implemented by this policy. */
uint8_t AlternateModePolicy::displayPortPins(DisplayPortRole role, uint16_t svid) const
{
    const auto* backend = dpBackend(svid);
    const auto mode = svid == modeVirtualLinkSvid ? AlternateMode::VirtualLink : AlternateMode::DisplayPort;
    if (!backend || !supportsMode(mode))
        return 0;
    return backend->pinAssignments(role) & (supportedPins | (svid == modeVirtualLinkSvid ? fPins : 0u));
}

/** Advertise UFP_D on SOP. A captive plug encodes the receptacle's assignment field. */
uint32_t AlternateModePolicy::displayPortModeVdo(uint16_t svid) const
{
    const auto pins = displayPortPins(DisplayPortRole::Sink, svid);
    if (!pins)
        return 0;
    if (captivePlug_)
        return dpSink | dp13Signaling | (uint32_t(pins) << 8);
    return dpSink | dp13Signaling | receptacle | (uint32_t(pins) << 16);
}

/** Idle is the only DP phase in which the reservation is available to the application. */
bool AlternateModePolicy::displayPortOwnsRoute() const
{
    return dpState_ != DisplayPortState::Idle;
}

/** Failed discovery also leaves the shared route available if reset is not pending. */
bool AlternateModePolicy::routeAvailable() const
{
    return !modeRecoveryPending() && !modeLink().entered && profileMode_ == AlternateMode::None &&
           !applicationOwnsMode();
}

/** Start the DFP discovery sequence and serialize it against application discovery. */
bool AlternateModePolicy::enterDisplayPortMode()
{
    return requestAlternateMode(AlternateMode::DisplayPort).status == AlternateModeStatus::Accepted;
}

/* DP and VirtualLink share their state machine while retaining distinct SVIDs. */
bool AlternateModePolicy::startDisplayPort(uint16_t svid)
{
    if (!modeLink().contracted || !modeLink().dfp || !displayPortPins(DisplayPortRole::Source, svid) ||
        displayPortOwnsRoute() || !routeAvailable())
        return false;

    dpSvid_ = svid;
    dpSvidPages_ = 0;
    setDisplayPortState(DisplayPortState::DiscoverIdentity);
    return true;
}

/** Defer DFP Exit Mode until tick owns the VDM transmit slot. */
bool AlternateModePolicy::exitDisplayPortMode()
{
    if (!modeLink().contracted || !modeLink().dfp || !entered(dpState_) || dpPending_)
        return false;

    dpBackend(dpSvid_)->disable();
    dpConfigured_ = false;
    setDisplayPortState(DisplayPortState::Exit);
    return true;
}

/** Latch a board HPD notification. A newer event can arrive while a VDM is in flight. */
bool AlternateModePolicy::sendDisplayPortAttention(bool irq)
{
    if (!modeLink().contracted || modeLink().dfp || !entered(dpState_))
        return false;

    dpAttentionPending_ = true;
    dpAttentionIrq_ |= irq;
    dpAttentionRetries_ = 0;
    return true;
}

/** Reserve SBU when a valid UFP mode entry arrives. The Configure VDM selects the route. */
bool AlternateModePolicy::onDisplayPortEntry(uint32_t index, uint16_t svid)
{
    if (!modeLink().contracted || modeLink().dfp ||
        index != localModePosition || !displayPortModeVdo(svid))
        return false;
    if (alternateModeOwner() != AlternateMode::None)
    {
        report(AlternateModeStatus::Conflict,
               svid == modeVirtualLinkSvid ? AlternateMode::VirtualLink : AlternateMode::DisplayPort);
        return false;
    }
    if (!routeAvailable())
        return false;

    dpSvid_ = svid;
    dpModeIndex_ = localModePosition;
    setDisplayPortState(DisplayPortState::Enter);
    return true;
}

/** Release the board path before acknowledging mode exit and hold the reservation through ACK. */
bool AlternateModePolicy::onDisplayPortExit(uint32_t index)
{
    if (!modeLink().contracted || modeLink().dfp || !entered(dpState_) ||
        (index != dpModeIndex_ && index != 7u))
        return false;

    dpBackend(dpSvid_)->disable();
    dpConfigured_ = false;
    setDisplayPortState(DisplayPortState::Exit);
    return true;
}

/** Complete only the pending DFP transaction for this object position. */
bool AlternateModePolicy::onDisplayPortModeResult(bool entering, bool success, uint32_t index)
{
    if (!modeLink().contracted || !modeLink().dfp || !dpPending_ || index != dpModeIndex_ ||
        dpState_ != (entering ? DisplayPortState::Enter : DisplayPortState::Exit))
        return false;

    if (entering && success)
    {
        setModeEntered(true);
        setDisplayPortState(DisplayPortState::Status);
    }
    else if (!success && (!entering || modeLink().reply == ModeReply::Timeout))
    {
        // A failed Exit may leave the peer in the old mode.
        recoverDisplayPort(modeLink().reply == ModeReply::Timeout ? AlternateModeStatus::Timeout :
                           AlternateModeStatus::Rejected);
    }
    else
    {
        clearDisplayPort(success ? dpExitResult_ : AlternateModeStatus::Rejected);
    }
    return true;
}

/** Complete UFP acknowledgments and retain a pending HPD IRQ across a failed send. */
void AlternateModePolicy::onDisplayPortMessageSent(uint8_t command, uint8_t index, bool success)
{
    if (!modeLink().contracted || modeLink().dfp || !displayPortOwnsRoute() ||
        (index != dpModeIndex_ && !(command == modeExit && index == 7u)))
        return;

    if (command == modeAttention)
    {
        if (!success && dpAttentionRetries_ < 2u)
        {
            ++dpAttentionRetries_;
            dpAttentionPending_ = true;
            dpAttentionIrq_ |= dpSentIrq_;
        }
        dpSentIrq_ = false;
    }
    else if (command == modeEnter && dpState_ == DisplayPortState::Enter && success)
    {
        setModeEntered(true);
        dpLastHpd_ = dpBackend(dpSvid_)->sinkHpd();
        setDisplayPortState(DisplayPortState::Entered);
    }
    else if (command == modeExit && dpState_ == DisplayPortState::Exit && success)
    {
        clearDisplayPort(AlternateModeStatus::Exited);
    }
    else if (!success)
    {
        recoverDisplayPort();
    }
    else if (command == modeDpConfigure && dpConfigured_)
    {
        report(AlternateModeStatus::Active, dpMode());
    }
}

/** Process DP SVID-specific traffic after SOP, object count and response correlation checks. */
void AlternateModePolicy::onDisplayPortVdm(uint32_t header, uint32_t vdo, bool timeout)
{
    if (!modeLink().contracted)
        return;

    const auto command = (header & 0x1fu);
    if (command != modeAttention && command != modeDpStatus && command != modeDpConfigure)
        return;
    const auto kind = static_cast<ModeReply>((header >> 6) & 3u);
    const bool activeMode = entered(dpState_) && (header >> 16) == dpSvid_ &&
                            ((header >> 8) & 7u) == dpModeIndex_;

    if (command == modeAttention)
    {
        if (activeMode && modeLink().dfp)
            handleDisplayPortStatus(vdo, true);
        return;
    }

    if (kind == ModeReply::Timeout && !timeout)
    {
        const bool ack = activeMode && !modeLink().dfp &&
                         (command == modeDpStatus || applyDisplayPortConfig(vdo));
        if (!replyMode(header, ack, ack && command == modeDpStatus ? displayPortStatus() : 0u) && ack && command == modeDpConfigure)
            recoverDisplayPort();
        return;
    }

    if (!activeMode || !modeLink().dfp || !dpPending_ ||
        dpState_ != (command == modeDpStatus ? DisplayPortState::Status : DisplayPortState::Configure))
        return;

    dpPending_ = false;
    if (timeout || kind != ModeReply::Ack)
    {
        dpExitResult_ = timeout ? AlternateModeStatus::Timeout : AlternateModeStatus::Rejected;
        exitDisplayPortMode();
    }
    else if (command == modeDpStatus)
    {
        setDisplayPortState(DisplayPortState::Entered);
        handleDisplayPortStatus(vdo, false);
    }
    else if (dpConfigureUsb_)
    {
        dpBackend(dpSvid_)->disable();
        dpConfigured_ = false;
        dpConfigureUsb_ = false;
        setDisplayPortState(DisplayPortState::Entered);
    }
    else
    {
        const auto pins = static_cast<DisplayPortPins>((dpConfig_ & assignmentBits) >> 8);
        dpConfigured_ = dpBackend(dpSvid_)->configure(DisplayPortRole::Source, pins, modeLink().flipped);
        if (!dpConfigured_)
        {
            dpExitResult_ = AlternateModeStatus::HardwareFailure;
            exitDisplayPortMode();
            return;
        }

        setDisplayPortState(DisplayPortState::Active);
        report(AlternateModeStatus::Active, dpMode());
        handleDisplayPortStatus(dpPartnerStatus_, false);
    }
}

/** Clear only the pending request for the previous DP phase. */
void AlternateModePolicy::setDisplayPortState(DisplayPortState state)
{
    dpState_ = state;
    dpSince_ = modeTime();
    dpPending_ = false;
}

/** Preserve application hardware and mode bookkeeping when DP does not own the route. */
void AlternateModePolicy::clearDisplayPort(AlternateModeStatus status)
{
    if (!displayPortOwnsRoute())
        return;
    dpBackend(dpSvid_)->disable();
    setModeEntered(false);
    dpExitResult_ = AlternateModeStatus::Exited;
    dpModeIndex_ = 0;
    dpConfig_ = dpPartnerStatus_ = 0;
    dpAttentionRetries_ = 0;
    dpConfigured_ = dpConfigureUsb_ = false;
    dpAttentionPending_ = dpAttentionIrq_ = dpSentIrq_ = dpLastHpd_ = false;
    setDisplayPortState(DisplayPortState::Idle);
    report(status, dpMode());
}

bool AlternateModePolicy::queueDisplayPortVdm(uint8_t command, uint32_t vdo)
{
    return sendMode(ModeSop::Partner, command, dpSvid_, dpModeIndex_, {vdo, true});
}

/** Share the PD transmit slot and enforce the SinkTxOK gate for PD 3.x Sink initiators. */
void AlternateModePolicy::tickDisplayPort()
{
    if (dpPending_ || modeLink().busy)
        return;

    const bool ready = modeLink().ready;
    if (!modeLink().dfp)
    {
        if (!entered(dpState_))
            return;

        const bool high = dpBackend(dpSvid_)->sinkHpd();
        const bool irq = dpBackend(dpSvid_)->takeSinkIrq();
        if (high != dpLastHpd_ || irq)
        {
            dpLastHpd_ = high;
            sendDisplayPortAttention(irq);
        }

        if (ready && dpAttentionPending_)
        {
            const auto vdo = displayPortStatus(dpAttentionIrq_);
            if (queueDisplayPortVdm(modeAttention, vdo))
            {
                dpSentIrq_ = (vdo & hpdIrq) != 0;
                dpAttentionPending_ = dpAttentionIrq_ = false;
            }
        }
        return;
    }

    if (dpState_ == DisplayPortState::Entered || dpState_ == DisplayPortState::Active)
        return;

    bool queued = false;
    if (ready)
    {
        switch (dpState_)
        {
            case DisplayPortState::DiscoverIdentity:
                queued = sendMode(ModeSop::Partner, modeDiscoverIdentity);
                break;
            case DisplayPortState::DiscoverSvids:
                queued = sendMode(ModeSop::Partner, modeDiscoverSvids);
                break;
            case DisplayPortState::DiscoverModes:
                queued = sendMode(ModeSop::Partner, modeDiscoverModes, dpSvid_);
                break;
            case DisplayPortState::Enter:
                queued = sendMode(ModeSop::Partner, modeEnter, dpSvid_, dpModeIndex_);
                break;
            case DisplayPortState::Status:
                queued = queueDisplayPortVdm(modeDpStatus, displayPortStatus());
                break;
            case DisplayPortState::Configure:
                queued = queueDisplayPortVdm(modeDpConfigure, dpConfigureUsb_ ? 0u : dpConfig_);
                break;
            case DisplayPortState::Exit:
                queued = sendMode(ModeSop::Partner, modeExit, dpSvid_, dpModeIndex_);
                break;
            default:
                return;
        }
    }

    if (queued)
        dpPending_ = true;
    else if (modeTime() - dpSince_ >= modeQueueDeadlineMs)
    {
        if (dpState_ == DisplayPortState::Exit || entered(dpState_))
            recoverDisplayPort();
        else
            clearDisplayPort(AlternateModeStatus::Timeout);
    }
}

/** Set IRQ_HPD only while the board reports HPD high. */
uint32_t AlternateModePolicy::displayPortStatus(bool irq) const
{
    uint32_t status = (modeLink().dfp ? dpSource : dpSink) |
                      (dpConfigured_ ? dpEnabled : 0u);
    if (!modeLink().dfp && dpBackend(dpSvid_)->sinkHpd())
        status |= hpdHigh | (irq ? hpdIrq : 0u);
    return status;
}

/** Configure the UFP sink from a valid DP 1.3 assignment, or release it for USB. */
bool AlternateModePolicy::applyDisplayPortConfig(uint32_t vdo)
{
    if (vdo == 0)
    {
        dpBackend(dpSvid_)->disable();
        dpConfigured_ = false;
        setDisplayPortState(DisplayPortState::Entered);
        return true;
    }

    const auto pins = static_cast<uint8_t>((vdo & assignmentBits) >> 8);
    if ((vdo & ~assignmentBits) != (dpSink | dp13Signaling) ||
        (pins == 0 || (pins & (pins - 1)) != 0) ||
        !(displayPortPins(DisplayPortRole::Sink, dpSvid_) & pins))
        return false;

    dpConfigured_ = dpBackend(dpSvid_)->configure(DisplayPortRole::Sink,
                                            static_cast<DisplayPortPins>(pins), modeLink().flipped);
    setDisplayPortState(dpConfigured_ ? DisplayPortState::Active : DisplayPortState::Entered);
    return dpConfigured_;
}

/** Match a local source assignment to a DP 1.3 sink in the discovered mode list. */
void AlternateModePolicy::selectDisplayPortMode(bool success, const ModeObjects& modes)
{
    if (success && modes.svid == dpSvid_)
    {
        for (unsigned i = 0; i < modes.count && i < 6; ++i)
        {
            const auto vdo = modes.words[i];
            if (!(vdo & dpSink) || !(vdo & dp13Signaling))
                continue;

            // Receptacles describe their own UFP_D assignment. Plugs describe the mate.
            const auto mask = (vdo >> ((vdo & receptacle) ? 16 : 8)) &
                              displayPortPins(DisplayPortRole::Source, dpSvid_);
            if (mask)
            {
                const auto pins = (mask & cPins) ? cPins : (mask & dPins) ? dPins :
                                  (mask & ePins) ? ePins : fPins;
                dpModeIndex_ = static_cast<uint8_t>(i + 1);
                dpConfig_ = dpSink | dp13Signaling | (uint32_t(pins) << 8);
                setDisplayPortState(DisplayPortState::Enter);
                return;
            }
        }
    }
    clearDisplayPort(success ? AlternateModeStatus::PartnerUnsupported :
                     modeLink().reply == ModeReply::Timeout ? AlternateModeStatus::Timeout :
                     AlternateModeStatus::Rejected);
}

/** Cache early HPD events. Forward them only after the local source route is configured. */
void AlternateModePolicy::handleDisplayPortStatus(uint32_t vdo, bool attention)
{
    dpPartnerStatus_ = vdo;
    if (!dpPending_)
    {
        if (vdo & exitRequested)
        {
            exitDisplayPortMode();
            return;
        }

        if (dpConfigured_ && (vdo & usbRequested))
        {
            dpConfigureUsb_ = true;
            setDisplayPortState(DisplayPortState::Configure);
            return;
        }

        if (!dpConfigured_ && dpState_ == DisplayPortState::Entered &&
            (vdo & dpSink) && !(vdo & usbRequested))
        {
            setDisplayPortState(DisplayPortState::Configure);
            return;
        }
    }

    if (dpConfigured_)
        dpBackend(dpSvid_)->sourceHpd((vdo & hpdHigh) != 0, attention && (vdo & (hpdHigh | hpdIrq)) ==
                                                       (hpdHigh | hpdIrq));
}

/** Clear the reservation before requesting recovery on the shared PD connection. */
void AlternateModePolicy::recoverDisplayPort(AlternateModeStatus status)
{
    clearDisplayPort(status);
    scheduleModeRecovery();
}
