/**
 * @file alternate_mode.cpp
 * @brief Admission and Structured VDM sequencing shared by controller backends.
 *
 * @details A request reserves the connector before it starts discovery.
 * DisplayPort and VirtualLink share their own Status and Configure engine.
 * Thunderbolt 3 additionally qualifies and, when selected by the cable
 * VDO, enters the cable plugs before sending the device Enter Mode.
 * HDMI and MHL use the USB PD discovery and entry sequence with SVID
 * and payload supplied by a board profile with access to the specification.
 *
 * The mode backends prepare and route the physical interface. This file
 * owns PD transactions, response deadlines and release on contract loss.
 */

#include "usbpd/alternate_mode_policy.hpp"
#include <initializer_list>

namespace
{
constexpr uint32_t tbtMode = 1u; ///< Thunderbolt mode identifier in bits 15:0.
constexpr uint32_t tbtActive = 1u << 25; ///< Cable advertises active TBT operation.
constexpr uint32_t tbtCableFields = tbtActive | (0xffu << 16); ///< Cable fields copied into device Enter Mode.
constexpr uint32_t tbtAdapter = 1u << 16; ///< Legacy adapter bit in the device Discover Modes VDO.
constexpr uint32_t tbtFallbackGen2 = 2u << 16; ///< Passive cable without a TBT VDO, limited to Gen2.
constexpr uint32_t tbtFallbackGen3 = 3u << 16; ///< Passive cable identified as USB4 Gen3 or higher.
constexpr uint8_t profilePosition = 1; ///< Each board profile exposes one device Mode VDO.

/**
 * @brief Validate the mode identifier and defined cable speed/rounding encodings.
 * @param vdo Received TBT3 Cable Discover Modes word.
 * @return True for a supported cable Mode VDO.
 */
bool tbtCableMode(uint32_t vdo)
{
    const auto speed = (vdo >> 16) & 7u;
    return (vdo & 0xffffu) == tbtMode && speed >= 1u && speed <= 3u &&
           ((vdo >> 19) & 3u) <= 1u;
}

/**
 * @brief Test whether a decoded identity can enter the TBT cable checks.
 * @param identity Cable Discover Identity result for this attachment.
 * @return True for a SuperSpeed passive cable or an active cable with modal support.
 */
bool compatibleCableIdentity(const ModeIdentity& identity)
{
    if (!identity.hasCable)
        return false;
    const auto speed = identity.speed;
    if (identity.passiveCable)
        return speed >= 1u && speed <= 4u;
    return identity.activeCable && identity.modal;
}
/**
 * @brief Classify unsuccessful peer discovery from the PD completion type.
 * @param reply Completion result latched by the adapter.
 * @return Timeout for an unanswered request or Rejected for an explicit failure.
 */
AlternateModeStatus discoveryFailure(ModeReply reply)
{
    return reply == ModeReply::Timeout ? AlternateModeStatus::Timeout :
           AlternateModeStatus::Rejected;
}

}

/* Resolve a board backend without permitting two profiles to claim the same SVID. */
AlternateModeHardware* AlternateModePolicy::profile(AlternateMode mode) const
{
    if (mode == AlternateMode::Thunderbolt3)
        return alternate_.thunderbolt3 && alternate_.thunderbolt3->svid() == modeThunderboltSvid ?
               alternate_.thunderbolt3 : nullptr;
    if (mode != AlternateMode::Hdmi && mode != AlternateMode::Mhl)
        return nullptr;

    const auto hdmi = mode == AlternateMode::Hdmi;
    auto* backend = hdmi ? alternate_.hdmi : alternate_.mhl;
    const auto* other = hdmi ? alternate_.mhl : alternate_.hdmi;
    if (!backend)
        return nullptr;
    const auto svid = backend->svid();
    if (!svid || svid == modeUsbIfSvid || (applicationModeSvid() && svid == applicationModeSvid()) || svid == modeDisplayPortSvid ||
        svid == modeVirtualLinkSvid || svid == modeThunderboltSvid || (other && svid == other->svid()))
        return nullptr;
    return backend;
}

/* Return the mode corresponding to this wire SVID. */
AlternateMode AlternateModePolicy::profileForSvid(uint16_t svid) const
{
    if (svid == modeThunderboltSvid)
        return AlternateMode::Thunderbolt3;
    if (const auto* backend = profile(AlternateMode::Hdmi); backend && backend->svid() == svid)
        return AlternateMode::Hdmi;
    if (const auto* backend = profile(AlternateMode::Mhl); backend && backend->svid() == svid)
        return AlternateMode::Mhl;
    return AlternateMode::None;
}

/* Resolve the selected DisplayPort-family implementation. */
DisplayPortHardware* AlternateModePolicy::dpBackend(uint16_t svid) const
{
    return svid == modeVirtualLinkSvid ? alternate_.virtualLink : svid == modeDisplayPortSvid ? displayPort_ : nullptr;
}

/* VESA DP and VirtualLink use the same commands with different SVIDs. */
AlternateMode AlternateModePolicy::dpMode() const
{
    return dpSvid_ == modeVirtualLinkSvid ? AlternateMode::VirtualLink : AlternateMode::DisplayPort;
}

/* A reservation is visible before a mode is fully active. */
AlternateMode AlternateModePolicy::alternateModeOwner() const
{
    if (profileMode_ != AlternateMode::None)
        return profileMode_;
    if (displayPortOwnsRoute())
        return dpMode();
    return applicationOwnsMode() ? AlternateMode::Application : AlternateMode::None;
}

/* Limit strict wire correlation and application callbacks to this policy's SVIDs. */
bool AlternateModePolicy::handlesAlternateSvid(uint16_t svid) const
{
    return (applicationModeSvid() && svid == applicationModeSvid()) || svid == modeDisplayPortSvid || svid == modeVirtualLinkSvid ||
           profileForSvid(svid) != AlternateMode::None;
}

/* Store a new result with the owner at the time it was reported. */
AlternateModeResult AlternateModePolicy::report(AlternateModeStatus status, AlternateMode mode)
{
    return altResult_ = {status, mode, alternateModeOwner()};
}

/* Check conflicts first so a request never changes an existing route. */
AlternateModeResult AlternateModePolicy::requestAlternateMode(AlternateMode mode)
{
    if (mode == AlternateMode::None)
        return report(AlternateModeStatus::Unavailable, mode);
    const auto owner = alternateModeOwner();
    if (owner != AlternateMode::None)
        return report(owner == mode ? AlternateModeStatus::Busy : AlternateModeStatus::Conflict, mode);
    if (!modeLink().contracted)
        return report(AlternateModeStatus::NoContract, mode);
    if (!modeLink().dfp)
        return report(AlternateModeStatus::WrongRole, mode);
    if (modeRecoveryPending() || modeLink().entered)
        return report(AlternateModeStatus::Busy, mode);

    if (mode == AlternateMode::Application)
        return report(startApplicationMode() ? AlternateModeStatus::Accepted : AlternateModeStatus::Unavailable, mode);
    if (mode == AlternateMode::DisplayPort || mode == AlternateMode::VirtualLink)
        return report(startDisplayPort(mode == AlternateMode::DisplayPort ? modeDisplayPortSvid : modeVirtualLinkSvid) ?
                      AlternateModeStatus::Accepted : AlternateModeStatus::Unavailable, mode);

    auto* backend = profile(mode);
    if (!backend || !backend->supports(true) || !supportsMode(mode))
        return report(AlternateModeStatus::Unavailable, mode);

    profileBackend_ = backend;
    profileSvid_ = backend->svid();
    profileMode_ = mode;
    setProfilePhase(ProfilePhase::Identity);
    return report(AlternateModeStatus::Accepted, mode);
}

/* Release only the selected mode. DFP keeps the reservation until completion. */
AlternateModeResult AlternateModePolicy::releaseAlternateMode(AlternateMode mode)
{
    const auto owner = alternateModeOwner();
    if (mode == AlternateMode::None || owner == AlternateMode::None)
        return report(AlternateModeStatus::Unavailable, mode);
    if (owner != mode)
        return report(AlternateModeStatus::Conflict, mode);
    if (!modeLink().contracted)
        return report(AlternateModeStatus::NoContract, mode);
    if (!modeLink().dfp)
        return report(AlternateModeStatus::WrongRole, mode);
    if (mode == AlternateMode::Application)
        return report(exitApplicationMode() ? AlternateModeStatus::Accepted : AlternateModeStatus::Busy, mode);
    if (mode == AlternateMode::DisplayPort || mode == AlternateMode::VirtualLink)
        return report(exitDisplayPortMode() ? AlternateModeStatus::Accepted : AlternateModeStatus::Busy, mode);
    if (profilePhase_ != ProfilePhase::Active || !profileBackend_)
        return report(AlternateModeStatus::Busy, mode);

    profileBackend_->disable();
    setProfilePhase(ProfilePhase::Exit);
    return report(AlternateModeStatus::Accepted, mode);
}

/* Keep cable identity across phases so the Source's early discovery can be reused. */
void AlternateModePolicy::setProfilePhase(ProfilePhase phase)
{
    profilePhase_ = phase;
    profilePending_ = false;
    profileSince_ = modeTime();
}

/* Release the board and borrowed reservation before reporting completion. */
void AlternateModePolicy::finishProfile(AlternateModeStatus status, bool recover)
{
    const auto mode = profileMode_;
    if (profileBackend_)
        profileBackend_->disable();
    profileBackend_ = nullptr;
    profileSvid_ = 0;
    profileMode_ = AlternateMode::None;
    profileIndex_ = cableIndex_ = profilePages_ = 0;
    cableEntered_ = cableSecondEntered_ = false;
    tbtCableVdo_ = 0;
    profileEnter_ = {};
    profileExitResult_ = AlternateModeStatus::Exited;
    setModeEntered(false);
    setProfilePhase(ProfilePhase::Idle);
    report(status, mode);
    if (recover)
        scheduleModeRecovery();
}

/* Service the single outgoing VDM slot and allow PD 3.x Sink initiation on SinkTxOK. */
void AlternateModePolicy::tickProfile()
{
    if (profilePhase_ == ProfilePhase::Active || profilePending_ ||
        !modeLink().dfp || modeLink().busy)
        return;

    const auto phase = profilePhase_;
    const bool ready = modeLink().ready;
    bool queued = false;
    const auto svid = profileSvid_;
    if (ready)
    {
        switch (phase)
        {
            case ProfilePhase::Identity:
                queued = sendMode(ModeSop::Partner, modeDiscoverIdentity);
                break;
            case ProfilePhase::CableIdentity:
                if (modeLink().vconn &&
                    modeLink().cableAttemptAllowed)
                    queued = sendMode(ModeSop::Cable, modeDiscoverIdentity);
                break;
            case ProfilePhase::CableSvids:
            case ProfilePhase::Svids:
                queued = sendMode(phase == ProfilePhase::CableSvids ? ModeSop::Cable : ModeSop::Partner,
                                  modeDiscoverSvids);
                break;
            case ProfilePhase::CableModes:
            case ProfilePhase::Modes:
                queued = sendMode(phase == ProfilePhase::CableModes ? ModeSop::Cable : ModeSop::Partner,
                                  modeDiscoverModes, svid);
                break;
            case ProfilePhase::CableEnter:
            case ProfilePhase::CableEnterSecond:
                queued = sendMode(phase == ProfilePhase::CableEnter ? ModeSop::Cable : ModeSop::SecondPlug,
                                  modeEnter, svid, cableIndex_);
                break;
            case ProfilePhase::Enter:
                queued = sendMode(ModeSop::Partner, modeEnter, svid, profileIndex_, profileEnter_);
                break;
            case ProfilePhase::Exit:
                queued = sendMode(ModeSop::Partner, modeExit, svid, profileIndex_);
                break;
            case ProfilePhase::CableExitSecond:
            case ProfilePhase::CableExit:
                queued = sendMode(phase == ProfilePhase::CableExit ? ModeSop::Cable : ModeSop::SecondPlug,
                                  modeExit, svid, cableIndex_);
                break;
            default:
                return;
        }
    }

    if (queued)
        profilePending_ = true;
    else if (modeTime() - profileSince_ >= modeQueueDeadlineMs)
        finishProfile(phase == ProfilePhase::CableIdentity ? AlternateModeStatus::CableUnsupported :
                      AlternateModeStatus::Timeout, cableEntered_ || phase == ProfilePhase::Exit);
}

/* Start cable qualification for Thunderbolt and ordinary partner discovery for other profiles. */
bool AlternateModePolicy::profileIdentity(bool success, ModeSop sop, const ModeIdentity& identity)
{
    if (!profilePending_)
        return false;
    if (profilePhase_ == ProfilePhase::Identity && sop == ModeSop::Partner)
    {
        if (!success || !identity.modal)
            finishProfile(success ? AlternateModeStatus::PartnerUnsupported : discoveryFailure(modeLink().reply));
        else if (profileMode_ != AlternateMode::Thunderbolt3)
            setProfilePhase(ProfilePhase::Svids);
        else if (cableIdentity_.hasCable)
        {
            if (compatibleCableIdentity(cableIdentity_) && modeLink().vconn)
                setProfilePhase(ProfilePhase::CableSvids);
            else
                finishProfile(AlternateModeStatus::CableUnsupported);
        }
        else if (modeLink().vconn && !modeLink().cableResponded)
            setProfilePhase(ProfilePhase::CableIdentity);
        else
            finishProfile(AlternateModeStatus::CableUnsupported);
        return true;
    }

    if (profilePhase_ != ProfilePhase::CableIdentity || sop != ModeSop::Cable)
        return false;
    if (success && compatibleCableIdentity(identity))
        setProfilePhase(ProfilePhase::CableSvids);
    else if (!success && !modeLink().cableResponded &&
             modeLink().cableRetryAvailable)
        setProfilePhase(ProfilePhase::CableIdentity);
    else
        finishProfile(AlternateModeStatus::CableUnsupported);
    return true;
}

/* A passive SuperSpeed cable can supply its speed through Identity alone. */
bool AlternateModePolicy::profileSvids(bool success, ModeSop sop, const ModeSvids& info)
{
    const bool cable = profilePhase_ == ProfilePhase::CableSvids;
    if (!profilePending_ || (!cable && profilePhase_ != ProfilePhase::Svids) ||
        sop != (cable ? ModeSop::Cable : ModeSop::Partner))
        return false;

    const auto svid = profileSvid_;
    if (success)
    {
        for (unsigned i = 0; i < info.count && i < 12; ++i)
        {
            if (info.svids[i] == svid)
            {
                profilePages_ = 0;
                setProfilePhase(cable ? ProfilePhase::CableModes : ProfilePhase::Modes);
                return true;
            }
        }
        if (info.count == 12 && info.svids[12 - 1] &&
            ++profilePages_ < 5)
        {
            setProfilePhase(profilePhase_);
            return true;
        }
    }

    if (cable && cableIdentity_.passiveCable &&
        (success || modeLink().reply != ModeReply::Busy))
    {
        tbtCableVdo_ = cableIdentity_.speed >= 3u ?
                       tbtFallbackGen3 : tbtFallbackGen2;
        profilePages_ = 0;
        setProfilePhase(ProfilePhase::Svids);
    }
    else
        finishProfile(cable ? AlternateModeStatus::CableUnsupported :
                      success ? AlternateModeStatus::PartnerUnsupported : discoveryFailure(modeLink().reply));
    return true;
}

/* Prepare the route before Enter Mode and save the mode positions from discovery. */
bool AlternateModePolicy::profileModes(bool success, ModeSop sop, const ModeObjects& modes)
{
    const bool cable = profilePhase_ == ProfilePhase::CableModes;
    if (!profilePending_ || (!cable && profilePhase_ != ProfilePhase::Modes) ||
        sop != (cable ? ModeSop::Cable : ModeSop::Partner))
        return false;

    auto* backend = profileBackend_;
    if (backend && success && modes.svid == profileSvid_)
    {
        for (unsigned i = 0; i < modes.count && i < 6; ++i)
        {
            const auto vdo = modes.words[i];
            if (cable)
            {
                if (!tbtCableMode(vdo))
                    continue;
                tbtCableVdo_ = vdo & tbtCableFields;
                if (cableIdentity_.activeCable)
                    tbtCableVdo_ |= tbtActive;
                if ((tbtCableVdo_ & tbtActive) && cableIdentity_.secondPlug &&
                    !modeLink().doublePrime)
                {
                    finishProfile(AlternateModeStatus::CableUnsupported);
                    return true;
                }
                cableIndex_ = static_cast<uint8_t>(i + 1);
                setProfilePhase(ProfilePhase::Svids);
                return true;
            }

            AlternateModeEnter enter{};
            if (profileMode_ == AlternateMode::Thunderbolt3)
            {
                if ((vdo & 0xffffu) != tbtMode)
                    continue;
                enter = {tbtMode | tbtCableVdo_ | ((vdo & tbtAdapter) << 8), true};
            }
            else if (!backend->select(vdo, enter))
                continue;

            if (!backend->prepare(true, modeLink().flipped, enter))
            {
                finishProfile(AlternateModeStatus::HardwareFailure);
                return true;
            }
            profileEnter_ = enter;
            profileIndex_ = static_cast<uint8_t>(i + 1);
            setProfilePhase(tbtCableVdo_ & tbtActive ? ProfilePhase::CableEnter : ProfilePhase::Enter);
            return true;
        }
    }
    finishProfile(cable ? AlternateModeStatus::CableUnsupported :
                  success ? AlternateModeStatus::PartnerUnsupported : discoveryFailure(modeLink().reply));
    return true;
}

/* A responder applies the board route before sending Enter Mode ACK. */
bool AlternateModePolicy::onAlternateEntry(uint16_t svid, uint32_t index,
                                   AlternateModeEnter enter)
{
    if (!modeLink().contracted || modeLink().dfp)
        return false;

    const auto mode = profileForSvid(svid);
    auto* backend = profile(mode);
    if (!backend || !supportsMode(mode) || !backend->supports(false) || index != profilePosition)
        return false;
    if (alternateModeOwner() != AlternateMode::None)
    {
        report(AlternateModeStatus::Conflict, mode);
        return false;
    }
    if (!routeAvailable() || (mode == AlternateMode::Thunderbolt3 &&
        (!enter.hasVdo || !tbtCableMode(enter.vdo))))
        return false;
    profileBackend_ = backend;
    profileSvid_ = svid;
    profileMode_ = mode;
    profileIndex_ = static_cast<uint8_t>(index);
    setProfilePhase(ProfilePhase::Enter);
    if (backend->prepare(false, modeLink().flipped, enter) && backend->enable())
        return true;

    finishProfile(AlternateModeStatus::HardwareFailure);
    return false;
}

/* A responder releases the route now but keeps ownership through the exit ACK. */
bool AlternateModePolicy::onAlternateExit(uint16_t svid, uint32_t index)
{
    if (!modeLink().contracted || modeLink().dfp ||
        profilePhase_ != ProfilePhase::Active || !profileBackend_ || svid != profileSvid_ ||
        (index != profileIndex_ && index != 7u))
        return false;

    profileBackend_->disable();
    setProfilePhase(ProfilePhase::Exit);
    return true;
}

/* Correlate mode results before advancing the active cable and partner sequence. */
bool AlternateModePolicy::onAlternateModeResult(uint16_t svid, uint32_t index,
                                        bool entering, bool success)
{
    if (!modeLink().contracted || !modeLink().dfp || !profilePending_ ||
        !profileBackend_ || svid != profileSvid_)
        return false;
    const auto phase = profilePhase_;
    const bool cable = phase == ProfilePhase::CableEnter || phase == ProfilePhase::CableEnterSecond ||
                       phase == ProfilePhase::CableExit || phase == ProfilePhase::CableExitSecond;
    if (index != (cable ? cableIndex_ : profileIndex_) ||
        (entering && phase != ProfilePhase::Enter && phase != ProfilePhase::CableEnter &&
         phase != ProfilePhase::CableEnterSecond) ||
        (!entering && phase != ProfilePhase::Exit && phase != ProfilePhase::CableExit &&
         phase != ProfilePhase::CableExitSecond))
        return false;

    if (!success)
    {
        const bool uncertain = modeLink().reply == ModeReply::Timeout || !entering;
        if (!uncertain && cableEntered_)
        {
            profileExitResult_ = AlternateModeStatus::Rejected;
            setProfilePhase(cableSecondEntered_ ? ProfilePhase::CableExitSecond : ProfilePhase::CableExit);
        }
        else
            finishProfile(modeLink().reply == ModeReply::Timeout ? AlternateModeStatus::Timeout :
                          AlternateModeStatus::Rejected, uncertain);
        return true;
    }

    switch (phase)
    {
        case ProfilePhase::CableEnter:
            cableEntered_ = true;
            setProfilePhase(cableIdentity_.secondPlug ?
                            ProfilePhase::CableEnterSecond : ProfilePhase::Enter);
            break;
        case ProfilePhase::CableEnterSecond:
            cableSecondEntered_ = true;
            setProfilePhase(ProfilePhase::Enter);
            break;
        case ProfilePhase::Enter:
            setModeEntered(true);
            if (profileBackend_->enable())
            {
                setProfilePhase(ProfilePhase::Active);
                report(AlternateModeStatus::Active, profileMode_);
            }
            else
            {
                profileBackend_->disable();
                profileExitResult_ = AlternateModeStatus::HardwareFailure;
                setProfilePhase(ProfilePhase::Exit);
            }
            break;
        case ProfilePhase::Exit:
            if (cableEntered_)
                setProfilePhase(cableSecondEntered_ ? ProfilePhase::CableExitSecond : ProfilePhase::CableExit);
            else
                finishProfile(profileExitResult_);
            break;
        case ProfilePhase::CableExitSecond:
            setProfilePhase(ProfilePhase::CableExit);
            break;
        case ProfilePhase::CableExit:
            finishProfile(profileExitResult_);
            break;
        default:
            return false;
    }
    return true;
}

/* An ambiguous responder ACK requires recovery before the route can be reused. */
void AlternateModePolicy::onAlternateMessageSent(uint16_t svid, uint8_t command, bool success)
{
    if (!modeLink().contracted || modeLink().dfp || profileMode_ == AlternateMode::None ||
        svid != profileSvid_)
        return;
    if (command == modeEnter && profilePhase_ == ProfilePhase::Enter)
    {
        if (success)
        {
            setModeEntered(true);
            setProfilePhase(ProfilePhase::Active);
            report(AlternateModeStatus::Active, profileMode_);
        }
        else
            finishProfile(AlternateModeStatus::Timeout, true);
    }
    else if (command == modeExit && profilePhase_ == ProfilePhase::Exit)
        finishProfile(success ? AlternateModeStatus::Exited : AlternateModeStatus::Timeout, !success);
}

AlternateModePolicy::AlternateModePolicy(DisplayPortHardware* displayPort,
                                         AlternateModeBackends alternate, bool captivePlug)
    : alternate_(alternate), displayPort_(displayPort), captivePlug_(captivePlug)
{
}

void AlternateModePolicy::resetModes()
{
    clearDisplayPort();
    if (profileMode_ != AlternateMode::None)
        finishProfile(AlternateModeStatus::NoContract);
    cableIdentity_ = {};
}

bool AlternateModePolicy::tickModes()
{
    if (displayPortOwnsRoute())
        tickDisplayPort();
    else if (profileMode_ != AlternateMode::None)
        tickProfile();
    else
        return false;
    return true;
}

ModeSvids AlternateModePolicy::modeSvids(uint16_t applicationSvid) const
{
    ModeSvids info{};
    const auto* thunderbolt = profile(AlternateMode::Thunderbolt3);
    const bool tbtAdvertised = thunderbolt && thunderbolt->supports(false) &&
                               supportsMode(AlternateMode::Thunderbolt3);
    const bool dpAdvertised = displayPortModeVdo() != 0;
    // Type-C Appendix F places TBT3 first and DP second when both are supported.
    if (tbtAdvertised)
    {
        info.svids[info.count++] = modeThunderboltSvid;
        if (dpAdvertised)
            info.svids[info.count++] = modeDisplayPortSvid;
    }
    if (applicationSvid && applicationSvid != modeUsbIfSvid && applicationSvid != modeDisplayPortSvid &&
        applicationSvid != modeVirtualLinkSvid && applicationSvid != modeThunderboltSvid)
        info.svids[info.count++] = applicationSvid;
    if (!tbtAdvertised && dpAdvertised)
        info.svids[info.count++] = modeDisplayPortSvid;
    if (displayPortModeVdo(modeVirtualLinkSvid))
        info.svids[info.count++] = modeVirtualLinkSvid;
    const auto addProfile = [&](AlternateMode mode) {
        const auto* backend = profile(mode);
        if (backend && backend->supports(false) && supportsMode(mode) &&
            backend->svid() != applicationSvid)
            info.svids[info.count++] = backend->svid();
    };
    addProfile(AlternateMode::Hdmi);
    addProfile(AlternateMode::Mhl);
    return info;
}

ModeObjects AlternateModePolicy::modeObjects(uint16_t svid) const
{
    ModeObjects result{};
    result.svid = svid;
    const auto mode = profileForSvid(svid);
    if (const auto* backend = profile(mode); backend && backend->supports(false) && supportsMode(mode))
    {
        result.count = 1;
        result.words[0] = backend->modeVdo();
    }
    else if (const auto vdo = displayPortModeVdo(svid))
    {
        result.count = 1;
        result.words[0] = vdo;
    }
    return result;
}

bool AlternateModePolicy::modeIdentity(bool success, ModeSop sop, const ModeIdentity& identity)
{
    if (sop == ModeSop::Cable && success)
        cableIdentity_ = identity;
    if (profileIdentity(success, sop, identity))
        return true;
    if (sop != ModeSop::Partner || dpState_ != DisplayPortState::DiscoverIdentity || !dpPending_)
        return false;

    if (success && identity.modal)
        setDisplayPortState(DisplayPortState::DiscoverSvids);
    else
        clearDisplayPort(success ? AlternateModeStatus::PartnerUnsupported :
                         discoveryFailure(modeLink().reply));
    return true;
}

bool AlternateModePolicy::modeSvidResult(bool success, ModeSop sop, const ModeSvids& info)
{
    if (profileSvids(success, sop, info))
        return true;
    if (sop != ModeSop::Partner || dpState_ != DisplayPortState::DiscoverSvids || !dpPending_)
        return false;

    if (success)
    {
        for (unsigned i = 0; i < info.count && i < 12; ++i)
        {
            if (info.svids[i] == dpSvid_)
            {
                setDisplayPortState(DisplayPortState::DiscoverModes);
                return true;
            }
        }
        if (info.count == 12 && info.svids[11] && ++dpSvidPages_ < 5)
        {
            setDisplayPortState(DisplayPortState::DiscoverSvids);
            return true;
        }
    }
    clearDisplayPort(success ? AlternateModeStatus::PartnerUnsupported :
                     discoveryFailure(modeLink().reply));
    return true;
}

bool AlternateModePolicy::modeObjectsResult(bool success, ModeSop sop, const ModeObjects& modes)
{
    if (profileModes(success, sop, modes))
        return true;
    if (sop != ModeSop::Partner || dpState_ != DisplayPortState::DiscoverModes || !dpPending_)
        return false;
    selectDisplayPortMode(success, modes);
    return true;
}
