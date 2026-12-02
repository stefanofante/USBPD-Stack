/**
 * @file usbpd/alternate_mode_policy.hpp
 * @brief Controller-independent admission and Structured VDM policy for USB-C Alternate Modes.
 *
 * A controller adapter supplies link state, asynchronous VDMs and recovery. Deliver callbacks
 * and call tickModes() in one polling context. An optional application mode occupies the same
 * connector reservation as the library's built-in modes.
 */
#pragma once

#include "usbpd/alternate_mode.hpp"
#include "usbpd/displayport.hpp"
#include <cstdint>

inline constexpr uint16_t modeDisplayPortSvid = 0xff01; ///< VESA DisplayPort SVID.
inline constexpr uint16_t modeThunderboltSvid = 0x8087; ///< Intel Thunderbolt compatibility SVID.
inline constexpr uint16_t modeVirtualLinkSvid = 0x0955; ///< NVIDIA VirtualLink SVID.
inline constexpr uint16_t modeUsbIfSvid = 0xff00; ///< USB-IF Structured VDM discovery identifier.
inline constexpr uint32_t modeQueueDeadlineMs = 300; ///< Budget for a mode request to obtain the VDM slot.

/** @brief Standard Structured VDM commands used by the shared mode engine. */
enum ModeCommand : uint8_t
{
    modeDiscoverIdentity = 1, modeDiscoverSvids, modeDiscoverModes, modeEnter, modeExit, modeAttention,
    modeDpStatus = 16, modeDpConfigure = 17
};

/** @brief Packet destination in a port or cable VDM transaction. */
enum class ModeSop : uint8_t { Partner, Cable, SecondPlug };

/** @brief Completion of the latest VDM exchange at the policy adapter. */
enum class ModeReply : uint8_t { Timeout, Ack, Nak, Busy };

/** @brief Read-only connection state normalized by the controller adapter. */
struct ModeLink
{
    bool contracted = false; ///< Explicit PD contract outside reset.
    bool dfp = false; ///< True when this endpoint may initiate discovery.
    bool flipped = false; ///< CC2 selects reversed cable orientation.
    bool ready = false; ///< Stack is ready to initiate an AMS and respects SinkTxOK.
    bool busy = false; ///< Send or response slot is occupied.
    bool entered = false; ///< Controller policy reports an active mode.
    bool vconn = false; ///< Cable can be addressed because this endpoint supplies VCONN.
    bool cableResponded = false; ///< Transport received cable GoodCRC or a decoded reply.
    bool cableAttemptAllowed = false; ///< Cable retry and timing limits allow a new request.
    bool cableRetryAvailable = false; ///< At least one cable Identity retry remains.
    bool doublePrime = false; ///< Stack accepts SOP-double-prime replies.
    ModeReply reply = ModeReply::Timeout; ///< Result of the latest VDM completion.
};

/** @brief Identity fields needed for common partner and cable qualification. */
struct ModeIdentity
{
    bool modal = false; ///< Identity Header advertises modal operation.
    bool passiveCable = false; ///< Identity Header identifies a passive cable.
    bool activeCable = false; ///< Identity Header identifies an active cable.
    bool hasCable = false; ///< A valid cable VDO was received.
    bool secondPlug = false; ///< Cable VDO reports an SOP-double-prime endpoint.
    uint8_t speed = 0; ///< USB Highest Speed in the cable VDO.
};

/** @brief Discover SVIDs page in wire order, with zeros allowed at its terminator. */
struct ModeSvids
{
    uint16_t svids[12]{};
    uint8_t count = 0;
};

/** @brief Mode objects in the positions advertised by a responder. */
struct ModeObjects
{
    uint32_t words[6]{};
    uint16_t svid = 0;
    uint8_t count = 0;
};

/** @brief Common mode policy independent of USB PD stack and MCU HAL. */
class AlternateModePolicy
{
  public:
    /**
     * @brief Store borrowed board routes for the duration of this policy.
     * @param displayPort Optional DisplayPort board path.
     * @param alternate Optional backends for the other modes.
     * @param captivePlug True if the local Type-C connection uses a captive plug.
     */
    AlternateModePolicy(DisplayPortHardware* displayPort, AlternateModeBackends alternate,
                        bool captivePlug = false);

    /** @brief Release via the concrete adapter before destroying the policy. */
    virtual ~AlternateModePolicy() = default;
    AlternateModePolicy(const AlternateModePolicy&) = delete;
    AlternateModePolicy& operator=(const AlternateModePolicy&) = delete;

    /**
     * @brief Request DisplayPort discovery as a DFP with a free SBU route.
     * @return True when discovery is scheduled. False without a capable backend or free route.
     */
    bool enterDisplayPortMode();

    /**
     * @brief Request DisplayPort exit as DFP after Enter Mode was acknowledged.
     * @return True when Exit Mode is scheduled. False while entry or a transaction is in flight.
     */
    bool exitDisplayPortMode();

    /**
     * @brief Schedule UFP Attention with the latest HPD level from the board.
     * @param irq True if the local sink requests IRQ_HPD.
     * @return True when Attention is scheduled for an entered UFP DisplayPort mode.
     */
    bool sendDisplayPortAttention(bool irq = false);

    /** @brief Return the DisplayPort state for the bound PD port. */
    DisplayPortState getDisplayPortState() const { return dpState_; }

    /**
     * @brief Decide whether to accept a partner's DisplayPort Enter Mode.
     * @param index One-based object position in the local DP-style mode list.
     * @param svid Wire identifier for DisplayPort or VirtualLink.
     * @return True when the UFP can reserve the shared route.
     */
    bool onDisplayPortEntry(uint32_t index, uint16_t svid = modeDisplayPortSvid);

    /**
     * @brief Decide whether to accept a partner's DisplayPort Exit Mode.
     * @param index One-based mode position or EXIT_ALL.
     * @return True when the request matched an entered mode and released its route.
     */
    bool onDisplayPortExit(uint32_t index);

    /**
     * @brief Process a DFP DisplayPort Enter or Exit Mode completion.
     * @param entering True for Enter Mode and false for Exit Mode.
     * @param success True when the peer acknowledged the request.
     * @param index One-based mode position.
     * @return True when the completion matched a pending DP transaction.
     */
    bool onDisplayPortModeResult(bool entering, bool success, uint32_t index);

    /**
     * @brief Handle transmission completion for a local DisplayPort response or Attention.
     * @param command Command from the transmitted VDM.
     * @param index Object position from the transmitted VDM.
     * @param success True after successful protocol transmission.
     */
    void onDisplayPortMessageSent(uint8_t command, uint8_t index, bool success);

    /**
     * @brief Process a validated DP Status, Configure or Attention.
     * @param header Structured VDM header.
     * @param vdo Status or configuration payload, or zero for a header-only reply.
     * @param timeout True when a locally initiated transaction timed out or failed to transmit.
     */
    void onDisplayPortVdm(uint32_t header, uint32_t vdo, bool timeout);

    /**
     * @brief Select a mode for the initiating data role.
     * @param mode Requested mode. None is not a request.
     * @return Acceptance for asynchronous discovery, or the immediate reason it cannot begin.
     */
    AlternateModeResult requestAlternateMode(AlternateMode mode);

    /**
     * @brief Schedule route release initiated by the local DFP.
     * @param mode Mode the caller wants to exit.
     * @return Acceptance for asynchronous exit, or the reason it is unavailable.
     */
    AlternateModeResult releaseAlternateMode(AlternateMode mode);

    /**
     * @brief Read the most recent admission decision or asynchronous completion.
     * @return Outcome, requested mode and route owner at publication.
     */
    AlternateModeResult lastAlternateModeResult() const { return altResult_; }

    /** @brief Return the mode that owns the port route, or None. */
    AlternateMode alternateModeOwner() const;

    /** @brief Return true if the policy handles the specified SVID. */
    bool handlesAlternateSvid(uint16_t svid) const;

    /**
     * @brief Process a profile Enter Mode on the responding port.
     * @param svid Standard or vendor identifier from the request header.
     * @param index Requested mode position.
     * @param enter Payload and its presence flag.
     * @return True to acknowledge the prepared route.
     */
    bool onAlternateEntry(uint16_t svid, uint32_t index, AlternateModeEnter enter);

    /**
     * @brief Process a profile Exit Mode on the responding port.
     * @param svid Standard or vendor identifier from the request header.
     * @param index Requested object position or Exit All.
     * @return True if the mode was selected and the route was released.
     */
    bool onAlternateExit(uint16_t svid, uint32_t index);

    /**
     * @brief Process completion of a profile Enter or Exit Mode.
     * @param svid Standard or vendor identifier from the request.
     * @param index Mode object position used by that transaction.
     * @param entering True for Enter Mode. False for Exit Mode.
     * @param success True for an ACK.
     * @return True if this transaction was handled.
     */
    bool onAlternateModeResult(uint16_t svid, uint32_t index, bool entering,
                               bool success);

    /**
     * @brief Process transmission completion for a profile's response.
     * @param svid Standard or vendor identifier of the sent response.
     * @param command Structured VDM command number.
     * @param success True when the response was acknowledged by the protocol.
     */
    void onAlternateMessageSent(uint16_t svid, uint8_t command, bool success);

    /** @brief Clear controller-independent mode state after losing an attachment or contract. */
    void resetModes();

    /**
     * @brief Service the currently reserved generic mode.
     * @return True when a library mode owns the route and the application must wait.
     */
    bool tickModes();

    /**
     * @brief List supported responder SVIDs, keeping Thunderbolt and DP first if applicable.
     * @param applicationSvid Optional SVID advertised by the attached application protocol.
     * @return One ordered Discover SVIDs page.
     */
    ModeSvids modeSvids(uint16_t applicationSvid = 0) const;

    /**
     * @brief Advertise the board's first mode object for a generic SVID.
     * @param svid Requested standard or vendor identifier.
     * @return Zero objects if the requested SVID is unavailable.
     */
    ModeObjects modeObjects(uint16_t svid) const;

    /**
     * @brief Pass a decoded Identity completion to the generic policy.
     * @param success True when the responder returned a valid ACK.
     * @param sop Address of the responding device or cable plug.
     * @param identity Decoded capabilities on success.
     * @return True when the response belonged to a generic mode.
     */
    bool modeIdentity(bool success, ModeSop sop, const ModeIdentity& identity);

    /**
     * @brief Pass a Discover SVIDs completion to the generic policy.
     * @param success True when the responder returned an ACK.
     * @param sop Address of the responder.
     * @param info Decoded SVIDs on success.
     * @return True when the response belonged to a generic mode.
     */
    bool modeSvidResult(bool success, ModeSop sop, const ModeSvids& info);

    /**
     * @brief Pass a Discover Modes completion to the generic policy.
     * @param success True when the responder returned an ACK.
     * @param sop Address of the responder.
     * @param modes Decoded objects on success.
     * @return True when the response belonged to a generic mode.
     */
    bool modeObjectsResult(bool success, ModeSop sop, const ModeObjects& modes);

  protected:
    /** @return Current normalized state of the attached port and VDM slot. */
    virtual ModeLink modeLink() const = 0;
    /** @return Monotonic wrapping timestamp in milliseconds. */
    virtual uint32_t modeTime() const = 0;

    /**
     * @brief Queue one Structured VDM for transmission.
     * @param sop Packet address.
     * @param command Standard or mode-specific command.
     * @param svid Standard or vendor identifier.
     * @param index One-based object position or zero for discovery.
     * @param data Optional single payload word.
     * @return True when queued for asynchronous completion.
     */
    virtual bool sendMode(ModeSop sop, uint8_t command, uint16_t svid = modeUsbIfSvid,
                          uint8_t index = 0, AlternateModeEnter data = {}) = 0;

    /**
     * @brief Respond synchronously to a validated DP-style request.
     * @param header Original Structured VDM header.
     * @param ack True for ACK.
     * @param vdo Status data for an ACK to Status.
     * @return True when accepted for transmission.
     */
    virtual bool replyMode(uint32_t header, bool ack, uint32_t vdo) = 0;

    /**
     * @brief Synchronize the controller's mode-entered flag.
     * @param entered True after the local policy has entered the mode.
     */
    virtual void setModeEntered(bool entered) = 0;

    /**
     * @brief Check whether the adapter can handle a mode's VDM requirements.
     * @param mode Requested generic mode.
     * @return True if the transport implements the mode.
     */
    virtual bool supportsMode(AlternateMode mode) const = 0;
    /** @brief Defer protocol recovery until after the current callback returns. */
    virtual void scheduleModeRecovery() = 0;

    /** @return True while protocol recovery blocks admission. */
    virtual bool modeRecoveryPending() const = 0;
    /** @return True when application discovery, entry or exit owns the route. */
    virtual bool applicationOwnsMode() const { return false; }
    /** @return True when application discovery can be queued. */
    virtual bool startApplicationMode() { return false; }
    /** @return True when application exit can be queued. */
    virtual bool exitApplicationMode() { return false; }
    /** @return SVID reserved by the application, or zero. */
    virtual uint16_t applicationModeSvid() const { return 0; }

    /**
     * @brief Store and return a local outcome without changing the route.
     * @param status Admission decision or transaction result.
     * @param mode Mode the operation targeted.
     * @return Published result containing the current route owner.
     */
    AlternateModeResult report(AlternateModeStatus status, AlternateMode mode);

  private:
    /**
     * @brief Query the enabled board DP path.
     * @param role Local source or sink role.
     * @param svid Wire identifier for DisplayPort or VirtualLink.
     * @return Available assignment bits, or zero without a backend and transport.
     */
    uint8_t displayPortPins(DisplayPortRole role, uint16_t svid) const;

    /**
     * @brief Encode the UFP capability for a DP-style mode.
     * @param svid Wire identifier for DisplayPort or VirtualLink.
     * @return DP 1.3 sink Mode VDO, or zero when no sink route is available.
     */
    uint32_t displayPortModeVdo(uint16_t svid = modeDisplayPortSvid) const;

    /**
     * @brief Check the DisplayPort reservation.
     * @return True from discovery or entry until the DP transaction and route have been released.
     */
    bool displayPortOwnsRoute() const;

    /**
     * @brief Check whether the bound port can give SBU to another mode.
     * @return True when the application owns no route and has no recovery pending.
     */
    bool routeAvailable() const;

    /**
     * @brief Start a new DP phase with a fresh queue timestamp.
     * @param state Next DisplayPort phase. Clears the pending request for the previous phase.
     */
    void setDisplayPortState(DisplayPortState state);

    /**
     * @brief Release the DP-style route and publish the final transaction outcome.
     * @param status Reason the reservation ended.
     */
    void clearDisplayPort(AlternateModeStatus status = AlternateModeStatus::NoContract);

    /**
     * @brief Queue a DP-style VDM for the active SVID and object position.
     * @param command Structured VDM command number.
     * @param vdo Status or Configure payload.
     * @return True when queued.
     */
    bool queueDisplayPortVdm(uint8_t command, uint32_t vdo);

    /** @brief Run the next queued DP phase or send a pending Attention. */
    void tickDisplayPort();

    /**
     * @brief Encode the local DisplayPort Status VDO.
     * @param irq True to include the sink IRQ bit if the local HPD level is high.
     * @return Status with the current video role, enabled bit and applicable HPD fields.
     */
    uint32_t displayPortStatus(bool irq = false) const;

    /**
     * @brief Apply an incoming Configure on the UFP.
     * @param vdo DP 1.3 sink assignment requested by the DFP. Zero selects USB routing.
     * @return True after applying the route, or false for an unsupported or failed assignment.
     */
    bool applyDisplayPortConfig(uint32_t vdo);

    /**
     * @brief Choose a DP sink mode and the first compatible board assignment.
     * @param success True when the partner replied with Discover Modes ACK.
     * @param[in] modes Received DP Mode VDOs with their valid count and SVID.
     */
    void selectDisplayPortMode(bool success, const ModeObjects& modes);

    /**
     * @brief Apply the partner's DP Status to the local DFP.
     * @param vdo Decoded Status VDO from a Status ACK or Attention.
     * @param attention True when the word came from Attention and may convey an HPD IRQ.
     */
    void handleDisplayPortStatus(uint32_t vdo, bool attention);

    /**
     * @brief Release DP and defer a Hard Reset when the peer state is unknown.
     * @param status Failure published with the released route.
     */
    void recoverDisplayPort(AlternateModeStatus status = AlternateModeStatus::Timeout);

    /** @brief Discovery and entry sequence shared by Thunderbolt, HDMI and MHL profiles. */
    enum class ProfilePhase : uint8_t
    {
        Idle, Identity, CableIdentity, CableSvids, CableModes, Svids, Modes, CableEnter,
        CableEnterSecond, Enter, Active, Exit, CableExitSecond, CableExit
    };

    /**
     * @brief Look up a registered board profile.
     * @param mode Requested mode enum.
     * @return Borrowed backend or nullptr for a missing or ambiguous SVID.
     */
    AlternateModeHardware* profile(AlternateMode mode) const;

    /**
     * @brief Map a wire identifier to an extra mode.
     * @param svid Standard or vendor identifier from a Structured VDM.
     * @return Corresponding mode or None for an unrecognized identifier.
     */
    AlternateMode profileForSvid(uint16_t svid) const;

    /**
     * @brief Switch to the next phase and clear its in-flight flag.
     * @param phase Next phase, whose queue deadline starts at the current clock tick.
     */
    void setProfilePhase(ProfilePhase phase);

    /** @brief Queue the next eligible profile transaction. */
    void tickProfile();

    /**
     * @brief Consume the pending profile identity callback.
     * @param success True when the responder returned a valid ACK.
     * @param sop Address of the responding device or cable plug.
     * @param identity Decoded identity from the ACK.
     * @return True when the response matched the pending profile transaction.
     */
    bool profileIdentity(bool success, ModeSop sop, const ModeIdentity& identity);

    /**
     * @brief Consume a pending SVID page from the cable or the partner.
     * @param success True when the responder returned an ACK.
     * @param sop Address of the responder.
     * @param info Decoded SVIDs in wire order on success.
     * @return True when the response matched the pending profile transaction.
     */
    bool profileSvids(bool success, ModeSop sop, const ModeSvids& info);

    /**
     * @brief Process Mode VDOs and choose the matching one-based object position.
     * @param success True when the responder returned an ACK.
     * @param sop Address of the responder.
     * @param modes Mode VDO list on success.
     * @return True when the response matched the pending profile transaction.
     */
    bool profileModes(bool success, ModeSop sop, const ModeObjects& modes);

    /**
     * @brief Release a reserved profile route with a completion status.
     * @param status Outcome to report after releasing local ownership.
     * @param recover True when the peer state is uncertain and PD recovery is required.
     */
    void finishProfile(AlternateModeStatus status, bool recover = false);


    /**
     * @brief Reserve the route and start DP-style discovery.
     * @param svid DisplayPort or VirtualLink identifier.
     * @return True after reserving the route for a supported DFP backend.
     */
    bool startDisplayPort(uint16_t svid);

    /**
     * @brief Resolve the board backend for a DP-style mode.
     * @param svid DisplayPort or VirtualLink identifier.
     * @return Borrowed backend or nullptr if unavailable.
     */
    DisplayPortHardware* dpBackend(uint16_t svid) const;

    /**
     * @brief Decode the active DP-style SVID to a mode enum.
     * @return DisplayPort or VirtualLink, including during discovery and exit.
     */
    AlternateMode dpMode() const;

    const AlternateModeBackends alternate_; ///< Board profiles for extra SVIDs.
    AlternateModeResult altResult_{}; ///< Last immediate decision or completed transaction.
    AlternateModeStatus profileExitResult_ = AlternateModeStatus::Exited; ///< Reported after cable cleanup.
    AlternateModeHardware* profileBackend_ = nullptr; ///< Board route pinned from admission through exit.
    uint16_t profileSvid_ = 0; ///< SVID captured at admission for response correlation.
    AlternateMode profileMode_ = AlternateMode::None; ///< Mode owning the extra route.
    ProfilePhase profilePhase_ = ProfilePhase::Idle; ///< Next request or active profile state.
    AlternateModeEnter profileEnter_{}; ///< Payload staged for the partner Enter Mode.
    ModeIdentity cableIdentity_{}; ///< Latest decoded cable identity on this attachment.
    uint32_t profileSince_ = 0; ///< Start tick of the current profile phase.
    uint32_t tbtCableVdo_ = 0; ///< Selected Thunderbolt cable mode response, or passive fallback.
    uint8_t profileIndex_ = 0; ///< Selected partner or local mode position.
    uint8_t cableIndex_ = 0; ///< Selected Thunderbolt cable mode position.
    uint8_t profilePages_ = 0; ///< Received SVID pages without a match.
    bool profilePending_ = false; ///< Indicates a queued request awaiting completion.
    bool cableEntered_ = false; ///< True after a cable Enter Mode ACK.
    bool cableSecondEntered_ = false; ///< True after an SOP-double-prime Enter Mode ACK.
    uint16_t dpSvid_ = modeDisplayPortSvid; ///< Selected DP-style wire identifier.

    DisplayPortHardware* const displayPort_; ///< Borrowed board DP path, optional.
    AlternateModeStatus dpExitResult_ = AlternateModeStatus::Exited; ///< Result to publish after Exit ACK.
    DisplayPortState dpState_ = DisplayPortState::Idle; ///< Shared-route reservation and VDM phase.
    uint32_t dpSince_ = 0; ///< Millisecond epoch for the current queue deadline.
    uint32_t dpConfig_ = 0; ///< Retained Configure VDO for the selected partner sink assignment.
    uint32_t dpPartnerStatus_ = 0; ///< Most recent Status or Attention VDO received by the DFP.
    uint8_t dpModeIndex_ = 0; ///< Partner's one-based mode index, or the local position for UFP.
    uint8_t dpSvidPages_ = 0; ///< Number of complete SVID pages received without finding DP.
    uint8_t dpAttentionRetries_ = 0; ///< Retransmissions after an Attention transmit failure.
    bool dpPending_ = false; ///< A request is awaiting a protocol completion.
    bool dpConfigured_ = false; ///< The board has applied the negotiated lane and AUX route.
    bool dpConfigureUsb_ = false; ///< The next Configure will return the partner to USB routing.
    bool dpAttentionPending_ = false; ///< UFP has an HPD update to send.
    bool dpAttentionIrq_ = false; ///< UFP has an unsent local IRQ_HPD.
    bool dpLastHpd_ = false; ///< Last UFP sink HPD sample used to detect a level change.
    bool dpSentIrq_ = false; ///< IRQ_HPD present in the in-flight Attention.

    const bool captivePlug_; ///< Local connector is a captive Type-C plug.
};
