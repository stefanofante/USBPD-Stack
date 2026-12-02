/**
 * @file usbpd/fusb302_modes.hpp
 * @brief Structured VDM transport and generic mode bindings on the FUSB302B.
 *
 * The port must already be initialized. A standalone product may install the default
 * callbacks, or inherit the adapter to add an application protocol.
 */
#pragma once

#include "usbpd/alternate_mode_policy.hpp"
#include "vdm/vdm.h"

/** @brief PD operations supplied by the port adapter.
 *  @details Callbacks must be present for the lifetime of the manager. A VDM
 *  callback returns FSC_SUCCESS when queued and delivers its result asynchronously.
 */
struct Fusb302Transport
{
    /** @brief Read the current millisecond tick. The result wraps after 2^32 ticks. */
    FSC_U32 (*now)();

    /** @brief Request a Hard Reset on the supplied port once the current callback returns. */
    void (*hardReset)(Port_t*);

    /** @brief Return protocol retries per request for the supplied port and cable SOP address. */
    FSC_U8 (*cableRetries)(Port_t*, SopType);

    /** @brief Queue Discover Identity for the supplied port and partner or cable SOP address. */
    FSC_S32 (*discoverIdentity)(Port_t*, SopType);

    /** @brief Queue a Discover SVIDs page request for the supplied port and SOP address. */
    FSC_S32 (*discoverSvids)(Port_t*, SopType);

    /** @brief Queue Discover Modes for the supplied port, SOP address and requested SVID. */
    FSC_S32 (*discoverModes)(Port_t*, SopType, FSC_U16);

    /** @brief Queue Enter Mode with a port, SOP address, SVID, one-based mode and configuration VDO. */
    FSC_S32 (*enterMode)(Port_t*, SopType, FSC_U16, FSC_U8, FSC_U32);

    /** @brief Queue Exit Mode with a port, SOP address, SVID and object position. */
    FSC_S32 (*exitMode)(Port_t*, SopType, FSC_U16, FSC_U32);

    /** @brief Queue Attention with a port, SOP address, SVID, mode position and updated capability VDO. */
    FSC_S32 (*sendAttention)(Port_t*, SopType, FSC_U16, FSC_U8, FSC_U32);
    /** @brief Queue a header-only mode entry with port, SOP address, SVID and object position. */
    FSC_S32 (*enterModeWithoutVdo)(Port_t*, SopType, FSC_U16, FSC_U32) = nullptr;

    /** @brief Queue a DisplayPort request with port, command, object position and payload. */
    FSC_S32 (*displayPortRequest)(Port_t*, FSC_U8, FSC_U8, FSC_U32) = nullptr;

    /** @brief Queue a DP reply with port, request header, ACK decision and optional Status VDO. */
    FSC_S32 (*displayPortReply)(Port_t*, FSC_U32, FSC_BOOL, FSC_U32) = nullptr;

    /** @brief Queue a DP-style request with port, SVID, command, object position and payload. */
    FSC_S32 (*displayPortRequestForSvid)(Port_t*, FSC_U16, FSC_U8, FSC_U8, FSC_U32) = nullptr;
};

/** @brief Return the production onsemi VDM queue and time callbacks. */
Fusb302Transport fusb302Transport();

/** @brief Adapter granting the common policy access to onsemi queues and link state. */
class Fusb302Modes : public AlternateModePolicy
{
  public:
    /**
     * @brief Store the board routes and VDM transport.
     * @param transport Native operation callbacks.
     * @param dp Optional DisplayPort board path.
     * @param extra Other board adapter paths.
     * @param captive True for a captive plug.
     */
    Fusb302Modes(Fusb302Transport transport, DisplayPortHardware* dp = nullptr,
                 AlternateModeBackends extra = {}, bool captive = false);

    /**
     * @brief Bind a generic-only FUSB302 mode policy and install its native callbacks.
     * @param port Initialized, inactive native port whose app_context must be free.
     * @param identity Board-owned USB PD product identity.
     * @return True when the common C++ policy owns the application's VDM callbacks.
     */
    bool bind(Port_t& port, Identity identity = {});
    /** @brief Release the mode route and detach callbacks before the native port is destroyed. */
    void unbind();
    /** @brief Poll the standalone policy and reset it when the contract or data role changes. */
    void poll();
    /** @brief Check whether an explicit contract is available and outside Hard Reset. */
    bool connected() const;

  protected:
    ModeLink modeLink() const override;
    uint32_t modeTime() const override { return transport_.now(); }
    bool sendMode(ModeSop destination, uint8_t command, uint16_t svid, uint8_t index,
                  AlternateModeEnter data) override;
    bool replyMode(uint32_t header, bool ack, uint32_t vdo) override;
    void setModeEntered(bool entered) override;
    bool supportsMode(AlternateMode mode) const override;
    void scheduleModeRecovery() override { resetPending_ = true; }
    bool modeRecoveryPending() const override { return resetPending_; }

    Port_t* port_ = nullptr; ///< Borrowed controller instance for native callbacks.
    const Fusb302Transport transport_; ///< Native C queue and time operations.
    bool resetPending_ = false; ///< Defers Hard Reset until the callback has unwound.

  private:
    struct NativeCallbacks; ///< C callback entry points bound to this mode policy.

    Identity identity_{}; ///< USB PD responder identity supplied by the board.
    bool connected_ = false; ///< Previous explicit contract.
    bool dfp_ = false; ///< Previous data role on that contract.
};
