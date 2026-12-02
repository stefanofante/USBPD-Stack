/**
 * @file usbpd/alternate_mode.hpp
 * @brief Public mode selection, diagnostics and board profiles for a USB-C port.
 *
 * @details The mode policy serializes Structured VDMs on one PD port. The modes in
 * this interface use the same physical connector route. A reservation begins
 * before discovery and ends after exit or contract loss. Requests for another
 * mode report the owner so the caller can decide when to switch.
 *
 * The application can supply a DP-style VirtualLink backend, a Thunderbolt
 * controller backend and licensed HDMI or MHL profiles. Backend objects must
 * remain alive for the lifetime of the port. Run calls and callbacks from the
 * PD polling context.
 */
#pragma once

#include <cstdint>

class DisplayPortHardware;

/** @brief Modes supported by the port policy. None denotes a free route. */
enum class AlternateMode : uint8_t { None, Application, DisplayPort, Thunderbolt3, Hdmi, Mhl, VirtualLink };

/** @brief Immediate mode selection and asynchronous transaction outcomes. */
enum class AlternateModeStatus : uint8_t
{
    Accepted, ///< Entry or exit was queued for the polling loop.
    Active, ///< The protocol exchange and local configuration succeeded.
    Exited, ///< Mode exit completed and released the reservation.
    Conflict, ///< The shared route is reserved by a different mode.
    Unavailable, ///< No suitable local adapter or selectable mode.
    NoContract, ///< An explicit contract is required or was lost.
    WrongRole, ///< The requested local operation requires the DFP data role.
    Busy, ///< The requested mode owns the route or another transition blocks this request.
    PartnerUnsupported, ///< The required SVID or Mode VDO was absent from partner discovery.
    CableUnsupported, ///< The cable or board cannot complete the required cable exchange.
    Rejected, ///< The transaction was refused or failed the application policy.
    Timeout, ///< The VDM could not be sent or completed by its deadline.
    HardwareFailure ///< The local adapter could not apply the requested route.
};

/** @brief Result of a mode request. A conflict names the current route owner. */
struct AlternateModeResult
{
    AlternateModeStatus status = AlternateModeStatus::Unavailable; ///< Latest admission or completion status.
    AlternateMode requested = AlternateMode::None; ///< Mode that the operation targeted.
    AlternateMode owner = AlternateMode::None; ///< Reservation holder when the result was published.
};

/** @brief Optional single payload word for a Structured Enter Mode VDM. */
struct AlternateModeEnter
{
    uint32_t vdo = 0; ///< Raw mode-specific payload when present.
    bool hasVdo = false; ///< Distinguishes a header-only request from a present zero VDO.
};

/** @brief Board-defined capabilities and route operations for non-DP-style modes. */
class AlternateModeHardware
{
  public:
    /** @brief End the lifetime of the adapter through its interface. */
    virtual ~AlternateModeHardware() = default;

    /**
     * @brief Identify the mode on the wire.
     * @return Verified protocol SVID, or zero to disable the profile. Keep it stable while bound.
     */
    virtual uint16_t svid() const = 0;

    /**
     * @brief Check whether the board supports initiating or accepting the mode.
     * @param dfp True for the initiating data role. False for the responding role.
     * @return True when the board is initialized and supports that role.
     */
    virtual bool supports(bool dfp) const = 0;

    /**
     * @brief Return the local mode object at position one for Discover Modes.
     * @return Profile Mode VDO. The profile defines whether a zero word is valid.
     */
    virtual uint32_t modeVdo() const = 0;

    /**
     * @brief Match a partner Mode VDO and provide the payload for HDMI or MHL.
     * @param vdo Object advertised by the partner.
     * @param[out] enter Enter Mode payload. Written on acceptance.
     * @return True if the board and licensed profile can enter this mode.
     */
    virtual bool select(uint32_t vdo, AlternateModeEnter& enter) const = 0;

    /**
     * @brief Validate the mode and put the connector into the board's safe state.
     * @param dfp True for a locally initiated mode.
     * @param flipped True when CC2 selects the reversed connector orientation.
     * @param enter Original or generated Enter Mode payload.
     * @return True if the hardware can proceed. Leave the path safe on failure.
     */
    virtual bool prepare(bool dfp, bool flipped, AlternateModeEnter enter) = 0;

    /**
     * @brief Apply the prepared route before sending ACK as UFP or after receiving ACK as DFP.
     * @return True when the connector route has been applied successfully.
     */
    virtual bool enable() = 0;

    /**
     * @brief Release the mode's physical route on failure, exit or contract loss.
     * @details Multiple calls are allowed. Leave repurposed pins electrically safe.
     */
    virtual void disable() = 0;
};

/** @brief Optional, borrowed board profiles installed before the port starts polling. */
struct AlternateModeBackends
{
    DisplayPortHardware* virtualLink = nullptr; ///< VirtualLink lane, AUX, USB and HPD route.
    AlternateModeHardware* thunderbolt3 = nullptr; ///< Thunderbolt hardware for SVID 0x8087.
    AlternateModeHardware* hdmi = nullptr; ///< Board profile for native HDMI Alt Mode.
    AlternateModeHardware* mhl = nullptr; ///< Board profile for MHL Alt Mode.
};
