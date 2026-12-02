/**
 * @file usbpd/displayport.hpp
 * @brief Board interface and state identifiers for the optional DisplayPort Alt Mode.
 *
 * @details AlternateModePolicy coordinates both SVIDs on one USB PD port. Its DisplayPort
 * path implements DP 1.3 signaling as DFP_D source or UFP_D sink with pin
 * assignments C, D or E. The board supplies its supported roles and routes
 * the high-speed lanes and AUX through its hardware. The FUSB302 transports
 * the VDMs over CC.
 *
 * Initialize the board hardware before binding the port, and supply a
 * backend that lives as long as the manager. Run all callbacks from the
 * USB PD polling task. The manager gives DisplayPort exclusive ownership of
 * the shared SBU route until it exits or the contract is lost.
 */

#pragma once

#include <cstdint>

/** @brief DisplayPort video role implemented by the local endpoint. */
enum class DisplayPortRole : uint8_t
{
    Source,
    Sink
};

/** @brief DisplayPort pin-assignment bits in Mode and Configure VDOs. */
enum class DisplayPortPins : uint8_t
{
    C = 1u << 2,
    D = 1u << 3,
    E = 1u << 4,
    F = 1u << 5 ///< Legacy assignment accepted only by the VirtualLink profile.
};

/** @brief Phases of the DisplayPort transaction and its shared route. */
enum class DisplayPortState : uint8_t
{
    Idle,
    DiscoverIdentity,
    DiscoverSvids,
    DiscoverModes,
    Enter,
    Entered,
    Status,
    Configure,
    Active,
    Exit
};

/** @brief Board operations for DisplayPort or the DP-style part of VirtualLink. */
class DisplayPortHardware
{
  public:
    /** @brief End the lifetime of the board adapter through its interface. */
    virtual ~DisplayPortHardware() = default;

    /**
     * @brief Report the assignments the ready board can implement as the requested role.
     * @param role Local source or sink role.
     * @return Bitwise OR of DisplayPortPins values, or zero when that role is unavailable.
     */
    virtual uint8_t pinAssignments(DisplayPortRole role) const = 0;

    /**
     * @brief Connect the DisplayPort lane and AUX path for a negotiated assignment.
     * @param role Local video role. Source transmits main-link data and sink receives it.
     * @param pins The single pin assignment selected by the negotiation.
     * @param flipped True when CC2 selects the reversed local connector orientation.
     * @return True when the route is available. Leave the path safe on failure.
     */
    virtual bool configure(DisplayPortRole role, DisplayPortPins pins, bool flipped) = 0;

    /** @brief Release the lane and AUX route. Repeated calls and partial setup are allowed. */
    virtual void disable() = 0;

    /**
     * @brief Read the current local HPD when the board is the DP sink.
     * @return True when the sink asserts HPD.
     */
    virtual bool sinkHpd() const = 0;

    /**
     * @brief Consume an optional local IRQ_HPD latched by the board.
     * @return True when a pending IRQ was cleared, or false for level-only polling.
     * @details An ISR may latch this event. Read and clear it from the port polling task.
     */
    virtual bool takeSinkIrq() { return false; }

    /**
     * @brief Forward partner sink HPD to the local DisplayPort source.
     * @param high Partner's current HPD level.
     * @param irq True for a received IRQ_HPD with HPD asserted.
     */
    virtual void sourceHpd(bool high, bool irq) = 0;
};
