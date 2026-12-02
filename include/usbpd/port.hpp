/**
 * @file usbpd/port.hpp
 * @brief Firmware API for selecting and polling a USB-C Power Delivery controller.
 *
 * Provide a board register reader and a backend for each populated controller. Probe only the
 * configured addresses. A selected backend owns the connector until shutdown.
 */
#pragma once

#include <cstddef>
#include <cstdint>

class AlternateModePolicy;

namespace usbpd
{
/** @brief Controller families supported by the port selector. */
enum class Chip : uint8_t { None, Fusb302b, Ptn5110 };

/** @brief Verified controller identity returned by read-only probe. */
struct Identity
{
    Chip chip = Chip::None; ///< Verified manufacturer and controller family.
    uint8_t address = 0; ///< Seven-bit I2C address.
    uint16_t revision = 0; ///< DEVICE_ID for PTN5110, revision bits for FUSB302B.
};

/** @brief USB-C connector state normalized by both protocol engines. */
struct State
{
    bool attached = false; ///< Type-C attach detected.
    bool contracted = false; ///< USB PD explicit contract established.
    bool source = false; ///< Current power role is Source.
    bool dfp = false; ///< Current data role is DFP.
    bool reversed = false; ///< CC2 is the active CC line.
};

/** @brief Selection and startup outcomes. */
enum class StartResult : uint8_t
{
    Started, ///< Exactly one verified backend was started.
    AlreadyStarted, ///< This port already owns a backend.
    InvalidAddress, ///< Candidate address falls outside the corresponding strap range.
    Missing, ///< No complete supported controller identity was received.
    Ambiguous, ///< Both configured candidates have supported identities.
    BackendUnavailable, ///< A controller was identified without a registered adapter.
    BackendFailed ///< The selected adapter reported initialization failure.
};

/** @brief Chip-specific board access used only to identify the controller. */
class RegisterReader
{
  public:
    virtual ~RegisterReader() = default;

    /**
     * @brief Read controller registers using the board I2C adapter.
     * @param address Seven-bit I2C address.
     * @param reg Starting register offset.
     * @param[out] data Destination bytes in bus order.
     * @param count Number of bytes to read.
     * @return True only if every requested byte was received.
     */
    virtual bool read(uint8_t address, uint8_t reg, uint8_t* data, size_t count) = 0;
};

/** @brief Lifecycle and state supplied by one concrete controller adapter. */
class Controller
{
  public:
    virtual ~Controller() = default;

    /**
     * @brief Initialize a controller that has already been identified.
     * @param identity Family, address and revision read by the port selector.
     * @return True when the controller and protocol engine can be polled.
     */
    virtual bool start(Identity identity) = 0;
    /** @brief Poll the native controller and run its policy callbacks. */
    virtual void poll() = 0;
    /** @brief Return the current normalized connector state. */
    virtual State state() const = 0;
    /** @brief Return the shared mode policy if this instance offers VDM services. */
    virtual AlternateModePolicy* modes() = 0;
};

/** @brief Addresses routed to this connector. Zero disables a candidate. */
struct Addresses
{
    uint8_t fusb302b = 0x22;
    uint8_t ptn5110 = 0x50;
};

/** @brief Controller-independent entry point used by firmware. */
class Port
{
  public:
    /**
     * @brief Store borrowed I2C and backend objects.
     * @param reader Initialized board register reader.
     * @param fusb302b Backend for an onsemi controller, or nullptr if unavailable.
     * @param ptn5110 Backend for an NXP controller, or nullptr if unavailable.
     */
    Port(RegisterReader& reader, Controller* fusb302b, Controller* ptn5110);
    Port(const Port&) = delete;
    Port& operator=(const Port&) = delete;

    /**
     * @brief Verify all configured candidates and start exactly one matching controller.
     * @param addresses Board strap addresses. Zero disables the corresponding candidate.
     * @return Startup outcome. Ambiguous or invalid probes issue no controller writes.
     */
    StartResult start(Addresses addresses = {});
    /** @brief Poll the selected controller in the firmware task. */
    void poll();
    /** @brief Return the selected identity, or Chip::None before startup. */
    Identity identity() const { return identity_; }
    /** @brief Return the active connector state, or an empty state before startup. */
    State state() const { return active_ ? active_->state() : State{}; }
    /** @brief Return the same mode API for either controller, or nullptr before startup. */
    AlternateModePolicy* modes() const { return active_ ? active_->modes() : nullptr; }

  private:
    RegisterReader& reader_; ///< Board I2C access used by startup probes.
    Controller* const fusb_; ///< Borrowed FUSB302B adapter.
    Controller* const ptn_; ///< Borrowed PTN5110 adapter.
    Controller* active_ = nullptr; ///< The sole adapter allowed to run PD on this connector.
    Identity identity_{}; ///< Family, address and revision selected at startup.
};

/**
 * @brief Encode a fixed 5 V Sink request from the mandatory first Source PDO.
 * @param sourcePdo Partner's first Source PDO.
 * @param maxMilliamps Board's maximum safe draw.
 * @return RDO for object position one, or zero when no safe PDO is available.
 */
uint32_t fixed5vRequest(uint32_t sourcePdo, uint16_t maxMilliamps);
}
