/**
 * @file usbpd/fusb302_hal.hpp
 * @brief Register, clock and power operations needed by the portable onsemi bridge.
 *
 * Implement on the board, then pass the object to Fusb302 before starting the port.
 * The current onsemi DPM supports one active MCU-side HAL binding.
 */
#pragma once

#include "usbpd/port.hpp"

namespace usbpd
{
/** @brief MCU-independent C++ operations for the FUSB302B controller adapter. */
class Fusb302Hal : public RegisterReader
{
  public:
    /**
     * @brief Write one controller register pointer and its payload in a transaction.
     * @param address Seven-bit I2C controller address.
     * @param reg Starting register offset.
     * @param bytes Payload in bus order.
     * @param count Payload size in bytes.
     * @return True on a complete acknowledged transfer.
     */
    virtual bool write(uint8_t address, uint8_t reg, const uint8_t* bytes, size_t count) = 0;
    /** @return True if INT_N is asserted. */
    virtual bool interruptAsserted() const = 0;
    /** @return Wrapping millisecond time used by the PD engine. */
    virtual uint32_t milliseconds() const = 0;
    /**
     * @brief Block for the specified interval.
     * @param microseconds Delay duration.
     */
    virtual void delayUs(uint32_t microseconds) = 0;
    /**
     * @brief Switch the board's fixed 5 V source rail.
     * @param enabled True when the supply may drive VBUS.
     */
    virtual void source5v(bool enabled) = 0;
    /** @return True while the fixed source rail is enabled. */
    virtual bool source5vEnabled() const = 0;
    /**
     * @brief Drive an optional external VCONN switch.
     * @param enabled True to enable the switch.
     */
    virtual void vconn(bool enabled) { (void)enabled; }
    /**
     * @brief Enable an optional VBUS discharge path.
     * @param enabled True to start discharge.
     */
    virtual void discharge(bool enabled) { (void)enabled; }
};

/**
 * @brief Bind or release the onsemi C HAL before polling a single active port.
 * @param hal Borrowed board adapter. nullptr releases the binding.
 */
void bindFusb302Hal(Fusb302Hal* hal);
}
