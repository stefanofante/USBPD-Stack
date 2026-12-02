/**
 * @file controller_bus.hpp
 * @brief Example bus and optional FUSB302B board operations.
 *
 * The C++ Port only needs the reader. With the optional external FUSB302
 * backend, the same bus also carries native controller register writes.
 */
#pragma once

#include "sdk_bus.hpp"

#if defined(USBPD_ENABLE_FUSB302B)
#include "usbpd/fusb302_hal.hpp"

/** @brief Board base for the FUSB302B path in a Sink-only example. */
class ExampleFusbHal : public usbpd::Fusb302Hal
{
  public:
    /**
     * @brief Borrow the example's shared I2C bus.
     * @param bus Board bus object kept alive by the caller.
     */
    explicit ExampleFusbHal(SampleBus& bus) : bus_(bus) {}

    /** @copydoc usbpd::RegisterReader::read */
    bool read(uint8_t address, uint8_t reg, uint8_t* data, size_t count) override
    {
        return bus_.read(address, reg, data, count);
    }

    /** @copydoc usbpd::Fusb302Hal::write */
    bool write(uint8_t address, uint8_t reg, const uint8_t* bytes, size_t count) override
    {
        return bus_.write(address, reg, bytes, count);
    }

    /** @copydoc usbpd::Fusb302Hal::source5v */
    void source5v(bool enabled) override { (void)enabled; }
    /** @copydoc usbpd::Fusb302Hal::source5vEnabled */
    bool source5vEnabled() const override { return false; }

  private:
    SampleBus& bus_; ///< Shared register transport.
};
#endif
