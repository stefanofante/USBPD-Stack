/**
 * @file sdk_bus.hpp
 * @brief Register reader sharing the board I2C bus with the PTN5110 SDK adapter.
 *
 * Configure the platform I2C driver before calling open() and keep the reader alive
 * for as long as the port controller may use the bus.
 */
#pragma once

#include "usbpd/port.hpp"
#include "usb_pd_i2c.h"

/** @brief Read controller registers using the configured SDK I2C adapter. */
class SampleBus final : public usbpd::RegisterReader
{
  public:
    SampleBus() = default;
    SampleBus(const SampleBus&) = delete;
    SampleBus& operator=(const SampleBus&) = delete;

    /**
     * @brief Acquire a reference to the configured MCU I2C bus.
     * @param instance MCU-side bus index.
     * @return True when the reference is available for probe reads.
     */
    bool open(uint8_t instance)
    {
        return !bus_ && PD_I2cInit(&bus_, instance, 0, nullptr) == kStatus_PD_Success;
    }

    /** @brief Release the example's reference to the I2C bus. */
    ~SampleBus() override
    {
        if (bus_)
            PD_I2cDeinit(bus_);
    }

    /** @copydoc usbpd::RegisterReader::read */
    bool read(uint8_t address, uint8_t reg, uint8_t* data, size_t count) override
    {
        return PD_I2cReadBlocking(bus_, address, reg, 1, data, count) == kStatus_PD_Success;
    }

    /**
     * @brief Write a register and its payload through the board I2C adapter.
     * @param address Seven-bit controller address.
     * @param reg Starting register.
     * @param bytes Immutable data transferred to the controller.
     * @param count Payload size in bytes.
     * @return True when the write completes.
     */
    bool write(uint8_t address, uint8_t reg, const uint8_t* bytes, size_t count)
    {
        return PD_I2cWriteBlocking(bus_, address, reg, 1, const_cast<uint8_t*>(bytes), count) ==
               kStatus_PD_Success;
    }

  private:
    usb_pd_i2c_handle bus_ = nullptr; ///< Reference-counted SDK I2C instance.
};
