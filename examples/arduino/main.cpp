/**
 * @file main.cpp
 * @brief Arduino Sink/UFP example using the same API with read-only controller detection.
 *
 * Build with the usbpd_example_arduino PlatformIO environment at the repository root.
 * Adjust I2C pins, ALERT input and strapped addresses to the board.
 */
#include <Arduino.h>
#include <Wire.h>

#include "../controller_bus.hpp"
#include "port/arduino/usb_pd_port_arduino.h"
#include "support/fsl_adapter_i2c.h"
#include "usbpd/ptn5110.hpp"
#if defined(USBPD_ENABLE_FUSB302B)
#include "usbpd/fusb302.hpp"
#endif

namespace
{
constexpr int alertPin = 8; ///< INT_N for FUSB302B or ALERT for PTN5110.
constexpr int sdaPin = 18; ///< I2C SDA on the sample ESP32-S3 wiring.
constexpr int sclPin = 17; ///< I2C SCL on the sample ESP32-S3 wiring.

#if defined(USBPD_ENABLE_FUSB302B)
/** @brief Arduino GPIO and timing for INT_N and register processing. */
class FusbHal final : public ExampleFusbHal
{
  public:
    using ExampleFusbHal::ExampleFusbHal;
    bool interruptAsserted() const override { return digitalRead(alertPin) == LOW; }
    uint32_t milliseconds() const override { return millis(); }
    void delayUs(uint32_t microseconds) override { delayMicroseconds(microseconds); }
};
#endif

SampleBus board; ///< Borrowed I2C reader for controller identification.
pd_phy_arduino_config_t phy{}; ///< Persistent native PTN5110 wiring description.
usbpd::Ptn5110 nxp{phy.base, {[]() -> uint32_t { return millis(); }}}; ///< PTN5110 controller adapter.
#if defined(USBPD_ENABLE_FUSB302B)
FusbHal fusbHal{board}; ///< Board operations for the optional FUSB302B.
Fusb302Modes fusbModes{fusb302Transport()}; ///< Generic policy for the optional FUSB302B.
usbpd::Fusb302 fusb{{}, &fusbHal, &fusbModes}; ///< Adapter linked with the local FUSB302B core.
usbpd::Port pd{board, &fusb, &nxp};
#else
usbpd::Port pd{board, nullptr, &nxp};
#endif
}

/** @brief Configure the sample wiring and select the installed IC. */
void setup()
{
    Serial.begin(115200);
    pinMode(alertPin, INPUT_PULLUP);
#if defined(ARDUINO_ARCH_ESP32)
    if (!Wire.begin(sdaPin, sclPin, 400000))
        return;
#endif
    const pd_i2c_arduino_config_t i2c{&Wire, sdaPin, sclPin, 400000, false};
    if (PD_I2cConfigureArduino(0, &i2c, nullptr) != kStatus_PD_Success || !board.open(0))
        return;

    phy.base.alertPin = alertPin;
    phy.wire = &Wire;
    phy.sdaPin = sdaPin;
    phy.sclPin = sclPin;
    phy.i2cBusSpeed_Hz = 400000;
    phy.alertPullMode = kHAL_GpioPullUp;
    phy.alertActiveLow = true;
    const auto result = pd.start();
    Serial.print("USB PD start result ");
    Serial.println(unsigned(result));
    Serial.print("Controller ");
    Serial.println(unsigned(pd.identity().chip));
}

/** @brief Poll the selected chip and report explicit contract transitions. */
void loop()
{
    static bool contracted = false; ///< Last contract state printed on the serial console.
    pd.poll();
    const auto state = pd.state();
    if (state.contracted != contracted)
    {
        contracted = state.contracted;
        Serial.println(contracted ? "PD contract active" : "PD contract ended");
    }
}
