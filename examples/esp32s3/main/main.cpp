/**
 * @file main.cpp
 * @brief ESP-IDF Sink/UFP example with PTN5110 and read-only controller identification.
 *
 * Build from the esp32s3 example directory with ESP-IDF 5.x. The FreeRTOS timer tick
 * must be 1 kHz because the NXP PD deadlines are expressed in milliseconds.
 */
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "../../controller_bus.hpp"
#include "port/esp32s3/usb_pd_port_esp32s3.h"
#include "support/fsl_adapter_i2c.h"
#include "usbpd/ptn5110.hpp"
#if defined(USBPD_ENABLE_FUSB302B)
#include "usbpd/fusb302.hpp"
#endif

namespace
{
constexpr int sda = 18; ///< I2C SDA on the sample board.
constexpr int scl = 17; ///< I2C SCL on the sample board.
constexpr gpio_num_t alert = GPIO_NUM_8; ///< Shared active-low TCPC interrupt input.
constexpr char tag[] = "usbpd"; ///< ESP-IDF log tag for connector transitions.

/** @return Wrapping millisecond time since boot. */
uint32_t milliseconds() { return uint32_t(esp_timer_get_time() / 1000); }


#if defined(USBPD_ENABLE_FUSB302B)
/** @brief ESP-IDF GPIO and timing for the FUSB302B adapter. */
class FusbHal final : public ExampleFusbHal
{
  public:
    using ExampleFusbHal::ExampleFusbHal;
    bool interruptAsserted() const override { return gpio_get_level(alert) == 0; }
    uint32_t milliseconds() const override { return ::milliseconds(); }
    void delayUs(uint32_t microseconds) override { esp_rom_delay_us(microseconds); }
};
#endif

}

/** @brief Configure the native HAL, start PD and service the chosen backend in the main task. */
extern "C" void app_main()
{
    const gpio_config_t input{1ULL << alert, GPIO_MODE_INPUT, GPIO_PULLUP_ENABLE,
                              GPIO_PULLDOWN_DISABLE, GPIO_INTR_DISABLE};
    if (gpio_config(&input) != ESP_OK)
        return;

    static SampleBus board;
    const pd_i2c_esp32_config_t i2c{sda, scl, 400000, false};
    if (PD_I2cConfigureEsp32(0, &i2c, nullptr) != kStatus_PD_Success || !board.open(0))
        return;

    static pd_phy_esp32s3_config_t phy{};
    phy.base.alertPin = alert;
    phy.sdaPin = sda;
    phy.sclPin = scl;
    phy.i2cBusSpeed_Hz = 400000;
    phy.alertInterruptType = GPIO_INTR_LOW_LEVEL;
    phy.alertPullMode = kHAL_GpioPullUp;
    static usbpd::Ptn5110 nxp{phy.base, {milliseconds}};
#if defined(USBPD_ENABLE_FUSB302B)
    static FusbHal fusbHal{board};
    static Fusb302Modes fusbModes{fusb302Transport()};
    static usbpd::Fusb302 fusb{{}, &fusbHal, &fusbModes};
    static usbpd::Port pd{board, &fusb, &nxp};
#else
    static usbpd::Port pd{board, nullptr, &nxp};
#endif
    const auto result = pd.start();
    if (result != usbpd::StartResult::Started)
    {
        ESP_LOGE(tag, "USB PD start result %u", unsigned(result));
        return;
    }

    ESP_LOGI(tag, "Controller %u", unsigned(pd.identity().chip));
    bool contracted = false;
    for (;;)
    {
        pd.poll();
        const auto state = pd.state();
        if (state.contracted != contracted)
        {
            contracted = state.contracted;
            ESP_LOGI(tag, "Explicit contract %s", contracted ? "active" : "ended");
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}
