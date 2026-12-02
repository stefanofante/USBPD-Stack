/**
 * @file usbpd_task.cpp
 * @brief USB PD Sink task with controller identification for STM32Cube HAL and FreeRTOS.
 *
 * Set configTICK_RATE_HZ to 1000, initialize I2C and GPIO clocks in Cube, and forward
 * the configured EXTI interrupt to PD_PortStm32_DispatchExti().
 */
#include "usbpd_task.hpp"
#include "../controller_bus.hpp"

#include "FreeRTOS.h"
#include "task.h"
#include "support/fsl_adapter_i2c.h"
#include "usbpd/ptn5110.hpp"
#if defined(USBPD_ENABLE_FUSB302B)
#include "usbpd/fusb302.hpp"
#endif

#if defined(USBPD_ENABLE_FUSB302B)
namespace
{
/** @brief STM32 GPIO and timing for the FUSB302B adapter. */
class FusbHal final : public ExampleFusbHal
{
  public:
    /**
     * @brief Keep the shared bus and controller interrupt wiring.
     * @param bus Initialized I2C register transport.
     * @param phy Cube wiring for INT_N or ALERT.
     */
    FusbHal(SampleBus& bus, const pd_phy_stm32_config_t& phy) : ExampleFusbHal(bus), phy_(phy) {}
    bool interruptAsserted() const override
    {
        return HAL_GPIO_ReadPin(phy_.alertGpio, phy_.alertPinMask) == GPIO_PIN_RESET;
    }
    uint32_t milliseconds() const override { return HAL_GetTick(); }
    void delayUs(uint32_t microseconds) override
    {
        const auto start = DWT->CYCCNT;
        const auto cycles = (SystemCoreClock / 1000000u) * microseconds;
        while (uint32_t(DWT->CYCCNT - start) < cycles)
            __NOP();
    }

  private:
    const pd_phy_stm32_config_t& phy_; ///< Board wiring kept alive by the Cube task.
};
}
#endif

void runUsbPdTask(pd_phy_stm32_config_t& phy, void (*contractChanged)(bool))
{
    SampleBus board;
    const pd_i2c_stm32_config_t i2c{phy.hi2c, phy.i2cTimeoutMs, phy.sclPort, phy.sclPin,
                                 phy.sdaPort, phy.sdaPin};
    const auto instance = uint8_t(phy.base.i2cInstance);
    if (PD_I2cConfigureStm32(instance, &i2c, nullptr) != kStatus_PD_Success || !board.open(instance))
        return;

    usbpd::Ptn5110 nxp{phy.base, {[]() -> uint32_t { return HAL_GetTick(); }}};
#if defined(USBPD_ENABLE_FUSB302B)
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
#if defined(STM32H7xx)
    // Unlock the Cortex-M7 DWT registers so delayUs also works without a debugger.
    DWT->LAR = 0xC5ACCE55u;
#endif
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    FusbHal fusbHal{board, phy};
    Fusb302Modes fusbModes{fusb302Transport()};
    usbpd::Fusb302 fusb{{}, &fusbHal, &fusbModes};
    usbpd::Port pd{board, &fusb, &nxp};
#else
    usbpd::Port pd{board, nullptr, &nxp};
#endif
    if (pd.start() != usbpd::StartResult::Started)
        return;

    bool contracted = false;
    for (;;)
    {
        pd.poll();
        const auto state = pd.state();
        if (state.contracted != contracted)
        {
            contracted = state.contracted;
            if (contractChanged)
                contractChanged(contracted);
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}
