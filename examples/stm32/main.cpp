/**
 * @file main.cpp
 * @brief Standalone STM32Cube/FreeRTOS Sink example for the F303RE, F446RE and H743ZI Nucleo boards.
 *
 * Connect I2C1 on PB8 (SCL) and PB9 (SDA) with external pull-ups. Connect the
 * controller's active-low ALERT or INT_N output to PB5. The green user LED
 * tracks the explicit PD contract. Run one of the nucleo_* PlatformIO targets
 * from the repository root.
 */
#include "usbpd_task.hpp"

#include "FreeRTOS.h"
#include "task.h"

extern "C" void xPortSysTickHandler();

namespace
{
I2C_HandleTypeDef i2c; ///< HAL handle shared by the read-only probe and selected controller.
constexpr uint16_t alertPin = GPIO_PIN_5; ///< Active-low controller interrupt on GPIOB.
constexpr uint32_t alertPriority = configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY; ///< IRQ priority for HAL callbacks that call FreeRTOS.
#if defined(STM32H7xx)
GPIO_TypeDef* const ledPort = GPIOB; ///< H743ZI green user LED port.
constexpr uint16_t ledPin = GPIO_PIN_0; ///< H743ZI green user LED pin.
#else
GPIO_TypeDef* const ledPort = GPIOA; ///< F303RE and F446RE green user LED port.
constexpr uint16_t ledPin = GPIO_PIN_5; ///< F303RE and F446RE green user LED pin.
#endif

/**
 * @brief Initialize the board pins and configure I2C1 for standard mode.
 * @return True when the HAL accepts the I2C configuration.
 */
bool initBoard()
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_SYSCFG_CLK_ENABLE();

    GPIO_InitTypeDef gpio{};
    gpio.Pin = ledPin;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    HAL_GPIO_Init(ledPort, &gpio);
    HAL_GPIO_WritePin(ledPort, ledPin, GPIO_PIN_RESET);

    gpio.Pin = alertPin;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOB, &gpio);

    gpio.Pin = GPIO_PIN_8 | GPIO_PIN_9;
    gpio.Mode = GPIO_MODE_AF_OD;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF4_I2C1;
    HAL_GPIO_Init(GPIOB, &gpio);

#if defined(STM32F3xx) || defined(STM32H7xx)
    __HAL_RCC_I2C1_CONFIG(RCC_I2C1CLKSOURCE_HSI);
#endif
    __HAL_RCC_I2C1_CLK_ENABLE();

    i2c.Instance = I2C1;
#if defined(STM32F4xx)
    i2c.Init.ClockSpeed = 100000;
    i2c.Init.DutyCycle = I2C_DUTYCYCLE_2;
#elif defined(STM32F3xx)
    i2c.Init.Timing = 0x00422627; // 8 MHz HSI, 125 ns timing counter.
#else
    i2c.Init.Timing = 0x70422627; // 64 MHz HSI divided by eight.
#endif
    i2c.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    return HAL_I2C_Init(&i2c) == HAL_OK;
}

/**
 * @brief Show the present contract state on the user LED.
 * @param active True for an active explicit PD contract.
 */
void setContractLed(bool active)
{
    HAL_GPIO_WritePin(ledPort, ledPin, active ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/**
 * @brief Start the USB PD Sink and delete the task if controller initialization fails.
 * @param context FreeRTOS task argument, unused.
 */
void pdTask(void* context)
{
    (void)context;
    pd_phy_stm32_config_t phy{};
    phy.hi2c = &i2c;
    phy.i2cTimeoutMs = 10;
    phy.sclPort = GPIOB;
    phy.sclPin = GPIO_PIN_8;
    phy.sdaPort = GPIOB;
    phy.sdaPin = GPIO_PIN_9;
    phy.alertGpio = GPIOB;
    phy.alertPinMask = alertPin;
    phy.alertPullMode = kHAL_GpioPullUp;
    phy.alertIRQn = EXTI9_5_IRQn;
    phy.alertPreemptPriority = alertPriority;
    runUsbPdTask(phy, setContractLed);
    vTaskDelete(nullptr);
}
} // namespace

/** @brief Initialize Cube HAL before launching the PD task and scheduler. */
int main()
{
    SystemCoreClockUpdate();
    if (HAL_Init() == HAL_OK && initBoard() &&
        xTaskCreate(pdTask, "usbpd", 1024, nullptr, 2, nullptr) == pdPASS)
    {
        vTaskStartScheduler();
    }
    for (;;)
        __WFI();
}

/** @brief Advance the HAL timebase and dispatch the RTOS tick once its scheduler is active. */
extern "C" void SysTick_Handler()
{
    HAL_IncTick();
    if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED)
        xPortSysTickHandler();
}

/** @brief Service the controller interrupt on PB5. */
extern "C" void EXTI9_5_IRQHandler()
{
    HAL_GPIO_EXTI_IRQHandler(alertPin);
}

/**
 * @brief Route the HAL GPIO interrupt to the USB PD adapter.
 * @param pin GPIO mask for the pending EXTI line.
 */
extern "C" void HAL_GPIO_EXTI_Callback(uint16_t pin)
{
    PD_PortStm32_DispatchExti(pin);
}

/**
 * @brief Supply storage for the FreeRTOS idle task.
 * @param[out] task Static task control block.
 * @param[out] stack Stack buffer.
 * @param[out] words Stack capacity in StackType_t elements.
 */
extern "C" void vApplicationGetIdleTaskMemory(StaticTask_t** task, StackType_t** stack,
                                              uint32_t* words)
{
    static StaticTask_t control; ///< Idle task control block, retained by FreeRTOS.
    static StackType_t memory[configMINIMAL_STACK_SIZE]; ///< Idle task stack.
    *task = &control;
    *stack = memory;
    *words = configMINIMAL_STACK_SIZE;
}

/**
 * @brief Supply storage for the FreeRTOS software timer task.
 * @param[out] task Static task control block.
 * @param[out] stack Stack buffer.
 * @param[out] words Stack capacity in StackType_t elements.
 */
extern "C" void vApplicationGetTimerTaskMemory(StaticTask_t** task, StackType_t** stack,
                                               uint32_t* words)
{
    static StaticTask_t control; ///< Timer task control block, retained by FreeRTOS.
    static StackType_t memory[configTIMER_TASK_STACK_DEPTH]; ///< Timer service stack.
    *task = &control;
    *stack = memory;
    *words = configTIMER_TASK_STACK_DEPTH;
}
