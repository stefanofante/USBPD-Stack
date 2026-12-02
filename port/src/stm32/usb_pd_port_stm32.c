/**
 * @file usb_pd_port_stm32.c
 * @brief STM32 port layer implementation for USB PD stack
 *
 * @details Provides FreeRTOS-based timer orchestration for STM32 platforms.
 *          Uses a 1ms software timer to drive the PD stack's protocol timing.
 *
 * @author Stefano Fante (STLINE SRL)
 * @date 2025
 */

#include "usb_pd_config.h"

#if defined(PD_CONFIG_TARGET_STM32) && (PD_CONFIG_TARGET_STM32)

#include "port/stm32/usb_pd_port_stm32.h"

#include <stddef.h>
#include <string.h>

#include "FreeRTOS.h"
#include "timers.h"
#include "usb_pd_timer.h"

/** @brief External timer ISR function from USB PD core */
extern void PD_TimerIsrFunction(pd_handle pdHandle);

/** @brief Storage for the 1 ms FreeRTOS timer. */
static StaticTimer_t s_timerStorage;
/** @brief Timer handle retained across port close and reopen. */
static TimerHandle_t s_timerHandle;
static bool s_timerStarting; /**< One task owns timer creation and start. */
static bool s_timerStarted; /**< The timer daemon accepted the start command. */
static pd_instance_t *s_registered[PD_CONFIG_MAX_PORT]; /**< Ports eligible for the next tick. */
static pd_instance_t *s_ticking; /**< Live reference held by the timer daemon. */

/**
 * @brief Tick each registered port while pinning its instance for the callback.
 * @param timer FreeRTOS timer handle, unused.
 */
static void PD_PortStm32_TimerCallback(TimerHandle_t timer)
{
    (void)timer;
    OSA_SR_ALLOC();
    for (size_t i = 0; i < PD_CONFIG_MAX_PORT; ++i)
    {
        OSA_ENTER_CRITICAL();
        pd_instance_t *instance = s_registered[i];
        s_ticking = instance;
        OSA_EXIT_CRITICAL();

        if (instance != NULL)
            PD_TimerIsrFunction((pd_handle)instance);

        OSA_ENTER_CRITICAL();
        s_ticking = NULL;
        OSA_EXIT_CRITICAL();
    }
}

/**
 * @brief Start the timer daemon entry once, serializing creation without holding an RTOS spinlock.
 * @return True when the timer is running or its start command was queued.
 */
static bool PD_PortStm32_EnsureTimer(void)
{
    OSA_SR_ALLOC();
    OSA_ENTER_CRITICAL();
    if (s_timerStarted || s_timerStarting)
    {
        const bool started = s_timerStarted;
        OSA_EXIT_CRITICAL();
        return started;
    }
    s_timerStarting = true;
    OSA_EXIT_CRITICAL();

    const TickType_t period = pdMS_TO_TICKS(1);
    if (s_timerHandle == NULL && period != 0)
    {
        s_timerHandle = xTimerCreateStatic("pd_tick", period, pdTRUE, NULL,
                                           PD_PortStm32_TimerCallback, &s_timerStorage);
    }
    const bool started = s_timerHandle != NULL && xTimerStart(s_timerHandle, 0) == pdPASS;

    OSA_ENTER_CRITICAL();
    s_timerStarted = started;
    s_timerStarting = false;
    OSA_EXIT_CRITICAL();
    return started;
}

bool PD_PortStm32_RegisterInstance(pd_instance_t *instance)
{
    if (instance == NULL || !PD_PortStm32_EnsureTimer())
        return false;

    OSA_SR_ALLOC();
    OSA_ENTER_CRITICAL();
    for (size_t i = 0; i < PD_CONFIG_MAX_PORT; ++i)
    {
        if (s_registered[i] == instance || s_registered[i] == NULL)
        {
            s_registered[i] = instance;
            OSA_EXIT_CRITICAL();
            return true;
        }
    }
    OSA_EXIT_CRITICAL();
    return false;
}

void PD_PortStm32_UnregisterInstance(pd_instance_t *instance)
{
    if (instance == NULL)
        return;

    OSA_SR_ALLOC();
    OSA_ENTER_CRITICAL();
    for (size_t i = 0; i < PD_CONFIG_MAX_PORT; ++i)
    {
        if (s_registered[i] == instance)
            s_registered[i] = NULL;
    }

    /* The timer daemon can already hold this pointer on a different core. */
    while (s_ticking == instance)
    {
        OSA_EXIT_CRITICAL();
        vTaskDelay(1);
        OSA_ENTER_CRITICAL();
    }
    OSA_EXIT_CRITICAL();
}

#endif /* PD_CONFIG_TARGET_STM32 */
