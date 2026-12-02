/**
 * @file usb_pd_port_arduino.cpp
 * @brief Arduino cooperative task scheduler for USB PD stack
 *
 * @details Implements a lightweight cooperative multitasking approach using
 *          micros() polling. No hardware timers or RTOS are required. The user
 *          must call PD_PortArduino_TaskTick() from their loop() function.
 *
 * @author Stefano Fante (STLINE SRL)
 * @date 2025
 */

#include "usb_pd_config.h"

#if defined(PD_CONFIG_TARGET_ARDUINO) && (PD_CONFIG_TARGET_ARDUINO)

#include "port/arduino/usb_pd_port_arduino.h"

#include <Arduino.h>
#include <stddef.h>
#include <string.h>

#include "usb_pd_timer.h"

extern "C" void PD_TimerIsrFunction(pd_handle pdHandle);

namespace
{
/** @brief Array of registered PD instances */
static pd_instance_t *s_registeredInstances[PD_CONFIG_MAX_PORT];

/** @brief Last micros() value when a 1ms tick was processed */
static uint32_t s_lastTickMicros;
static bool s_clockStarted; ///< The cooperative timer has at least one registered port.

static pd_instance_t *s_ticking[PD_CONFIG_MAX_PORT]; ///< References pinned for the current tick.
static bool s_tickInProgress; ///< Only one task may advance the cooperative clock.

}

extern "C" {

/**
 * @brief Register a PD instance with the Arduino port layer
 *
 * @param[in] instance Pointer to the PD instance to register
 *
 * @details Adds the instance to the internal registry and initializes the
 *          micros() timestamp for cooperative scheduling. Uses PD_PortArduino_EnterCritical()
 *          for thread safety.
 *
 * @note If this is the first instance, s_lastTickMicros is initialized to
 *       enable PD_PortArduino_TaskTick() operation.
 */
void PD_PortArduino_RegisterInstance(pd_instance_t *instance)
{
    if (instance == NULL)
    {
        return;
    }

    PD_PortArduino_EnterCritical();
    for (size_t i = 0; i < PD_CONFIG_MAX_PORT; ++i)
    {
        if (s_registeredInstances[i] == instance)
        {
            PD_PortArduino_ExitCritical();
            return;
        }
    }

    for (size_t i = 0; i < PD_CONFIG_MAX_PORT; ++i)
    {
        if (s_registeredInstances[i] == NULL)
        {
            s_registeredInstances[i] = instance;
            if (!s_clockStarted)
            {
                s_lastTickMicros = micros();
                s_clockStarted = true;
            }
            break;
        }
    }
    PD_PortArduino_ExitCritical();
}

/**
 * @brief Unregister a PD instance from the Arduino port layer
 *
 * @param[in] instance Pointer to the PD instance to unregister
 *
 * @details Removes the instance from the registry. If no instances remain,
 *          resets s_lastTickMicros to 0 to stop PD_PortArduino_TaskTick().
 *
 * @note Uses PD_PortArduino_EnterCritical() to prevent race conditions during unregistration.
 */
void PD_PortArduino_UnregisterInstance(pd_instance_t *instance)
{
    if (instance == NULL)
    {
        return;
    }

    bool anyInstance = false;

    PD_PortArduino_EnterCritical();
    for (size_t i = 0; i < PD_CONFIG_MAX_PORT; ++i)
    {
        if (s_registeredInstances[i] == instance)
        {
            s_registeredInstances[i] = NULL;
        }
        if (s_registeredInstances[i] != NULL)
        {
            anyInstance = true;
        }
    }

    if (!anyInstance)
    {
        s_clockStarted = false;
    }
    for (size_t i = 0; i < PD_CONFIG_MAX_PORT; ++i)
    {
        while (s_ticking[i] == instance)
        {
            PD_PortArduino_ExitCritical();
            yield();
            PD_PortArduino_EnterCritical();
        }
    }
    PD_PortArduino_ExitCritical();
}

/**
 * @brief Cooperative task tick function to be called from Arduino loop()
 *
 * @details Polls micros() and invokes PD_TimerIsrFunction() for each
 *          registered instance when 1ms has elapsed. Implements a catch-up
 *          mechanism (up to 8 ticks) to handle loop delays.
 *
 * @note This function MUST be called regularly from loop() for the USB PD
 *       stack to operate correctly. Missing calls will delay timer events.
 *
 * @warning The catch-up is bounded to 8ms to avoid starving the main loop.
 */
void PD_PortArduino_TaskTick(void)
{
    PD_PortArduino_EnterCritical();
    if (!s_clockStarted || s_tickInProgress)
    {
        PD_PortArduino_ExitCritical();
        return;
    }

    const uint32_t elapsed = static_cast<uint32_t>(micros() - s_lastTickMicros);
    uint32_t tickBudget = elapsed / 1000U;
    if (tickBudget == 0U)
    {
        PD_PortArduino_ExitCritical();
        return;
    }
    if (tickBudget > 8U)
        tickBudget = 8U;

    s_lastTickMicros += tickBudget * 1000U;
    s_tickInProgress = true;
    memcpy(s_ticking, s_registeredInstances, sizeof(s_ticking));
    PD_PortArduino_ExitCritical();

    while (tickBudget-- > 0U)
    {
        for (auto *instance : s_ticking)
        {
            if (instance != nullptr)
                PD_TimerIsrFunction((pd_handle)instance);
        }
    }

    PD_PortArduino_EnterCritical();
    memset(s_ticking, 0, sizeof(s_ticking));
    s_tickInProgress = false;
    PD_PortArduino_ExitCritical();
}

/**
 * @brief Wait for a controller settling interval using the Arduino clock.
 * @param microseconds Busy-wait duration.
 */
void PD_WaitUsec(uint32_t microseconds)
{
    delayMicroseconds(microseconds);
}

}

#endif /* PD_CONFIG_TARGET_ARDUINO */
