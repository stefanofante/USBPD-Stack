#include "support/fsl_os_abstraction.h"

#if defined(PD_CONFIG_TARGET_ARDUINO) && (PD_CONFIG_TARGET_ARDUINO)

#include <Arduino.h>
#include <stdlib.h>

#include "port/arduino/usb_pd_port_arduino.h"

#if defined(ARDUINO_ARCH_ESP32)
#include "freertos/FreeRTOS.h"

namespace
{
portMUX_TYPE criticalMux = portMUX_INITIALIZER_UNLOCKED; ///< Shared between the PD task and ISRs.
}
#endif

struct _osa_event
{
    volatile uint32_t flags;
    uint8_t autoClear;
};

struct _osa_mutex
{
    volatile bool locked;
};

extern "C" {

osa_status_t OSA_EventCreate(osa_event_handle_t *event, uint8_t autoClear)
{
    if ((event == NULL) || (*event != NULL))
    {
        return KOSA_StatusError;
    }

    osa_event_handle_t handle = static_cast<osa_event_handle_t>(malloc(sizeof(*handle)));
    if (handle == NULL)
    {
        return KOSA_StatusError;
    }

    handle->flags     = 0;
    handle->autoClear = autoClear;
    *event            = handle;
    return KOSA_StatusSuccess;
}

osa_status_t OSA_EventDestroy(osa_event_handle_t *event)
{
    if ((event == NULL) || (*event == NULL))
    {
        return KOSA_StatusError;
    }

    free(*event);
    *event = NULL;
    return KOSA_StatusSuccess;
}

osa_status_t OSA_EventSet(osa_event_handle_t *event, uint32_t flags)
{
    if ((event == NULL) || (*event == NULL))
    {
        return KOSA_StatusError;
    }

    PD_PortArduino_EnterCritical();
    (*event)->flags |= flags;
    PD_PortArduino_ExitCritical();
    return KOSA_StatusSuccess;
}

osa_status_t OSA_EventClear(osa_event_handle_t *event, uint32_t flags)
{
    if ((event == NULL) || (*event == NULL))
    {
        return KOSA_StatusError;
    }

    PD_PortArduino_EnterCritical();
    (*event)->flags &= ~flags;
    PD_PortArduino_ExitCritical();
    return KOSA_StatusSuccess;
}

osa_status_t OSA_EventGet(osa_event_handle_t *event, uint32_t mask, uint32_t *flags)
{
    if ((event == NULL) || (*event == NULL) || (flags == NULL))
    {
        return KOSA_StatusError;
    }

    PD_PortArduino_EnterCritical();
    *flags = (*event)->flags & mask;
    PD_PortArduino_ExitCritical();
    return KOSA_StatusSuccess;
}

osa_status_t OSA_EventWait(osa_event_handle_t *event,
                           uint32_t flagsToWait,
                           uint8_t clearOnExit,
                           uint32_t timeout,
                           uint32_t *setFlags)
{
    if ((event == NULL) || (*event == NULL))
    {
        return KOSA_StatusError;
    }

    if (setFlags)
        *setFlags = 0;
    const uint32_t startTick = millis();

    for (;;)
    {
        // The Arduino loop is inside a protocol wait. Keep PD deadlines advancing.
        PD_PortArduino_TaskTick();
        PD_PortArduino_EnterCritical();
        const uint32_t currentFlags = (*event)->flags & flagsToWait;
        if ((clearOnExit != 0U) || ((*event)->autoClear != 0U))
            (*event)->flags &= ~currentFlags;
        PD_PortArduino_ExitCritical();
        if (currentFlags != 0U)
        {
            if (setFlags != NULL)
            {
                *setFlags = currentFlags;
            }
            return KOSA_StatusSuccess;
        }

        if (timeout != osaWaitForever_c && millis() - startTick >= timeout)
            return KOSA_StatusTimeout;

        yield();
    }
}

osa_status_t OSA_MutexCreate(osa_mutex_handle_t *mutex)
{
    if ((mutex == NULL) || (*mutex != NULL))
    {
        return KOSA_StatusError;
    }

    osa_mutex_handle_t handle = static_cast<osa_mutex_handle_t>(malloc(sizeof(*handle)));
    if (handle == NULL)
    {
        return KOSA_StatusError;
    }

    handle->locked = false;
    *mutex         = handle;
    return KOSA_StatusSuccess;
}

osa_status_t OSA_MutexDestroy(osa_mutex_handle_t *mutex)
{
    if ((mutex == NULL) || (*mutex == NULL))
    {
        return KOSA_StatusError;
    }

    free(*mutex);
    *mutex = NULL;
    return KOSA_StatusSuccess;
}

osa_status_t OSA_MutexLock(osa_mutex_handle_t *mutex, uint32_t timeout)
{
    if ((mutex == NULL) || (*mutex == NULL))
    {
        return KOSA_StatusError;
    }

    uint32_t startTick = millis();

    for (;;)
    {
        PD_PortArduino_EnterCritical();
        bool available = !(*mutex)->locked;
        if (available)
        {
            (*mutex)->locked = true;
            PD_PortArduino_ExitCritical();
            return KOSA_StatusSuccess;
        }
        PD_PortArduino_ExitCritical();

        if (timeout != osaWaitForever_c)
        {
            uint32_t elapsed = millis() - startTick;
            if (elapsed >= timeout)
            {
                return KOSA_StatusTimeout;
            }
        }

        yield();
    }
}

osa_status_t OSA_MutexUnlock(osa_mutex_handle_t *mutex)
{
    if ((mutex == NULL) || (*mutex == NULL))
    {
        return KOSA_StatusError;
    }

    PD_PortArduino_EnterCritical();
    (*mutex)->locked = false;
    PD_PortArduino_ExitCritical();
    return KOSA_StatusSuccess;
}

void PD_PortArduino_EnterCritical(void)
{
#if defined(ARDUINO_ARCH_ESP32)
    portENTER_CRITICAL_SAFE(&criticalMux);
#else
    noInterrupts();
#endif
}

void PD_PortArduino_ExitCritical(void)
{
#if defined(ARDUINO_ARCH_ESP32)
    portEXIT_CRITICAL_SAFE(&criticalMux);
#else
    interrupts();
#endif
}

} /* extern "C" */

#endif /* PD_CONFIG_TARGET_ARDUINO */
