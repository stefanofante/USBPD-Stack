/**
 * @file usb_pd_timer.c
 * @brief USB PD protocol timer management
 *
 * @details Implements software timers for USB Power Delivery state machine.
 *          Uses bitmaps for timer state tracking (running/timeout) and 1ms ISR
 *          for decrement-based countdown. Timers are spec-compliant for PD 2.0/3.0.
 *
 * @copyright Copyright 2016 - 2017 NXP
 * @copyright All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "usb_pd_config.h"
#include "usb_pd.h"
#include "usb_pd_phy.h"
#include "usb_pd_timer.h"
#include "usb_pd_interface.h"
#if (defined PD_CONFIG_ALT_MODE_SUPPORT) && (PD_CONFIG_ALT_MODE_SUPPORT)
#include "usb_pd_alt_mode.h"
#endif

/*******************************************************************************
 * Definitions
 ******************************************************************************/

/*******************************************************************************
 * Prototypes
 ******************************************************************************/

/*******************************************************************************
 * Variables
 ******************************************************************************/

/*******************************************************************************
 * Code
 ******************************************************************************/

/**
 * @brief Check if a timer bit is set in a bitmap array
 *
 * @param[in] dataArray Pointer to 32-bit bitmap array (running or timeout state)
 * @param[in] timrName Timer identifier
 * @return 1 if bit is set, 0 otherwise
 *
 * @details Uses bitwise operations to efficiently check timer state in packed bitmaps.
 */
static uint8_t PD_TimerCheckBit(volatile uint32_t *dataArray, tTimer_t timrName)
{
    if ((unsigned)timrName >= PD_MAX_TIMER_COUNT)
    {
        return 0;
    }

    /* timr is not running */
    if ((dataArray[((uint8_t)timrName / 32U)] & (0x00000001UL << ((uint8_t)timrName & 0x1FU))) != 0U)
    {
        return 1;
    }
    return 0;
}

/**
 * @brief Clear a timer (stop and reset)
 *
 * @param[in] pdHandle PD instance handle
 * @param[in] timrName Timer identifier
 * @return kStatus_PD_Success on success, kStatus_PD_Error if invalid timer
 *
 * @details Clears both running and timeout states. Thread-safe via critical section.
 */
pd_status_t PD_TimerClear(pd_handle pdHandle, tTimer_t timrName)
{
    uint32_t bitMape;
    pd_instance_t *pdInstance = (pd_instance_t *)pdHandle;
    OSA_SR_ALLOC();

    if ((unsigned)timrName >= PD_MAX_TIMER_COUNT)
    {
        return kStatus_PD_Error;
    }

    bitMape = (uint32_t)(0x00000001UL << ((uint8_t)timrName & 0x1FU));

    OSA_ENTER_CRITICAL();
    pdInstance->timrsRunningState[((uint8_t)timrName / 32U)] &= (~bitMape);
    pdInstance->timrsTimeOutState[((uint8_t)timrName / 32U)] &= (~bitMape);
    OSA_EXIT_CRITICAL();

    return kStatus_PD_Success;
}

/**
 * @brief Check if a timer has started (running or timed out)
 *
 * @param[in] pdHandle PD instance handle
 * @param[in] timrName Timer identifier
 * @return 1 if timer has started, 0 otherwise
 *
 * @details Returns true if timer is currently running OR has already timed out.
 */
uint8_t PD_TimerCheckStarted(pd_handle pdHandle, tTimer_t timrName)
{
    pd_instance_t *pdInstance = (pd_instance_t *)pdHandle;
    OSA_SR_ALLOC();
    OSA_ENTER_CRITICAL();
    const uint8_t started = PD_TimerCheckBit(pdInstance->timrsRunningState, timrName) ||
                            PD_TimerCheckBit(pdInstance->timrsTimeOutState, timrName);
    OSA_EXIT_CRITICAL();
    return started;
}

/**
 * @brief Start a timer with specified duration
 *
 * @param[in] pdHandle PD instance handle
 * @param[in] timrName Timer identifier
 * @param[in] timrTime Duration in milliseconds (must be > 0)
 * @return kStatus_PD_Success on success, kStatus_PD_Error if invalid parameters
 *
 * @details Sets running state, clears timeout state, and initializes countdown value.
 *          Thread-safe via critical section.
 */
pd_status_t PD_TimerStart(pd_handle pdHandle, tTimer_t timrName, uint16_t timrTime)
{
    uint32_t bitMape;
    pd_instance_t *pdInstance = (pd_instance_t *)pdHandle;
    OSA_SR_ALLOC();

    if ((unsigned)timrName >= PD_MAX_TIMER_COUNT)
    {
        return kStatus_PD_Error;
    }
    if (timrTime == 0U)
    {
        return kStatus_PD_Error;
    }

    bitMape = (uint32_t)(0x00000001UL << ((uint8_t)timrName & 0x1FU));

    OSA_ENTER_CRITICAL();
    pdInstance->timrsTimeValue[timrName] = timrTime;
    pdInstance->timrsTimeOutState[((uint8_t)timrName / 32U)] &= (~(bitMape));
    pdInstance->timrsRunningState[((uint8_t)timrName / 32U)] |= bitMape;
    OSA_EXIT_CRITICAL();

    return kStatus_PD_Success;
}

/**
 * @brief Check if timer is invalid or has timed out
 *
 * @param[in] pdHandle PD instance handle
 * @param[in] timrName Timer identifier
 * @return 1 if timer is not running (invalid or timed out), 0 if running
 *
 * @details Used by policy engine to check if timer has expired.
 */
uint8_t PD_TimerCheckInvalidOrTimeOut(pd_handle pdHandle, tTimer_t timrName)
{
    pd_instance_t *pdInstance = (pd_instance_t *)pdHandle;

    OSA_SR_ALLOC();
    OSA_ENTER_CRITICAL();
    const uint8_t result = (PD_TimerCheckBit(&pdInstance->timrsRunningState[0], timrName) == 0U) ? 1U : 0U;
    OSA_EXIT_CRITICAL();
    return result;
}

/**
 * @brief Check if timer has validly timed out
 *
 * @param[in] pdHandle PD instance handle
 * @param[in] timrName Timer identifier
 * @return 1 if timer has timed out, 0 otherwise
 *
 * @details Checks the timeout state bitmap to determine if timer expired.
 */
uint8_t PD_TimerCheckValidTimeOut(pd_handle pdHandle, tTimer_t timrName)
{
    pd_instance_t *pdInstance = (pd_instance_t *)pdHandle;

    OSA_SR_ALLOC();
    OSA_ENTER_CRITICAL();
    const uint8_t result = PD_TimerCheckBit(&pdInstance->timrsTimeOutState[0], timrName);
    OSA_EXIT_CRITICAL();
    return result;
}

/**
 * @brief Cancel a range of timers
 *
 * @param[in] pdHandle PD instance handle
 * @param[in] timrBegin Start of timer range (inclusive)
 * @param[in] timrEnd End of timer range (inclusive)
 *
 * @details Clears both running and timeout states for all timers in range.
 *          Thread-safe via critical section.
 */
void PD_TimerCancelAllTimers(pd_handle pdHandle, tTimer_t timrBegin, tTimer_t timrEnd)
{
    uint8_t index;
    uint32_t bitMape;
    pd_instance_t *pdInstance = (pd_instance_t *)pdHandle;
    OSA_SR_ALLOC();

    if ((unsigned)timrBegin >= PD_MAX_TIMER_COUNT || (unsigned)timrEnd >= PD_MAX_TIMER_COUNT)
    {
        return;
    }
    OSA_ENTER_CRITICAL();
    for (index = (uint8_t)timrBegin; index <= (uint8_t)timrEnd; ++index)
    {
        bitMape = (uint32_t)(0x00000001UL << (index & 0x1FU));
        pdInstance->timrsRunningState[(index / 32U)] &= (~bitMape);
        pdInstance->timrsTimeOutState[(index / 32U)] &= (~bitMape);
    }
    OSA_EXIT_CRITICAL();
}

/**
 * @brief Advance the active protocol timers by one millisecond.
 * @param[in] pdHandle Port pinned by the caller for the entire tick.
 * @details Call from the FreeRTOS timer task or Arduino cooperative scheduler.
 *          Publishes all expired flags before notifying the port task.
 */
void PD_TimerIsrFunction(pd_handle pdHandle)
{
    pd_instance_t *pdInstance = (pd_instance_t *)pdHandle;
    bool wakeTask = false;
    OSA_SR_ALLOC();

    if (pdInstance == NULL)
        return;

    OSA_ENTER_CRITICAL();
    for (uint8_t index = 0; index < (((uint8_t)tTimerCount + 31U) / 32U); ++index)
    {
        uint32_t running = pdInstance->timrsRunningState[index];
        while (running != 0U)
        {
            const unsigned bit = (unsigned)__builtin_ctz(running);
            const uint32_t mask = UINT32_C(1) << bit;
            const unsigned timer = index * 32U + bit;
            running &= ~mask;
            if (timer >= (unsigned)tTimerCount)
                continue;

            if (--pdInstance->timrsTimeValue[timer] == 0U)
            {
                pdInstance->timrsRunningState[index] &= ~mask;
                pdInstance->timrsTimeOutState[index] |= mask;
                wakeTask |= timer != (unsigned)tMsgHardResetCompleteTimer;
            }
        }
    }
    OSA_EXIT_CRITICAL();

    /* Publish the expired flags before waking the task on the other core. */
    if (wakeTask)
        PD_StackSetEvent(pdInstance, PD_TASK_EVENT_TIME_OUT);
#if (defined PD_CONFIG_ALT_MODE_SUPPORT) && (PD_CONFIG_ALT_MODE_SUPPORT)
    PD_AltModeTimer1msISR();
#endif
}

/**
 * @brief Initialize timer subsystem for a PD instance
 *
 * @param[in] pdHandle PD instance handle
 *
 * @details Clears all timer bitmaps and countdown values to zero.
 */
void PD_TimerInit(pd_handle pdHandle)
{
    uint8_t index8;
    pd_instance_t *pdInstance = (pd_instance_t *)pdHandle;

    for (index8 = 0; index8 < ((PD_MAX_TIMER_COUNT + 31U) / 32U); ++index8)
    {
        pdInstance->timrsRunningState[index8] = 0;
        pdInstance->timrsTimeOutState[index8] = 0;
    }
    for (index8 = 0; index8 < PD_MAX_TIMER_COUNT; ++index8)
    {
        pdInstance->timrsTimeValue[index8] = 0;
    }
}

/**
 * @brief Check if any timers are currently running
 *
 * @param[in] pdHandle PD instance handle
 * @return 1 if any timer is running, 0 if all idle
 *
 * @details Scans all running state bitmaps for non-zero values.
 */
uint8_t PD_TimerBusy(pd_handle pdHandle)
{
    pd_instance_t *pdInstance = (pd_instance_t *)pdHandle;
    uint8_t busy = 0;
    OSA_SR_ALLOC();
    OSA_ENTER_CRITICAL();
    for (unsigned index = 0; index < (((unsigned)tTimerCount + 31U) / 32U); ++index)
    {
        if (pdInstance->timrsRunningState[index] != 0U)
        {
            busy = 1U;
            break;
        }
    }
    OSA_EXIT_CRITICAL();
    return busy;
}
