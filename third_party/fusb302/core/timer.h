/*******************************************************************************
 * @file third_party/fusb302/core/timer.h
 * @brief Embedded timer storage and deadline API for the FUSB302 state machines.
 *
 * @details Initialize each TimerObj by starting or disabling it before querying.
 * State owners call TimerExpired() to consume a due event. A scheduling
 * caller uses TimerRemaining() to get a delay in platform ticks. Zero
 * means disabled and one indicates an already due deadline. Use the
 * clock scale supplied by the platform implementation.
 * @author   USB PD Firmware Team
 *
 * Copyright 2018 ON Semiconductor. All rights reserved.
 *
 * This software and/or documentation is licensed by ON Semiconductor under
 * limited terms and conditions. The terms and conditions pertaining to the
 * software and/or documentation are available at
 * http://www.onsemi.com/site/pdf/ONSEMI_T&C.pdf
 * ("ON Semiconductor Standard Terms and Conditions of Sale, Section 8 Software").
 *
 * DO NOT USE THIS SOFTWARE AND/OR DOCUMENTATION UNLESS YOU HAVE CAREFULLY
 * READ AND YOU AGREE TO THE LIMITED TERMS AND CONDITIONS. BY USING THIS
 * SOFTWARE AND/OR DOCUMENTATION, YOU AGREE TO THE LIMITED TERMS AND CONDITIONS.
 ******************************************************************************/
#ifndef _FSC_TIMER_H_
#define _FSC_TIMER_H_

#include "platform.h"

#ifdef __cplusplus
extern "C"
{
#endif

#define TIMER_DISABLE_COUNT 4 /* Extra expiration checks before auto-disable. */

    /* Struct object to contain the timer related members */
    struct TimerObj
    {
        FSC_U32 starttime_;    /* Time-stamp when timer started */
        FSC_U32 period_;       /* Timer period */
        FSC_U8  disablecount_; /* Auto-disable timers if they keep getting
                                * checked and aren't explicitly disabled.
                                */
    };

    /**
     * @brief Start the timer Records the current system timestamp as well as the time value
     * @param[out] obj Timer object whose start tick, period and expiration budget are initialized.
     * @param time Delay in platform ticks. A zero value is treated as one tick.
     */
    void TimerStart(struct TimerObj* obj, FSC_U32 time);

    /**
     * @brief Restart the timer using the last used delay value.
     * @param[in,out] obj Timer whose timestamp and expiration budget are refreshed. A disabled
     *     timer remains disabled.
     */
    void TimerRestart(struct TimerObj* obj);

    /**
     * @brief Set time and period to zero to indicate no current period.
     * @param[in,out] obj Timer whose period and start tick are cleared.
     */
    void     TimerDisable(struct TimerObj* obj);
    /**
     * @brief Report whether the timer has no active period.
     * @param[in] obj Timer whose period is queried.
     * @return TRUE if no period is armed.
     */
    FSC_BOOL TimerDisabled(struct TimerObj* obj);

    /**
     * @brief Determine if timer has expired Check the current system time stamp against
     * (start_time + time_period)
     * @param[in,out] obj Timer whose expiration budget may be decremented and period disarmed.
     * @return TRUE once elapsed ticks reach the period. FALSE if disabled or not yet due.
     */
    FSC_BOOL TimerExpired(struct TimerObj* obj);

    /**
     * @brief Query remaining platform ticks without consuming an expiration check.
     * @param[in] obj Timer to query without changing its expiration budget.
     * @return Remaining ticks, one if already due, or zero if disabled.
     */
    FSC_U32 TimerRemaining(const struct TimerObj* obj);

#ifdef __cplusplus
} // extern "C"
#endif

#endif /* _FSC_TIMER_H_ */
