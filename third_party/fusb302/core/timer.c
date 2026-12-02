/*******************************************************************************
 * @file third_party/fusb302/core/timer.c
 * @brief Port timer implementation over the board's wrapping tick counter.
 *
 * @details The state machine arms an embedded TimerObj with a platform tick interval.
 * TimerExpired() consumes expiration checks toward automatic disarm.
 * TimerRemaining() reads the deadline without consuming that budget so the
 * scheduler can call core_get_next_timeout() independently. Durations use
 * unsigned elapsed-time arithmetic across a clock rollover.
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
#include "timer.h"
#include "platform.h"

/*
 * Arm the timer for the given number of platform ticks.
 * obj — Timer object whose start tick, period and expiration budget are initialized.
 * time — Delay in platform ticks. A zero value is treated as one tick.
 */
void TimerStart(struct TimerObj *obj, FSC_U32 time) {
  /* Grab the current time stamp and store the wait period. */
  /* Time must be > 0 */
  obj->starttime_ = platform_get_system_time();
  obj->period_ = time;

  obj->disablecount_ = TIMER_DISABLE_COUNT;

  if (obj->period_ == 0) obj->period_ = 1;
}

/*
 * Restart the current period with a fresh expiration budget.
 * obj — Timer whose timestamp and expiration budget are refreshed. A disabled timer
 *     remains disabled.
 */
void TimerRestart(struct TimerObj *obj) {
  /* Grab the current time stamp for the next period. */
  obj->starttime_ = platform_get_system_time();
  obj->disablecount_ = TIMER_DISABLE_COUNT;
}

/*
 * Disarm the timer by clearing its period.
 * obj — Timer whose period and start tick are cleared.
 */
void TimerDisable(struct TimerObj *obj) {
  /* Zero means disabled */
  obj->starttime_ = obj->period_ = 0;
}

/*
 * Report whether the timer has no active period.
 * obj — Timer whose period is queried.
 * Result — TRUE if no period is armed.
 */
FSC_BOOL TimerDisabled(struct TimerObj *obj) {
  /* Zero means disabled */
  return (obj->period_ == 0) ? TRUE : FALSE;
}

/*
 * Test the elapsed time and consume one expiration check before auto-disable.
 * obj — Timer whose expiration budget may be decremented and period disarmed.
 * Result — TRUE once elapsed ticks reach the period. FALSE if disabled or not yet due.
 */
FSC_BOOL TimerExpired(struct TimerObj *obj)
{
  if (TimerDisabled(obj) ||
      (FSC_U32)(platform_get_system_time() - obj->starttime_) < obj->period_) {
    return FALSE;
  }

  if (obj->disablecount_ == 0) {
    TimerDisable(obj);
  }
  else {
    --obj->disablecount_;
  }
  return TRUE;
}

/*
 * Read ticks to the deadline without consuming an expiration check.
 * obj — Timer to query without changing its expiration budget.
 * Result — Remaining ticks, one if already due, or zero if disabled.
 */
FSC_U32 TimerRemaining(const struct TimerObj *obj)
{
  if (obj->period_ == 0) {
    return 0;
  }

  /* Scheduler queries must leave the expiration budget for the state machine. */
  const FSC_U32 elapsed = platform_get_system_time() - obj->starttime_;
  return elapsed >= obj->period_ ? 1 : obj->period_ - elapsed;
}
