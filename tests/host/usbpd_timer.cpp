/**
 * @file usbpd_timer.cpp
 * @brief Exercise the native NXP timer's expiration and event ordering without an MCU.
 */
extern "C"
{
#include "usb_pd_interface.h"
#include "usb_pd_timer.h"
}

#include <cassert>
#include <cstdio>

namespace
{
unsigned wakeups = 0; ///< Number of timeout events posted to the simulated PD task.
unsigned criticalDepth = 0; ///< Nesting level of the single-threaded test lock.
}

extern "C"
{
void PD_PortArduino_EnterCritical(void) { ++criticalDepth; }
void PD_PortArduino_ExitCritical(void)
{
    assert(criticalDepth != 0);
    --criticalDepth;
}

void PD_StackSetEvent(pd_instance_t* instance, uint32_t event)
{
    assert(criticalDepth == 0 && event == PD_TASK_EVENT_TIME_OUT);
    assert(PD_TimerCheckValidTimeOut(instance, tSenderResponseTimer));
    ++wakeups;
}
}

/** @brief Verify exact tick timing, publication before wakeup and cancellation. */
int main()
{
    pd_instance_t instance{};
    PD_TimerInit(&instance);
    assert(PD_TimerStart(&instance, tSenderResponseTimer, 2) == kStatus_PD_Success);
    PD_TimerIsrFunction(&instance);
    assert(wakeups == 0);
    PD_TimerIsrFunction(&instance);
    assert(wakeups == 1);
    PD_TimerIsrFunction(&instance);
    assert(wakeups == 1);

    assert(PD_TimerStart(&instance, tSenderResponseTimer, 1) == kStatus_PD_Success);
    assert(!PD_TimerCheckValidTimeOut(&instance, tSenderResponseTimer));
    assert(PD_TimerClear(&instance, tSenderResponseTimer) == kStatus_PD_Success);
    PD_TimerIsrFunction(&instance);
    assert(wakeups == 1);
    std::puts("NXP timer host: exact ticks, event ordering and cancellation passed");
}
