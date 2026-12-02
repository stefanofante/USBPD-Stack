/**
 * @file fusb302.cpp
 * @brief C++ controller wrapper for the FUSB302B reference code.
 */

#if defined(USBPD_ENABLE_FUSB302B)
#include "usbpd/fusb302.hpp"

namespace usbpd
{
bool Fusb302::start(Identity identity)
{
    if (ready_ || identity.chip != Chip::Fusb302b)
        return false;

#ifdef USBPD_PORTABLE_FUSB_HAL
    if (!hal_)
        return false;
    bindFusb302Hal(hal_);
#endif
    core_initialize(&port_, identity.address);
    DPM_Init(&dpm_);
    DPM_AddPort(dpm_, &port_);
    port_.dpm = dpm_;
    if (binding_.bind)
    {
        modes_ = binding_.bind(port_);
        if (!modes_)
            return false;
    }
    else if (generic_)
    {
        if (!generic_->bind(port_))
            return false;
        modes_ = generic_;
    }
    core_enable_pd(&port_, TRUE);
    ready_ = true;
    return true;
}

void Fusb302::poll()
{
    if (!ready_)
        return;
    core_state_machine(&port_);
    if (binding_.tick)
        binding_.tick();
    else if (!binding_.bind && generic_)
        generic_->poll();
}

State Fusb302::state() const
{
    if (!ready_)
        return {};
    return {port_.CCPin != CCNone, bool(port_.PolicyHasContract),
            bool(port_.PolicyIsSource), bool(port_.PolicyIsDFP), port_.CCPin == CC2};
}
}

#endif // USBPD_ENABLE_FUSB302B
