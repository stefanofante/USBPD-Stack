/**
 * @file fusb302.cpp
 * @brief C++ controller wrapper for the FUSB302B reference code.
 */

#if defined(USBPD_ENABLE_FUSB302B)
#include "usbpd/fusb302.hpp"

extern "C"
{
#include "TypeC.h"
}

#include <atomic>
#include <cstring>
#include <type_traits>

namespace usbpd
{
namespace
{
std::atomic<Fusb302*> active{nullptr}; ///< Owns the singleton DPM and C platform hooks.
}

Fusb302::~Fusb302()
{
    if (active.load() == this)
        stop(ready_);
}

void Fusb302::stop(bool initialized)
{
    if (modes_)
    {
        if (generic_ && !binding_.bind)
            generic_->unbind();
        else
            modes_->resetModes();
    }
    modes_ = nullptr;
    if (initialized)
    {
        core_enable_pd(&port_, FALSE);
        core_enable_typec(&port_, FALSE);
        SetStateDisabled(&port_);
    }
#ifdef USBPD_PORTABLE_FUSB_HAL
    hal_->source5v(false);
    hal_->vconn(false);
    bindFusb302Hal(nullptr);
#endif
    if (dpm_)
        DPM_Init(&dpm_);
    dpm_ = nullptr;
    ready_ = false;
    active.store(nullptr);
}

bool Fusb302::start(Identity identity)
{
    if (ready_ || identity.chip != Chip::Fusb302b || (binding_.bind && generic_))
        return false;
#ifdef USBPD_PORTABLE_FUSB_HAL
    if (!hal_)
        return false;
#endif

    Fusb302* idle = nullptr;
    if (!active.compare_exchange_strong(idle, this))
        return false;

#ifdef USBPD_PORTABLE_FUSB_HAL
    bindFusb302Hal(hal_);
#endif
    static_assert(std::is_trivially_copyable_v<Port_t>);
    std::memset(&port_, 0, sizeof(port_));
    if (!core_initialize(&port_, identity.address))
    {
        stop(false);
        return false;
    }

    DPM_Init(&dpm_);
    if (!DPM_AddPort(dpm_, &port_))
    {
        stop(true);
        return false;
    }
    port_.dpm = dpm_;
    if (binding_.bind)
        modes_ = binding_.bind(port_);
    else if (generic_ && generic_->bind(port_))
        modes_ = generic_;

    if ((binding_.bind || generic_) && !modes_)
    {
        stop(true);
        return false;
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
