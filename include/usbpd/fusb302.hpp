/**
 * @file usbpd/fusb302.hpp
 * @brief Lifecycle adapter for the onsemi FUSB302B Type-C and PD engine.
 *
 * The board supplies onsemi platform hooks. A policy binding can install application VDM
 * callbacks after C core initialization and before PD is enabled.
 */
#pragma once

#include "usbpd/port.hpp"
#include "usbpd/fusb302_hal.hpp"
#include "usbpd/fusb302_modes.hpp"

extern "C"
{
#include "core.h"
}
#include "dpm.h"

namespace usbpd
{
/** @brief Optional application callbacks run in the native controller's polling task. */
struct Fusb302Binding
{
    /** @brief Bind application callbacks to the initialized controller and return its mode policy. */
    AlternateModePolicy* (*bind)(Port_t&) = nullptr;
    /** @brief Run application processing after one PD core iteration. */
    void (*tick)() = nullptr;
};

/** @brief Boot and drive one onsemi controller through the common C++ port API. */
class Fusb302 final : public Controller
{
  public:
    /**
     * @brief Store the borrowed application entry points.
     * @param binding Alternate Mode binding and optional periodic callback.
     * @param hal Borrowed portable HAL. Required with USBPD_PORTABLE_FUSB_HAL.
     * @param generic Optional standalone mode policy. Use either this or application binding.
     */
    explicit Fusb302(Fusb302Binding binding = {}, Fusb302Hal* hal = nullptr,
                     Fusb302Modes* generic = nullptr)
        : binding_(binding), hal_(hal), generic_(generic) {}

    /** @brief Disable the controller before releasing its HAL binding. */
    ~Fusb302() override;
    Fusb302(const Fusb302&) = delete;
    Fusb302& operator=(const Fusb302&) = delete;

    /** @copydoc Controller::start */
    bool start(Identity identity) override;
    /** @copydoc Controller::poll */
    void poll() override;
    /** @copydoc Controller::state */
    State state() const override;
    /** @copydoc Controller::modes */
    AlternateModePolicy* modes() override { return modes_; }

  private:
    /** @brief Restore idle software and hardware state after start failure or destruction. */
    void stop(bool initialized);

    const Fusb302Binding binding_; ///< Optional mode policy binding for this connector.
    Fusb302Hal* const hal_; ///< Optional board callback binding.
    Fusb302Modes* const generic_; ///< Optional mode policy for firmware without an application SVID.
    Port_t port_{}; ///< Native controller and protocol state.
    DevicePolicyPtr_t dpm_ = nullptr; ///< Native Device Policy Manager references port_.
    AlternateModePolicy* modes_ = nullptr; ///< Lifetime is owned by the application binding.
    bool ready_ = false; ///< Native core was initialized and enabled.
};
}
