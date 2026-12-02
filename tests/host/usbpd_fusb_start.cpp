/**
 * @file usbpd_fusb_start.cpp
 * @brief Verify initialization, failure rollback and lifetime against the bundled FUSB302B core.
 *
 * The register transport emulates successful I2C operations and fails one selected write.
 * No USB PD partner or physical controller is used.
 */
#include "usbpd/fusb302.hpp"

extern "C"
{
#include "platform.h"
#include "PDPolicy.h"
}

#include <cassert>
#include <cstdio>
#include <cstring>

namespace
{
/** @brief Register transport with an optional write failure and observable board power. */
class TestHal final : public usbpd::Fusb302Hal
{
  public:
    bool read(uint8_t, uint8_t, uint8_t* data, size_t count) override
    {
        std::memset(data, 0, count);
        return true;
    }

    bool write(uint8_t, uint8_t, const uint8_t*, size_t) override
    {
        return ++writes != failWrite;
    }

    bool interruptAsserted() const override { return false; }
    uint32_t milliseconds() const override { return now; }
    void delayUs(uint32_t) override {}
    void source5v(bool enable) override { power = enable; }
    bool source5vEnabled() const override { return power; }

    unsigned writes = 0; ///< Number of times the register transport was asked to write.
    unsigned failWrite = 0; ///< One-based write to fail, or zero for no failure.
    uint32_t now = 0; ///< Simulated monotonic clock in milliseconds.
    bool power = false; ///< Output voltage status observable by the test.
};
/** @brief Check that an expired supply transition cannot enter the PS_RDY state. */
void testSourceTimeout()
{
    TestHal hal;
    usbpd::bindFusb302Hal(&hal);
    Port_t native{};
    assert(core_initialize(&native, 0x22));
    native.USBPDContract.FVRDO.ObjectPosition = 1;
    native.PolicyState = peSourceTransitionSupply;
    native.PolicySubIndex = 4;
    TimerStart(&native.PolicyStateTimer, 2);
    hal.now = 2;

    // The emulated comparator stays low because VBUS did not reach the 5 V window.
    PolicySourceTransitionSupply(&native);
    assert(native.PolicyState == peSourceSendHardReset);
    assert(!native.PolicyHasContract);
    usbpd::bindFusb302Hal(nullptr);
}

}

/** @brief Test that partial initialization fails and that shutdown releases the shared backend. */
int main()
{
    const usbpd::Identity identity{usbpd::Chip::Fusb302b, 0x22, 0};
    TestHal first;
    TestHal second;
    unsigned successfulWrites = 0;
    {
        usbpd::Fusb302 owner{{}, &first};
        assert(owner.start(identity));
        successfulWrites = first.writes;
        assert(successfulWrites > 1);

        platform_set_vbus_lvl_enable(0, VBUS_LVL_5V, TRUE, FALSE);
        assert(first.power);
        platform_set_vbus_lvl_enable(0, VBUS_LVL_ALL, FALSE, FALSE);
        assert(!first.power);

        usbpd::Fusb302 other{{}, &second};
        assert(!other.start(identity));
        assert(second.writes == 0);
    }

    const unsigned failedWrites[] = {1U, successfulWrites};
    for (unsigned write : failedWrites)
    {
        second.failWrite = write;
        second.writes = 0;
        second.power = true;
        usbpd::Fusb302 owner{{}, &second};
        assert(!owner.start(identity));
        assert(!second.power);
        second.failWrite = 0;
        assert(owner.start(identity));
    }
    testSourceTimeout();
    std::puts("FUSB302B host: startup rollback, exclusive lifetime and VBUS timeout passed");
}
