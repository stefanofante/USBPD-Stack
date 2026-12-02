/**
 * @file usbpd_port.cpp
 * @brief Verify controller detection, exclusive startup and fixed 5 V request generation.
 *
 * The simulated bus serves only the exact-width identification registers of each chip.
 */
#include "usbpd/port.hpp"

#include <cassert>
#include <cstdio>

namespace
{
/** @brief Simulate independent controller strap and identity register responses. */
class Bus final : public usbpd::RegisterReader
{
  public:
    /** @copydoc usbpd::RegisterReader::read */
    bool read(uint8_t address, uint8_t reg, uint8_t* data, size_t count) override
    {
        ++reads;
        if (address == 0x24 && reg == 1 && count == 1 && fusbId)
        {
            data[0] = fusbId;
            return true;
        }
        if (address == 0x51 && count == 2 && nxp && (reg == 0 || reg == 2 || reg == 4))
        {
            if (reg == 4 && !revisionReadable)
                return false;
            const auto word = reg == 0 ? 0x1fc9 : reg == 2 ? product : 4;
            data[0] = word & 255;
            data[1] = word >> 8;
            return true;
        }
        return false;
    }

    unsigned reads = 0; ///< Number of bus transactions attempted.
    uint8_t fusbId = 0; ///< DEVICE_ID response, zero when the address does not respond.
    uint16_t product = 0x5110; ///< TCPCI PRODUCT_ID returned by the NXP candidate.
    bool nxp = false; ///< Indicates a responding TCPCI device.
    bool revisionReadable = true; ///< Controls failed DEVICE_ID reads for the NXP candidate.
};

/** @brief Observe exclusive startup and polling from the application API. */
class Driver final : public usbpd::Controller
{
  public:
    /** @copydoc usbpd::Controller::start */
    bool start(usbpd::Identity id) override
    {
        ++starts;
        identity = id;
        return canStart;
    }

    /** @copydoc usbpd::Controller::poll */
    void poll() override { ++polls; }
    /** @copydoc usbpd::Controller::state */
    usbpd::State state() const override { return {true, true, false, false, true}; }
    /** @copydoc usbpd::Controller::modes */
    AlternateModePolicy* modes() override { return nullptr; }

    bool canStart = true; ///< Test-controlled initialization result.
    unsigned starts = 0; ///< Calls to the concrete startup method.
    unsigned polls = 0; ///< Calls to the selected backend's poll method.
    usbpd::Identity identity{}; ///< Last verified identity passed to the backend.
};
}

/** @return Zero when all discovery and request assertions pass. */
int main()
{
    using namespace usbpd;
    Bus bus;
    Driver fusb, ptn;
    Port port{bus, &fusb, &ptn};
    const Addresses straps{0x24, 0x51};

    assert(port.start({0x21, 0x51}) == StartResult::InvalidAddress && !bus.reads);
    assert(port.start(straps) == StartResult::Missing && !fusb.starts && !ptn.starts);
    bus.fusbId = 0x91; // Correct family, address field for a different product option.
    assert(port.start(straps) == StartResult::Missing);
    bus.nxp = true;
    bus.product = 0x5100;
    assert(port.start(straps) == StartResult::Missing);
    bus.product = 0x5110;
    bus.revisionReadable = false;
    assert(port.start(straps) == StartResult::Missing);
    bus.revisionReadable = true;
    bus.fusbId = 0x99;
    assert(port.start(straps) == StartResult::Ambiguous && !fusb.starts && !ptn.starts);
    assert(port.identity().chip == Chip::None);
    fusb.canStart = false;
    assert(port.start({0x24, 0}) == StartResult::BackendFailed);
    assert(fusb.starts == 1 && ptn.starts == 0);
    assert(port.start({0, 0x51}) == StartResult::Started);
    assert(port.identity().chip == Chip::Ptn5110 && port.identity().revision == 4);
    assert(port.state().contracted && port.state().reversed);
    port.poll();
    assert(ptn.polls == 1 && fusb.polls == 0 && ptn.identity.address == 0x51);
    assert(port.start(straps) == StartResult::AlreadyStarted);
    fusb.canStart = true;
    Port onsemi{bus, &fusb, nullptr};
    assert(onsemi.start({0x24, 0}) == StartResult::Started);
    assert(onsemi.identity().chip == Chip::Fusb302b && onsemi.identity().revision == 1);
    Port noBackend{bus, nullptr, nullptr};
    assert(noBackend.start({0, 0x51}) == StartResult::BackendUnavailable);
    constexpr uint32_t pdo = (100u << 10) | 150u;
    assert(fixed5vRequest(pdo, 500) == ((1u << 28) | (1u << 24) | (50u << 10) | 50u));
    assert(fixed5vRequest(pdo, 5) == 0);
    assert(fixed5vRequest((180u << 10) | 100u, 500) == 0);
    std::puts("USB PD host: verified IDs, ambiguous probe, exclusive dispatch and fixed PDO policy passed");
}
