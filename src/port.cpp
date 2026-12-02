/**
 * @file port.cpp
 * @brief Read-only I2C controller identification and common port dispatch.
 */

#include "usbpd/port.hpp"

namespace usbpd
{
namespace
{
/**
 * @brief Decode a little-endian 16-bit identification register.
 * @param bytes First byte of a two-byte buffer.
 * @return Register value in CPU byte order.
 */
uint16_t littleWord(const uint8_t* bytes)
{
    return uint16_t(bytes[0]) | (uint16_t(bytes[1]) << 8);
}
}

Port::Port(RegisterReader& reader, Controller* fusb302b, Controller* ptn5110)
    : reader_(reader), fusb_(fusb302b), ptn_(ptn5110)
{
}

StartResult Port::start(Addresses addresses)
{
    if (active_)
        return StartResult::AlreadyStarted;
    if ((addresses.fusb302b && (addresses.fusb302b < 0x22 || addresses.fusb302b > 0x25)) ||
        (addresses.ptn5110 && (addresses.ptn5110 < 0x50 || addresses.ptn5110 > 0x53)))
        return StartResult::InvalidAddress;

    uint8_t onsemiId = 0;
    uint8_t nxpVid[2]{}, nxpPid[2]{}, nxpRev[2]{};
    // FUSB302B encodes the address strap as PRODUCT_ID and family 1001b in DEVICE_ID.
    const bool fusb = addresses.fusb302b && reader_.read(addresses.fusb302b, 0x01, &onsemiId, 1) &&
                      (onsemiId >> 4) == 9 && ((onsemiId >> 2) & 3) == addresses.fusb302b - 0x22;
    // TCPCI identification registers are word reads at separate register offsets.
    const bool ptn = addresses.ptn5110 && reader_.read(addresses.ptn5110, 0x00, nxpVid, sizeof nxpVid) &&
                     littleWord(nxpVid) == 0x1fc9 &&
                     reader_.read(addresses.ptn5110, 0x02, nxpPid, sizeof nxpPid) &&
                     littleWord(nxpPid) == 0x5110 &&
                     reader_.read(addresses.ptn5110, 0x04, nxpRev, sizeof nxpRev);
    if (fusb && ptn)
        return StartResult::Ambiguous;
    if (!fusb && !ptn)
        return StartResult::Missing;

    auto* backend = fusb ? fusb_ : ptn_;
    const Identity detected = fusb ?
        Identity{Chip::Fusb302b, addresses.fusb302b, uint16_t(onsemiId & 3)} :
        Identity{Chip::Ptn5110, addresses.ptn5110, littleWord(nxpRev)};
    if (!backend)
        return StartResult::BackendUnavailable;
    if (!backend->start(detected))
        return StartResult::BackendFailed;

    active_ = backend;
    identity_ = detected;
    return StartResult::Started;
}

void Port::poll()
{
    if (active_)
        active_->poll();
}

uint32_t fixed5vRequest(uint32_t sourcePdo, uint16_t maxMilliamps)
{
    if ((sourcePdo >> 30) != 0 || ((sourcePdo >> 10) & 0x3ffu) != 100u)
        return 0;
    const auto maximum = uint32_t(maxMilliamps / 10u);
    const auto offered = sourcePdo & 0x3ffu;
    const auto operating = offered < maximum ? offered : maximum;
    // Position one, USB suspend disabled, current in units of 10 mA.
    return operating ? (uint32_t{1} << 28) | (uint32_t{1} << 24) | (operating << 10) | operating : 0u;
}
}
