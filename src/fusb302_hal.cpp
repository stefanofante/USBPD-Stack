/**
 * @file fusb302_hal.cpp
 * @brief Translate onsemi platform C hooks to implementation-neutral board C++ callbacks.
 *
 * Enable USBPD_PORTABLE_FUSB_HAL when the application supplies Fusb302Hal. All I2C pointers
 * are one-byte FUSB302 registers. This adapter exposes a fixed 5 V power path.
 */

#if defined(USBPD_ENABLE_FUSB302B)
#ifdef USBPD_PORTABLE_FUSB_HAL
#include "usbpd/fusb302_hal.hpp"
#include "platform.h"

namespace
{
usbpd::Fusb302Hal* board = nullptr; ///< Single active onsemi HAL binding.
}

void usbpd::bindFusb302Hal(Fusb302Hal* hal) { board = hal; }

extern "C"
{
FSC_BOOL platform_i2c_read(FSC_U8 address, FSC_U8 registerLength, FSC_U8 count,
                          FSC_U8, FSC_U8, FSC_U32 reg, FSC_U8* data)
{
    return board && registerLength == 1 && count && reg <= UINT8_MAX && data &&
           board->read(address, uint8_t(reg), data, count);
}

FSC_BOOL platform_i2c_write(FSC_U8 address, FSC_U8 registerLength, FSC_U8 count,
                           FSC_U8, FSC_U8, FSC_U32 reg, FSC_U8* data)
{
    return board && registerLength == 1 && count && reg <= UINT8_MAX && data &&
           board->write(address, uint8_t(reg), data, count);
}

FSC_BOOL platform_get_device_irq_state(FSC_U8) { return board && board->interruptAsserted(); }
void platform_delay_10us(FSC_U32 units) { if (board) board->delayUs(units * 10u); }
void platform_delay(FSC_U32 units) { if (board) board->delayUs(units); }
FSC_U32 platform_get_system_time(void) { return board ? board->milliseconds() : 0; }

FSC_U32 platform_get_log_time(void)
{
    const auto now = platform_get_system_time();
    return ((now / 1000u) << 16) | ((now % 1000u) * 10u);
}

void platform_set_vconn(FSC_U8, FSC_BOOL enable) { if (board) board->vconn(enable); }
void platform_set_vbus_discharge(FSC_U8, FSC_BOOL enable) { if (board) board->discharge(enable); }
void platform_set_vbus_lvl_enable(FSC_U8, VBUS_LVL level, FSC_BOOL enable, FSC_BOOL)
{
    // The core uses ALL when detaching or entering error recovery.
    if (board && (level == VBUS_LVL_5V || (level == VBUS_LVL_ALL && !enable)))
        board->source5v(enable);
}

FSC_BOOL platform_get_vbus_lvl_enable(FSC_U8, VBUS_LVL level)
{
    return board && level == VBUS_LVL_5V && board->source5vEnabled();
}

void platform_set_pps_voltage(FSC_U8, FSC_U32) {}
FSC_U16 platform_get_pps_voltage(FSC_U8) { return 5000; }
void platform_set_pps_current(FSC_U8, FSC_U32) {}
FSC_U16 platform_get_pps_current(FSC_U8) { return 0; }
}
#endif

#endif // USBPD_ENABLE_FUSB302B
