/*******************************************************************************
 * @file third_party/fusb302/core/platform.h
 * @brief Board services consumed by the portable FUSB302 core.
 *
 * @details Supply I2C transfers, interrupt sampling, delay and wrapping ticks, and
 * the power controls required by the product. Use seven-bit controller
 * addresses at the I2C boundary and use the same TICK_SCALE_TO_MS for the
 * clock and protocol intervals. Optional DisplayPort support also calls
 * the platform pin configuration and partner status hooks.
 *
 * The ESP32-S3 implementation is in src/platform_esp32s3.cpp. Host tests
 * replace the board hooks with fixtures.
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
#ifndef _FSC_PLATFORM_H_
#define _FSC_PLATFORM_H_

#ifdef __cplusplus
extern "C"
{
#endif

/*
 * PLATFORM_NONE
 *
 * This is a set of stubs for no platform in particular, or a starting point
 * for a new platform.
 */
#ifdef PLATFORM_NONE
#include "FSCTypes.h"
#endif /* PLATFORM_NONE */

/*
 * PLATFORM_PIC32
 *
 * This platform is for the Microchip PIC32 microcontroller.
 */
#ifdef PLATFORM_PIC32
#include "../Platform_PIC32/GenericTypeDefs.h"
#include "../Platform_PIC32/Timing.h"
#endif /* PLATFORM_PIC32 */

/* PLATFORM_ARM
 *
 * This platform is for the ARM M0.
 */
#ifdef PLATFORM_ARM
#include "../Platform_ARM/src/FSCTypes.h"

#define TICK_SCALE_TO_MS 1000
#endif /* PLATFORM_ARM */

/* PLATFORM_ARM_M7
 *
 * This platform is for the ARM M7.
 */
#ifdef PLATFORM_ARM_M7
#include "../Platform_ARM_M7/app/FSCTypes.h"
#endif /* PLATFORM_ARM_M7 */

/* FSC_PLATFORM_LINUX
 *
 * This platform is for the Linux kernel driver.
 */
#ifdef FSC_PLATFORM_LINUX
#include "../Platform_Linux/FSCTypes.h"

#define TICK_SCALE_TO_MS 1000
#endif /* FSC_PLATFORM_LINUX */

#ifndef TICK_SCALE_TO_MS
#define TICK_SCALE_TO_MS 1 /* Fallback for time multiplier */
#endif                     /* TICK_SCALE_TO_MS */

#ifndef NUM_PORTS
#define NUM_PORTS 1 /* Number of ports in this system */
#endif              /* NUM_PORTS */

    /**
     * VBus switch levels
     */
    typedef enum
    {
        VBUS_LVL_5V,
        VBUS_LVL_HV,
        VBUS_LVL_ALL
    } VBUS_LVL;

    /**
     * Current port connection state
     */
    typedef enum
    {
        SINK = 0,
        SOURCE
    } SourceOrSink;

    /**
     * Events that platform uses to notify modules listening to the events.
     * The subscriber to event signal can subscribe to individual events or
     * a event in group.
     */
    typedef enum
    {
        CC1_ORIENT       = 0x00000001,
        CC2_ORIENT       = 0x00000002,
        CC_NO_ORIENT     = 0x00000004,
        CC_ORIENT_ALL    = CC1_ORIENT | CC2_ORIENT | CC_NO_ORIENT,
        PD_NEW_CONTRACT  = 0x00000008,
        PD_NO_CONTRACT   = 0x00000010,
        PD_CONTRACT_ALL  = PD_NEW_CONTRACT | PD_NO_CONTRACT,
        PD_STATE_CHANGED = 0x00000020,
        ACC_UNSUPPORTED  = 0x00000040,
        DATA_ROLE        = 0x00000080,
        BIST_DISABLED    = 0x00000100,
        BIST_ENABLED     = 0x00000200,
        BIST_ALL         = BIST_ENABLED | BIST_DISABLED,
        ALERT_EVENT      = 0x00000400,
        EVENT_ALL        = 0xFFFFFFFF,
    } Events_t;

    /**
     * @brief Set or return the current vbus voltage level as implemented by        the platform
     * (i.e. supply control, gpio switches, etc.)
     * @param port Logical platform port identifier used to select its interrupt or power controls.
     * @param level Board supply path requested through VBUS_LVL.
     * @param enable TRUE to enable the requested path. FALSE to turn it off.
     * @param disableOthers TRUE to turn off other supply paths when switching to this one.
     */
    void platform_set_vbus_lvl_enable(FSC_U8   port,
                                      VBUS_LVL level,
                                      FSC_BOOL enable,
                                      FSC_BOOL disableOthers);

    /**
     * @brief Check if the VBUS voltage is enabled
     * @param port Logical platform port identifier used to select its interrupt or power controls.
     * @param level Board supply path requested through VBUS_LVL.
     * @return TRUE when the queried VBUS supply path is asserted or FALSE when off or unavailable.
     */
    FSC_BOOL platform_get_vbus_lvl_enable(FSC_U8 port, VBUS_LVL level);

    /**
     * @brief Set or return programmable supply (PPS) voltage and current limit.
     * @param port Logical platform port identifier used to select its interrupt or power controls.
     * @param mv Requested PPS voltage. The portable hook declares millivolts, while
     *     DPM_TransitionSource currently supplies 20 mV units.
     */
    void platform_set_pps_voltage(FSC_U8 port, FSC_U32 mv);

    /**
     * @brief The function gets the current VBUS level supplied by PPS supply If VBUS is not
     * enabled by the PPS supply the return type is undefined.
     * @param port Logical platform port identifier used to select its interrupt or power controls.
     * @return Configured VBUS output voltage in millivolts.
     */
    FSC_U16 platform_get_pps_voltage(FSC_U8 port);

    /**
     * @brief Set the maximum current that can be supplied by PPS source
     * @param port Logical platform port identifier used to select its interrupt or power controls.
     * @param ma Configured current limit in milliamperes.
     */
    void platform_set_pps_current(FSC_U8 port, FSC_U32 ma);

    /**
     * @brief Get the maximum current that the PPS supply is configured to provide If the PPS
     * supply is not currently supplying current the return value is undefined.
     * @param port Logical platform port identifier used to select its interrupt or power controls.
     * @return Configured output current limit in milliamperes.
     */
    FSC_U16 platform_get_pps_current(FSC_U8 port);

    /**
     * @brief Enable/Disable VBus discharge path
     * @param port Logical platform port identifier used to select its interrupt or power controls.
     * @param enable TRUE to enable the requested path. FALSE to turn it off.
     */
    void platform_set_vbus_discharge(FSC_U8 port, FSC_BOOL enable);

    /**
     * @brief Enable/Disable VConn path Optional for platforms with separate VConn switch
     * @param port Logical platform port identifier used to select its interrupt or power controls.
     * @param enable TRUE to enable the requested path. FALSE to turn it off.
     */
    void platform_set_vconn(FSC_U8 port, FSC_BOOL enable);

    /**
     * @brief The current state of the device interrupt pin
     * @param port Logical platform port identifier used to select its interrupt or power controls.
     * @return TRUE when INT_N is asserted, FALSE otherwise.
     */
    FSC_BOOL platform_get_device_irq_state(FSC_U8 port);

    /**
     * @brief Write a char buffer to the I2C peripheral. Assumes a single I2C bus.  If multiple
     * buses are used, map based on I2C address in the platform code.
     * @param SlaveAddress Seven-bit I2C device address, without the read/write bit.
     * @param RegAddrLength Number of register-pointer bytes transmitted before the payload.
     * @param DataLength Payload byte count, excluding the register pointer.
     * @param PacketSize Maximum payload bytes per packet for a platform that splits transfers.
     * @param IncSize Register-address increment between split packets.
     * @param RegisterAddress Starting register pointer within the controller.
     * @param[in] Data Buffer containing DataLength consecutive bytes to send.
     * @return TRUE when the complete transaction succeeds. FALSE on invalid arguments, bus failure
     *     or an incomplete transfer.
     */
    FSC_BOOL platform_i2c_write(FSC_U8  SlaveAddress,
                                FSC_U8  RegAddrLength,
                                FSC_U8  DataLength,
                                FSC_U8  PacketSize,
                                FSC_U8  IncSize,
                                FSC_U32 RegisterAddress,
                                FSC_U8* Data);

    /**
     * @brief Read char data from the I2C peripheral. Assumes a single I2C bus.  If multiple buses
     * are used, map based on I2C address in the platform code.
     * @param SlaveAddress Seven-bit I2C device address, without the read/write bit.
     * @param RegAddrLength Number of register-pointer bytes transmitted before the payload.
     * @param DataLength Payload byte count, excluding the register pointer.
     * @param PacketSize Maximum payload bytes per packet for a platform that splits transfers.
     * @param IncSize Register-address increment between split packets.
     * @param RegisterAddress Starting register pointer within the controller.
     * @param[out] Data Destination for DataLength bytes. Use the buffer only after a successful
     *     read.
     * @return TRUE when exactly the requested number of bytes were read. FALSE on invalid
     *     arguments or an incomplete or failed transaction.
     */
    FSC_BOOL platform_i2c_read(FSC_U8  SlaveAddress,
                               FSC_U8  RegAddrLength,
                               FSC_U8  DataLength,
                               FSC_U8  PacketSize,
                               FSC_U8  IncSize,
                               FSC_U32 RegisterAddress,
                               FSC_U8* Data);

    /**
     * @brief Perform a blocking delay.
     * @param delayCount Delay in units of 10 microseconds.
     */
    void platform_delay_10us(FSC_U32 delayCount);

    /**
     * @brief Perform a blocking delay.
     * @param uSec Blocking delay in microseconds.
     */
    void platform_delay(FSC_U32 uSec);
    /**
     * @brief Return a system timestamp for use with core timers.
     * @return Current wrapping tick. A tick lasts 1 / TICK_SCALE_TO_MS milliseconds.
     */
    FSC_U32 platform_get_system_time(void);

    /**
     * @brief Return a system timestamp for use with logging functions
     * @return Packed timestamp with seconds in bits 31 to 16 and tenths of a millisecond within
     *     the second in bits 15 to 0.
     */
    FSC_U32 platform_get_log_time(void);

#ifdef FSC_HAVE_DP
    /**
     * @brief Function:        platform_dp_enable_pins
     * @param enable TRUE to enable the requested path. FALSE to turn it off.
     * @param config Raw DisplayPort Configure VDO. Ignored when releasing the pin assignment.
     * @return TRUE if the platform accepted the requested DisplayPort pin configuration.
     */
    FSC_BOOL platform_dp_enable_pins(FSC_BOOL enable, FSC_U32 config);

    /**
     * @brief Function:        platform_dp_status_update
     * @param status Raw DisplayPort Status VDO received from the partner.
     */
    void platform_dp_status_update(FSC_U32 status);
#endif

#ifdef __cplusplus
} // extern "C"
#endif

#endif /* _FSC_PLATFORM_H_ */
