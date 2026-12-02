/*******************************************************************************
 * @file third_party/fusb302/core/core.h
 * @brief Public application-facing API of the portable FUSB302 core.
 *
 * @details After the board can access the controller, call core_initialize() with
 * persistent Port_t storage and its seven-bit address. Install application
 * callbacks and DPM state before enabling PD. Service the port from a caller
 * that can block for I2C. When scheduling a wake-up, core_get_next_timeout()
 * returns platform ticks and core_get_cc_orientation() exposes the active
 * CC contact.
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
#ifndef _FSC_CORE_H
#define _FSC_CORE_H

#include "Port.h"
#include "platform.h"

#ifdef __cplusplus
extern "C"
{
#endif

    /**
     * @brief Initializes the core port structure. Initializes the port structure with default
     * values. Also sets the i2c address of the device and enables the TypeC state machines.
     * @param[in,out] port Storage for one FUSB302 port to initialize and place in the unattached
     *     state.
     * @param i2c_address Seven-bit I2C address of the FUSB302, without the R/W bit.
     * @return True when the register and initial Type-C configuration completed.
     */
    FSC_BOOL core_initialize(Port_t* port, FSC_U8 i2c_address);

    /**
     * @brief Enable the TypeC or PD state machines. Sets whether the state machine functions are
     * executed. Does no initialization or reset of variables.
     * @param[in,out] port Port whose Type-C polling state is gated.
     * @param enable TRUE to run Type-C detection, or FALSE to disable it.
     */
    void core_enable_typec(Port_t* port, FSC_BOOL enable);
    /**
     * @brief Allow or prevent PD activation on the specified port.
     * @param[in,out] port Port whose PD activation flag is updated.
     * @param enable TRUE to permit USB PD on an eligible attachment.
     */
    void core_enable_pd(Port_t* port, FSC_BOOL enable);

    /**
     * @brief Service the Type-C, protocol and PD policy state machines.
     * @note On ESP32-S3 call from task context because Wire may block.
     * @param[in,out] port Initialized port to service after an interrupt or pending timer.
     * @details May run the Type-C, protocol and PD policy state machines and invoke their
     * observers.
     */
    void core_state_machine(Port_t* port);

    /**
     * @brief Query the next deadline for scheduling a port wake-up.
     * @details One tick is 1 / TICK_SCALE_TO_MS milliseconds.
     * @param[in] port Initialized port with its timer pointer list populated.
     * @return Ticks until the first deadline, one if a timer is overdue, or zero if none is armed.
     */
    FSC_U32 core_get_next_timeout(Port_t* port);

    /**
     * @brief Core release version Release version of the firmware in an Upper.Middle.Lower or
     * Major.Minor.Revision format.
     * @return Least significant component of the core firmware version.
     */
    FSC_U8 core_get_rev_lower(void);
    /**
     * @brief Return the middle component of the core firmware version.
     * @return Middle component of the core firmware version.
     */
    FSC_U8 core_get_rev_middle(void);
    /**
     * @brief Return the high component of the core firmware version.
     * @return Most significant component of the core firmware version.
     */
    FSC_U8 core_get_rev_upper(void);

    /**
     * @brief Send a PD Hard Reset Puts the PE state machine into a send hard reset state.
     * @param[in,out] port Initialized FUSB302 port whose Type-C or PD state is affected.
     */
    void core_send_hard_reset(Port_t* port);

    /**
     * @brief Reenter Unattached and restart CC connection detection.
     * @param[in,out] port Initialized FUSB302 port whose Type-C or PD state is affected.
     */
    void core_set_state_unattached(Port_t* port);

    /**
     * @brief Reinitialize PD on the current Type-C attachment.
     * @param[in,out] port Initialized FUSB302 port whose Type-C or PD state is affected.
     */
    void core_reset_pd(Port_t* port);

    /**
     * @brief Read the current available to the Sink in milliamperes.
     * @param[in] port Port whose current contract or debounced Rp is queried.
     * @return Sink current in milliamperes. Uses the fixed-contract operating current when
     *     present, or maps Rp to 500, 1500 or 3000 mA. Returns zero for Source or unknown current.
     */
    FSC_U16 core_get_advertised_current(Port_t* port);

    /**
     * @brief Set advertised source current for this device. If this port is the Source device, set
     * the currently advertised source current.
     * @param[in,out] port Initialized FUSB302 port whose Type-C or PD state is affected.
     * @param value USBTypeCCurrent value to apply to the Source Rp advertisement.
     */
    void core_set_advertised_current(Port_t* port, FSC_U8 value);

    /**
     * @brief Return current CC orientation  0 = No CC pin  1 = CC1 is the CC pin  2 = CC2 is the
     * CC pin
     * @param[in] port Port whose current active CC line is read.
     * @return CC1, CC2 or CCNone encoded as a byte.
     */
    FSC_U8 core_get_cc_orientation(Port_t* port);

    /**
     * @brief High level port configuration DRP is automatically enabled when setting Try.* Try.*
     * is automatically disabled when setting DRP/SRC/SNK
     * @param[in,out] port Initialized FUSB302 port whose Type-C or PD state is affected.
     */
    void core_set_drp(Port_t* port);
    /**
     * @brief Select the Sink preference on a dual-role port.
     * @param[in,out] port Initialized FUSB302 port whose Type-C or PD state is affected.
     */
    void core_set_try_snk(Port_t* port);
    /**
     * @brief Select the Source preference on a dual-role port.
     * @param[in,out] port Initialized FUSB302 port whose Type-C or PD state is affected.
     */
    void core_set_try_src(Port_t* port);
    /**
     * @brief Configure the port for a fixed Type-C Source role.
     * @param[in,out] port Initialized FUSB302 port whose Type-C or PD state is affected.
     */
    void core_set_source(Port_t* port);
    /**
     * @brief Configure the port for a fixed Type-C Sink role.
     * @param[in,out] port Initialized FUSB302 port whose Type-C or PD state is affected.
     */
    void core_set_sink(Port_t* port);

#ifdef __cplusplus
} // extern "C"
#endif

#endif /* _FSC_CORE_H */
