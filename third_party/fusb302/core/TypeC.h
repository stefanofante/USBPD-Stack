/*******************************************************************************
 * @file third_party/fusb302/core/TypeC.h
 * @brief Type-C state handlers and FUSB302 connection-management helpers.
 *
 * @details The core services StateMachineTypeC() with fresh controller access and an
 * initialized Port_t. Policy uses the role-swap and transition helpers to
 * change CC termination and power state. The remaining helpers qualify
 * CC/VBUS or expose cached registers for debugging. Use the same feature
 * flags as TypeC.c and let the polling context serialize hardware access.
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
#ifndef _FSC_TYPEC_H_
#define _FSC_TYPEC_H_

#include "Port.h"
#include "platform.h"

#ifdef __cplusplus
extern "C"
{
#endif

/* Type C Timing Parameters */
#define tAMETimeout 900 * TICK_SCALE_TO_MS /* Alternate Mode Entry Time */
#define tCCDebounce 120 * TICK_SCALE_TO_MS
#define tPDDebounce 15 * TICK_SCALE_TO_MS
#define tDRPTry 90 * TICK_SCALE_TO_MS
#define tDRPTryWait 600 * TICK_SCALE_TO_MS
#define tTryTimeout 825 * TICK_SCALE_TO_MS
#define tErrorRecovery 30 * TICK_SCALE_TO_MS /* Delay in Error Recov State */

#define tDeviceToggle 3 * TICK_SCALE_TO_MS    /* CC pin measure toggle */
#define tTOG2 30 * TICK_SCALE_TO_MS           /* DRP Toggle timing */
#define tIllegalCable 500 * TICK_SCALE_TO_MS  /* Reconnect loop reset time */
#define tOrientedDebug 100 * TICK_SCALE_TO_MS /* DebugAcc Orient Delay */
#define tLoopReset 100 * TICK_SCALE_TO_MS
#define tAttachWaitPoll 20 * TICK_SCALE_TO_MS /* Periodic poll in AW.Src */
#define tAttachWaitAdv                                                                             \
    20 * TICK_SCALE_TO_MS /* Switch from Default to correct                                        \
                             advertisement in AW.Src */

/* Attach-Detach loop count - Halt after N loops */
#define MAX_CABLE_LOOP 20

    /**
     * @brief Read pending FUSB302 interrupts and dispatch the Type-C and PD state handlers.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void StateMachineTypeC(Port_t* port);
    /**
     * @brief Keep the Type-C state machines idle while the port is disabled.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void StateMachineDisabled(Port_t* port);
    /**
     * @brief Wait for the error recovery interval before reentering Unattached.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void StateMachineErrorRecovery(Port_t* port);
    /**
     * @brief Interpret the hardware CC toggle result and start attach debounce.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void StateMachineUnattached(Port_t* port);

#ifdef FSC_HAVE_SNK
    /**
     * @brief Debounce Rp and wait for valid VBUS before attaching as Sink.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void StateMachineAttachWaitSink(Port_t* port);
    /**
     * @brief Track CC and VBUS changes and handle Sink detachment or current updates.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void StateMachineAttachedSink(Port_t* port);
    /**
     * @brief Use the fallback Sink interval to look for an Rp and VBUS attachment.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void StateMachineTryWaitSink(Port_t* port);
    /**
     * @brief Monitor the two Rp terminations and VBUS for a debug accessory Sink attachment.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void StateMachineDebugAccessorySink(Port_t* port);
#endif /* FSC_HAVE_SNK */

#if (defined(FSC_HAVE_DRP) || (defined(FSC_HAVE_SNK) && defined(FSC_HAVE_ACCMODE)))
    /**
     * @brief Prefer Sink attachment until the try interval expires or a Source is detected.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void StateMachineTrySink(Port_t* port);
#endif /* FSC_HAVE_DRP || (FSC_HAVE_SNK && FSC_HAVE_ACCMODE) */

#ifdef FSC_HAVE_SRC
    /**
     * @brief Poll for Rd on a fixed Source port and begin debouncing a candidate attachment.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void StateMachineUnattachedSourceOnly(Port_t* port);
    /**
     * @brief Debounce Rd or accessory terminations and qualify VBUS before driving it.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void StateMachineAttachWaitSource(Port_t* port);
    /**
     * @brief Use the fallback Source interval to look for an Rd attachment.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void StateMachineTryWaitSource(Port_t* port);
#ifdef FSC_HAVE_DRP
    /**
     * @brief Advertise Rp and look for a sink during the Source interval.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void StateMachineUnattachedSource(Port_t* port); /* AW.Snk -> Unattached */
#endif                                               /* FSC_HAVE_DRP */
    /**
     * @brief Detect Sink detachment and service the attached Source power state.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void StateMachineAttachedSource(Port_t* port);
    /**
     * @brief Prefer Source attachment until tDRPTry expires or an attached Sink is detected.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void StateMachineTrySource(Port_t* port);
    /**
     * @brief Monitor the two Rd terminations for a debug accessory Source attachment.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void StateMachineDebugAccessorySource(Port_t* port);
#endif /* FSC_HAVE_SRC */

#ifdef FSC_HAVE_ACCMODE
    /**
     * @brief Debounce the accessory terminations and choose the matching accessory state.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void StateMachineAttachWaitAccessory(Port_t* port);
    /**
     * @brief Check whether the audio adapter's Ra terminations remain present.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void StateMachineAudioAccessory(Port_t* port);
    /**
     * @brief Check whether the accessory enters a mode before its timeout or detaches.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void StateMachinePoweredAccessory(Port_t* port);
    /**
     * @brief Monitor CC for removal of an unsupported accessory.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void StateMachineUnsupportedAccessory(Port_t* port);
    /**
     * @brief Configure the port and timers for audio accessory detection.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void SetStateAudioAccessory(Port_t* port);
#endif /* FSC_HAVE_ACCMODE */

    /**
     * @brief Configure the port and timers for error recovery with CC terms disconnected.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void SetStateErrorRecovery(Port_t* port);
    /**
     * @brief Configure the port and timers for hardware toggle and fresh attachment detection.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void SetStateUnattached(Port_t* port);

#ifdef FSC_HAVE_SNK
    /**
     * @brief Configure the port and timers for Sink CC debounce and VBUS detection.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void SetStateAttachWaitSink(Port_t* port);
    /**
     * @brief Configure the port and timers for attached Sink operation.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void SetStateAttachedSink(Port_t* port);
    /**
     * @brief Configure the port and timers for debug accessory operation as Sink.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void SetStateDebugAccessorySink(Port_t* port);
#ifdef FSC_HAVE_DRP
    /**
     * @brief Reconfigure the attached port for the new Sink role after a power swap.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void RoleSwapToAttachedSink(Port_t* port);
#endif /* FSC_HAVE_DRP */
    /**
     * @brief Configure the port and timers for the fallback Sink interval.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void SetStateTryWaitSink(Port_t* port);
#endif /* FSC_HAVE_SNK */

#if (defined(FSC_HAVE_DRP) || (defined(FSC_HAVE_SNK) && defined(FSC_HAVE_ACCMODE)))
    /**
     * @brief Configure the port and timers for the preferred Sink interval.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void SetStateTrySink(Port_t* port);
#endif /* FSC_HAVE_DRP || (FSC_HAVE_SNK && FSC_HAVE_ACCMODE) */

#ifdef FSC_HAVE_SRC
    /**
     * @brief Configure the port and timers for unattached operation on a fixed Source port.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void SetStateUnattachedSourceOnly(Port_t* port);
    /**
     * @brief Configure the port and timers for Source CC debounce.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void SetStateAttachWaitSource(Port_t* port);
    /**
     * @brief Configure the port and timers for attached Source operation.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void SetStateAttachedSource(Port_t* port);
    /**
     * @brief Configure the port and timers for debug accessory operation as Source.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void SetStateDebugAccessorySource(Port_t* port);
#ifdef FSC_HAVE_DRP
    /**
     * @brief Reconfigure the attached port for the new Source role after a power swap.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void RoleSwapToAttachedSource(Port_t* port);
#endif /* FSC_HAVE_DRP */
    /**
     * @brief Configure the port and timers for the preferred Source interval.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void SetStateTrySource(Port_t* port);
    /**
     * @brief Configure the port and timers for the fallback Source interval.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void SetStateTryWaitSource(Port_t* port);
#ifdef FSC_HAVE_DRP
    /**
     * @brief Configure the port and timers for unattached Source operation.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void SetStateUnattachedSource(Port_t* port);
#endif /* FSC_HAVE_DRP */
#endif /* FSC_HAVE_SRC */

#if (defined(FSC_HAVE_SNK) && defined(FSC_HAVE_ACCMODE))
    /**
     * @brief Configure the port and timers for accessory CC debounce.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void SetStateAttachWaitAccessory(Port_t* port);
    /**
     * @brief Configure the port and timers for monitoring removal of the unsupported accessory.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void SetStateUnsupportedAccessory(Port_t* port);
    /**
     * @brief Configure the port and timers for powered accessory operation.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void SetStatePoweredAccessory(Port_t* port);
#endif /* (defined(FSC_HAVE_SNK) && defined(FSC_HAVE_ACCMODE)) */

    /**
     * @brief Configure the port and timers for illegal cable recovery timing.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void SetStateIllegalCable(Port_t* port);
    /**
     * @brief Monitor temporary termination conditions before restarting cable detection.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void StateMachineIllegalCable(Port_t* port);

    /**
     * @brief Program the FUSB302 host current advertisement on CC.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void updateSourceCurrent(Port_t* port);
    /**
     * @brief Program the comparator threshold used to detect open CC while sourcing.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void updateSourceMDACHigh(Port_t* port);
    /**
     * @brief Program the comparator threshold used to distinguish Ra from Rd while sourcing.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void updateSourceMDACLow(Port_t* port);

    /**
     * @brief Select the other CC pin for comparator measurements.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void ToggleMeasure(Port_t* port);

    /**
     * @brief Interpret the active CC measurement according to the current power role.
     * @param[in,out] port Port and active CC measurement, dispatched according to sourceOrSink.
     * @return Decoded CC termination or CCTypeUndefined if the role has no compiled decoder.
     */
    CCTermType DecodeCCTermination(Port_t* port);
#if defined(FSC_HAVE_SRC) || (defined(FSC_HAVE_SNK) && defined(FSC_HAVE_ACCMODE))
    /**
     * @brief Use the FUSB302 comparator thresholds to classify the CC load as Source.
     * @param[in,out] port Source port whose CC comparator is sampled and temporarily reconfigured.
     * @return Ra, Rd classified by local Rp, open or undefined.
     */
    CCTermType DecodeCCTerminationSource(Port_t* port);
    /**
     * @brief Measure the selected CC pin against the Ra threshold.
     * @param[in,out] port Port with the CC measurement mux on the candidate pin.
     * @return TRUE if the sampled voltage is below the Ra threshold. Restores the prior
     *     measurement register.
     */
    FSC_BOOL   IsCCPinRa(Port_t* port);
#endif /* FSC_HAVE_SRC || (FSC_HAVE_SNK && FSC_HAVE_ACCMODE) */
#ifdef FSC_HAVE_SNK
    /**
     * @brief Decode the FUSB302 BC_LVL field as the Source's Rp current advertisement.
     * @param[in,out] port Sink port whose FUSB302 BC_LVL field is sampled on the current CC line.
     * @return CC termination code reflecting the detected Rp advertisement, or open.
     */
    CCTermType DecodeCCTerminationSink(Port_t* port);
#endif /* FSC_HAVE_SNK */

    /**
     * @brief Update available Sink current from the debounced CC termination.
     * @param[in,out] port Sink port whose cached available current is updated.
     * @param term Debounced CC termination representing the partner's advertised Rp current.
     */
    void     UpdateSinkCurrent(Port_t* port, CCTermType term);
    /**
     * @brief Test whether VBUS is below the vSafe0V threshold.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     * @return TRUE if the VBUS measurement is below the configured vSafe0V comparator threshold.
     */
    FSC_BOOL VbusVSafe0V(Port_t* port);

#ifdef FSC_HAVE_SNK
    /**
     * @brief Test whether VBUS is below the 5 V threshold.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     * @return TRUE when VBUS is below the low threshold used for 5 V operation.
     */
    FSC_BOOL VbusUnder5V(Port_t* port);
#endif /* FSC_HAVE_SNK */

    /**
     * @brief Test whether VBUS has reached the vSafe5V threshold.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     * @return TRUE when VBUS is above the lower vSafe5V threshold.
     */
    FSC_BOOL isVSafe5V(Port_t* port);
    /**
     * @brief Sample VBUS with the FUSB302 comparator at the supplied threshold.
     * @param[in,out] port Port whose VBUS comparator is temporarily configured and sampled.
     * @param vbus_mv Comparison threshold in millivolts, quantized to the FUSB302 MDAC resolution
     *     when no ADC is used.
     * @return TRUE when VBUS meets the programmed overvoltage threshold.
     */
    FSC_BOOL isVBUSOverVoltage(Port_t* port, FSC_U16 vbus_mv);

    /**
     * @brief Reset instantaneous and debounced CC terminations.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void resetDebounceVariables(Port_t* port);
    /**
     * @brief Set the stored CC termination used by the debounce state.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     * @param term CC termination to store in the legacy debounce API.
     * @details This core contains no definition for this declaration.
     */
    void setDebounceVariables(Port_t* port, CCTermType term);
    /**
     * @brief Set the stored CC termination used by the debounce state.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     * @param term CC termination to store in the legacy debounce API.
     * @details This core contains no definition for this declaration.
     */
    void setDebounceVariables(Port_t* port, CCTermType term);
    /**
     * @brief Update CC samples and promote stable values after the debounce timers expire.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void debounceCC(Port_t* port);

#if defined(FSC_HAVE_SRC) || (defined(FSC_HAVE_SNK) && defined(FSC_HAVE_ACCMODE))
    /**
     * @brief Configure CC measurement, Rp and source-facing controls for an attachment.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     * @param vconn TRUE to drive VCONN on the unused CC line when the connection permits it.
     */
    void setStateSource(Port_t* port, FSC_BOOL vconn);
    /**
     * @brief Sample the CC lines to determine the Source attachment orientation.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void DetectCCPinSource(Port_t* port);
    /**
     * @brief Update the selected VCONN line after identifying the unused CC pin.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void updateVCONNSource(Port_t* port);
    /**
     * @brief Update the selected VCONN line after identifying the unused CC pin.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void updateVCONNSource(Port_t* port);
#endif /* FSC_HAVE_SRC || (FSC_HAVE_SNK && FSC_HAVE_ACCMODE) */

#ifdef FSC_HAVE_SNK
    /**
     * @brief Configure CC measurement, Rd and sink-facing controls for an attachment.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void setStateSink(Port_t* port);
    /**
     * @brief Sample the CC lines to determine the Sink attachment orientation.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void DetectCCPinSink(Port_t* port);
    /**
     * @brief Update the selected VCONN line after identifying the unused CC pin.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void updateVCONNSource(Port_t* port);
    /**
     * @brief Update VCONN switch state while the port is attached as Sink.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void updateVCONNSink(Port_t* port);
#endif /* FSC_HAVE_SNK */

    /**
     * @brief Clear the previous attachment and reset port controls and timers.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void clearState(Port_t* port);

    /**
     * @brief Store and apply the requested Type-C Source current advertisement.
     * @param[in,out] port Port whose configured and applied Rp current may change.
     * @param Current USBTypeCCurrent enum value for the requested Source advertisement.
     */
    void UpdateCurrentAdvert(Port_t* port, USBTypeCCurrent Current);

    /**
     * @brief Configure the port and timers for disabled operation.
     * @param[in,out] port Port owning the Type-C state, controller register cache and CC/VBUS
     *     timers.
     */
    void SetStateDisabled(Port_t* port);

#ifdef FSC_DEBUG
    /* Returns local registers as data array */
    /**
     * @brief Copy the FUSB302 register cache into the debug host's fixed-format response.
     * @param[in] port Port whose existing register cache is exported without an I2C transaction.
     * @param[out] data Buffer for the 23 cached register bytes in debug protocol order.
     * @param size Buffer length in bytes. Must be exactly 23.
     * @return TRUE after writing the cache or FALSE on invalid length.
     */
    FSC_BOOL GetLocalRegisters(Port_t* port, FSC_U8* data, FSC_S32 size);

    /**
     * @brief Set the alternate mode options exposed by the legacy Type-C interface.
     * @param mode Legacy alternate-mode option byte.
     * @details Legacy declaration without a definition in this core.
     */
    void   setAlternateModes(FSC_U8 mode);
    /**
     * @brief Read the alternate mode options exposed by the legacy Type-C interface.
     * @return The legacy interface declares an option byte. This core contains no implementation.
     */
    FSC_U8 getAlternateModes(void);
#endif /* FSC_DEBUG */

#ifdef __cplusplus
} // extern "C"
#endif

#endif /* _FSC_TYPEC_H_ */
