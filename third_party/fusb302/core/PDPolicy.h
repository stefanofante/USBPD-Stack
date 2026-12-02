/*******************************************************************************
 * @file third_party/fusb302/core/PDPolicy.h
 * @brief Policy Engine API used by Type-C, the protocol layer and VDM dispatch.
 *
 * @details Use USBPDEnable() or USBPDDisable() from the Type-C attachment lifecycle.
 * The core invokes USBPDPolicyEngine() after servicing protocol events.
 * State-specific handlers advance their PolicySubIndex and rely on the same
 * Port_t across calls. PolicySendCommand() and PolicySendData() stage an
 * asynchronous transmission. Their status codes distinguish completion,
 * retry, abort and error paths.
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
#ifndef _PDPOLICY_H_
#define _PDPOLICY_H_

#include "Port.h"
#include "platform.h"

#ifdef __cplusplus
extern "C"
{
#endif

#ifdef FSC_DEBUG
#include "Log.h"
#endif /* FSC_DEBUG */

    /**
     * @brief Initialize PD state and configure the PHY for the current Type-C orientation and
     * roles.
     * @param[in,out] port Attached port whose roles, protocol counters and controller registers
     *     are initialized.
     * @param DeviceUpdate TRUE to program the controller registers as part of enabling PD.
     * @param TypeCDFP Current Type-C power role, SOURCE or SINK, used to initialize policy.
     */
    void USBPDEnable(Port_t* port, FSC_BOOL DeviceUpdate, SourceOrSink TypeCDFP);
    /**
     * @brief Stop the PD state machines and reset their hardware and software state.
     * @param[in,out] port Port whose active PD policy and protocol state are being cleared.
     * @param DeviceUpdate TRUE to write the corresponding hardware configuration to the FUSB302.
     */
    void USBPDDisable(Port_t* port, FSC_BOOL DeviceUpdate);

    /**
     * @brief Dispatch a single policy step and report state changes to observers.
     * @param[in,out] port Port carrying the current policy state, protocol events and PD timers.
     * @details Call after servicing the protocol layer. Dispatch can change policy, queue a
     * message or notify observers.
     */
    void USBPDPolicyEngine(Port_t* port);
    /**
     * @brief Move the Type-C state machine into error recovery.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicyErrorRecovery(Port_t* port);

#if (defined(FSC_HAVE_SRC) || (defined(FSC_HAVE_SNK) && defined(FSC_HAVE_ACCMODE)))
    /**
     * @brief Send a Hard Reset as Source and transition to the default supply state.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySourceSendHardReset(Port_t* port);
    /**
     * @brief Acknowledge a received Soft Reset and advertise source capabilities again.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     * @param sop USB PD packet address identifying the port partner or a cable plug.
     */
    void PolicySourceSoftReset(Port_t* port, SopType sop);
    /**
     * @brief Send Soft_Reset as Source and resume capability advertisement after Accept.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySourceSendSoftReset(Port_t* port);
    /**
     * @brief Reset protocol state and initialize the Source policy and VBUS checks.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySourceStartup(Port_t* port);
    /**
     * @brief Wait for the next capability advertisement or discover the cable.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySourceDiscovery(Port_t* port);
    /**
     * @brief Advertise Source_Capabilities and handle a Request or capability timeout.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySourceSendCaps(Port_t* port);
    /**
     * @brief Disable PD advertisement until the source configuration changes.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySourceDisabled(Port_t* port);
    /**
     * @brief Remove the old contract, cycle the Source power path and restore default VBUS.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySourceTransitionDefault(Port_t* port);
    /**
     * @brief Validate the selected PDO and choose whether to transition the supply or reject the
     * request.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySourceNegotiateCap(Port_t* port);
    /**
     * @brief Apply the selected Source PDO, signal PS_RDY and enter Source Ready.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySourceTransitionSupply(Port_t* port);
    /**
     * @brief Reply to an unsupported Source capability request and resume policy.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySourceCapabilityResponse(Port_t* port);
    /**
     * @brief Dispatch traffic and local requests while a Source contract is active.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySourceReady(Port_t* port);
    /**
     * @brief Send the local Source PDO list from Source policy.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySourceGiveSourceCap(Port_t* port);
    /**
     * @brief Request, receive and store the partner Source PDOs from Source policy.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySourceGetSourceCap(Port_t* port);
    /**
     * @brief Request, receive and store the partner Sink PDOs from Source policy.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySourceGetSinkCap(Port_t* port);
    /**
     * @brief Send the PD Ping control message from Source Ready.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySourceSendPing(Port_t* port);
    /**
     * @brief Request the Sink's minimum operating current and complete the power transition.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySourceGotoMin(Port_t* port);
    /**
     * @brief Send the local Sink PDO list from Source policy.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySourceGiveSinkCap(Port_t* port);
    /**
     * @brief Initiate a data role swap from Source policy and complete it after Accept.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySourceSendDRSwap(Port_t* port);
    /**
     * @brief Evaluate an incoming data role swap from Source policy and apply the accepted
     * transition.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySourceEvaluateDRSwap(Port_t* port);
    /**
     * @brief Initiate a VCONN source swap from Source policy and complete it after Accept.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySourceSendVCONNSwap(Port_t* port);
    /**
     * @brief Evaluate an incoming VCONN source swap from Source policy and apply the accepted
     * transition.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySourceEvaluateVCONNSwap(Port_t* port);
    /**
     * @brief Initiate a power role swap from Source policy and complete it after Accept.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySourceSendPRSwap(Port_t* port);
    /**
     * @brief Evaluate an incoming power role swap from Source policy and apply the accepted
     * transition.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySourceEvaluatePRSwap(Port_t* port);
    /**
     * @brief Idle until a new power capability advertisement is requested.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySourceWaitNewCapabilities(Port_t* port);
    /**
     * @brief Handle a partner Alert and request status when supported.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySourceAlertReceived(Port_t* port);
#endif /* FSC_HAVE_SRC || (FSC_HAVE_SNK && FSC_HAVE_ACCMODE) */

#ifdef FSC_HAVE_SNK
    /**
     * @brief Send a Hard Reset as Sink and enter Transition to Default.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySinkSendHardReset(Port_t* port);
    /**
     * @brief Acknowledge a received Soft Reset and resume waiting for Source_Capabilities.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySinkSoftReset(Port_t* port);
    /**
     * @brief Send Soft_Reset as Sink and resume waiting for capabilities after Accept.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySinkSendSoftReset(Port_t* port);
    /**
     * @brief Drop the Sink contract and wait for the Source to cycle VBUS.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySinkTransitionDefault(Port_t* port);
    /**
     * @brief Reset protocol state and initialize the Sink policy before capability discovery.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySinkStartup(Port_t* port);
    /**
     * @brief Wait for VBUS before entering the Sink capability wait state.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySinkDiscovery(Port_t* port);
    /**
     * @brief Wait for Source_Capabilities or recover when the policy timer expires.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySinkWaitCaps(Port_t* port);
    /**
     * @brief Evaluate advertised Source PDOs against the Sink's voltage and current policy.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySinkEvaluateCaps(Port_t* port);
    /**
     * @brief Send the selected Request and handle Accept, Wait, Reject or timeout.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySinkSelectCapability(Port_t* port);
    /**
     * @brief Wait for PS_RDY before treating the selected Sink PDO as an explicit contract.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySinkTransitionSink(Port_t* port);
    /**
     * @brief Dispatch traffic and local requests while a Sink contract is active.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySinkReady(Port_t* port);
    /**
     * @brief Send the local Sink PDO list from Sink policy.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySinkGiveSinkCap(Port_t* port);
    /**
     * @brief Request, receive and store the partner Sink PDOs from Sink policy.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySinkGetSinkCap(Port_t* port);
    /**
     * @brief Send the local Source PDO list from Sink policy.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySinkGiveSourceCap(Port_t* port);
    /**
     * @brief Request, receive and store the partner Source PDOs from Sink policy.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySinkGetSourceCap(Port_t* port);
    /**
     * @brief Initiate a data role swap from Sink policy and complete it after Accept.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySinkSendDRSwap(Port_t* port);
    /**
     * @brief Evaluate an incoming data role swap from Sink policy and apply the accepted
     * transition.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySinkEvaluateDRSwap(Port_t* port);
    /**
     * @brief Initiate a VCONN source swap from Sink policy and complete it after Accept.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySinkSendVCONNSwap(Port_t* port);
    /**
     * @brief Evaluate an incoming VCONN source swap from Sink policy and apply the accepted
     * transition.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySinkEvaluateVCONNSwap(Port_t* port);
    /**
     * @brief Initiate a power role swap from Sink policy and complete it after Accept.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySinkSendPRSwap(Port_t* port);
    /**
     * @brief Evaluate an incoming power role swap from Sink policy and apply the accepted
     * transition.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySinkEvaluatePRSwap(Port_t* port);
    /**
     * @brief Handle a Source Alert and request status when supported.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySinkAlertReceived(Port_t* port);
#endif /* FSC_HAVE_SNK */

    /**
     * @brief Send the revision-appropriate response for an unsupported PD message.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicyNotSupported(Port_t* port);
    /**
     * @brief Recover from an invalid Policy Engine state according to the active power role.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicyInvalidState(Port_t* port);
    /**
     * @brief Handle the receive-mode BIST policy state.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void policyBISTReceiveMode(Port_t* port);
    /**
     * @brief Handle packet reception while operating in BIST mode.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void policyBISTFrameReceived(Port_t* port);
    /**
     * @brief Enable the PHY test carrier for the BIST duration and then exit test mode.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void policyBISTCarrierMode2(Port_t* port);
    /**
     * @brief Put the PHY into Test Data mode until the BIST session ends.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void policyBISTTestData(Port_t* port);

#ifdef FSC_HAVE_EXT_MSG
    /**
     * @brief Handle a policy request for the partner's country codes.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicyGetCountryCodes(Port_t* port);
    /**
     * @brief Respond to Get_Country_Codes for the current PD role.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicyGiveCountryCodes(Port_t* port);
    /**
     * @brief Respond to a request for the partner-specific country information payload.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicyGiveCountryInfo(Port_t* port);
    /**
     * @brief Request and process the Source PPS Status response.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicyGetPPSStatus(Port_t* port);
    /**
     * @brief Build a PPS Status response from the platform's supply settings.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicyGivePPSStatus(Port_t* port);
#endif /* FSC_HAVE_EXT_MSG */

    /**
     * @brief Send the application-selected PD control message from Ready.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySendGenericCommand(Port_t* port);
    /**
     * @brief Send the application-selected PD data message from Ready.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySendGenericData(Port_t* port);

    /**
     * @brief Request a protocol Hard Reset and synchronize the policy transition.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicySendHardReset(Port_t* port);

    /**
     * @brief Stage a PD control message and handle asynchronous transmit completion.
     * @param[in,out] port Port carrying the PD transmit state, retry count and protocol timer.
     * @param Command USB PD control-message type number, with zero data objects.
     * @param nextState Policy state to enter after transmit completion.
     * @param subIndex Policy substate to select under nextState.
     * @param sop Destination SOP address used for roles and negotiated revision.
     * @return STAT_BUSY while queued, pending or retrying, STAT_SUCCESS on completion, STAT_ABORT
     *     if preempted or STAT_ERROR on failure.
     */
    FSC_U8 PolicySendCommand(
            Port_t* port, FSC_U8 Command, PolicyState_t nextState, FSC_U8 subIndex, SopType sop);

    /**
     * @brief Stage PD data objects and advance policy after transmit completion.
     * @param[in,out] port Port whose header, payload staging and transmit state are advanced.
     * @param MessageType USB PD data or extended-message type number.
     * @param[in] data Payload bytes copied to policy TX staging when the transmission starts.
     * @param len Payload length in bytes, excluding the message header. Ordinary messages use a
     *     whole number of four-byte data objects.
     * @param nextState Policy state to enter after successful transmit.
     * @param subIndex Policy substate to select under nextState.
     * @param sop Destination SOP address used for roles and negotiated revision.
     * @param extMsg TRUE to use the extended-message path when compiled in.
     * @return STAT_BUSY while queued, pending or retrying, STAT_SUCCESS on completion, STAT_ABORT
     *     if preempted or STAT_ERROR on failure.
     */
    FSC_U8 PolicySendData(Port_t*       port,
                          FSC_U8        MessageType,
                          void*         data,
                          FSC_U32       len,
                          PolicyState_t nextState,
                          FSC_U8        subIndex,
                          SopType       sop,
                          FSC_BOOL      extMsg);

    /**
     * @brief Cache received Source or Sink capability objects for subsequent policy decisions.
     * @param[in,out] port Port containing the received capability header and PDOs to cache.
     * @param IsSourceCaps TRUE for Source_Capabilities. FALSE stores the message as
     *     Sink_Capabilities.
     */
    void UpdateCapabilitiesRx(Port_t* port, FSC_BOOL IsSourceCaps);

    /**
     * @brief Decode a BIST data message and select the supported BIST policy state.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void processDMTBIST(Port_t* port);

#ifdef FSC_HAVE_VDM
    /* Shim functions for VDM code */
    /**
     * @brief Reset per-port VDM state and response timers.
     * @param[in,out] port Port whose VDM timers, state and callback table receive defaults.
     */
    void InitializeVdmManager(Port_t* port);
    /**
     * @brief Convert received PD objects to wire words and dispatch the VDM.
     * @param[in,out] port Port with the recently decoded PD header and VDM data objects.
     * @param sop SOP address from the receive protocol, used for dispatch.
     */
    void convertAndProcessVdmMessage(Port_t* port, SopType sop);
    /**
     * @brief Dispatch the active VDM transaction or process a reported transmit failure.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void doVdmCommand(Port_t* port);
    /**
     * @brief Submit Discover Identity in the legacy policy interface.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     * @details Legacy declaration without a definition in this core.
     */
    void doDiscoverIdentity(Port_t* port);
    /**
     * @brief Submit Discover SVIDs in the legacy policy interface.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     * @details Legacy declaration without a definition in this core.
     */
    void doDiscoverSvids(Port_t* port);
    /**
     * @brief Send the queued VDM and advance to its response or completion state.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicyGiveVdm(Port_t* port);
    /**
     * @brief Process a received VDM or expire the pending VDM response timer.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void PolicyVdm(Port_t* port);
    /**
     * @brief Advance the built-in alternate mode discovery sequence.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void autoVdmDiscovery(Port_t* port);
    /**
     * @brief Transmit a Cable Reset and restore the appropriate Ready state.
     * @param[in,out] port Port with a pending cable reset and a saved policy state to resume.
     */
    void PolicySendCableReset(Port_t* port);
    /**
     * @brief Advance the protocol steps that precede or complete a Cable Reset.
     * @param[in,out] port Port whose active PolicyState, substate, protocol flags and timers are
     *     serviced.
     */
    void processCableResetState(Port_t* port);
#endif /* FSC_HAVE_VDM */

    /**
     * @brief Decode the FUSB302 FIFO SOP tag into a PD SOP address.
     * @param data FUSB302 receive FIFO token. The SOP code is in the upper three bits.
     * @return Decoded SOP address, or SOP_TYPE_ERROR for an unrecognized token.
     */
    SopType TokenToSopType(FSC_U8 data);

#ifdef __cplusplus
} // extern "C"
#endif

#endif /* _PDPOLICY_H_ */
