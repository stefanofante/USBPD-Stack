/*******************************************************************************
 * @file third_party/fusb302/core/vdm/vdm.h
 * @brief Structured VDM request, message dispatch and timeout API.
 *
 * @details The application queues discovery, Enter/Exit Mode and Attention on a live
 * Port_t from the PD polling context. The policy layer supplies incoming
 * SOP addresses and arrays of 32-bit words, with the VDM header at word
 * zero. Queue success precedes any partner result. Application responses
 * are delivered through the port's VdmManager callbacks.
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
#ifndef __VDM_MANAGER_H__
#define __VDM_MANAGER_H__

#include "PD_Types.h"
#include "Port.h"
#include "fsc_vdm_defs.h"
#include "platform.h"
#include "vdm_callbacks_defs.h"
#include "vendor_info.h"

#ifdef __cplusplus
extern "C"
{
#endif

#ifdef FSC_HAVE_VDM

#define SVID_DEFAULT SVID1_SOP
#define MODE_DEFAULT 0x0001
#define SVID_AUTO_ENTRY 0x1057
#define MODE_AUTO_ENTRY 0x0001

#define NUM_VDM_MODES 6
#define MAX_NUM_SVIDS_PER_SOP 30
#define MAX_SVIDS_PER_MESSAGE 12
#define MIN_DISC_ID_RESP_SIZE 3

/* Millisecond values ticked by 1ms timer. */
#define tVDMSenderResponse 27 * TICK_SCALE_TO_MS
#define tVDMWaitModeEntry 45 * TICK_SCALE_TO_MS
#define tVDMWaitModeExit 45 * TICK_SCALE_TO_MS
#define tVDMSinkTx 18 * TICK_SCALE_TO_MS
#define tDiscoverIdentity 50 * TICK_SCALE_TO_MS

    /*
     * Initialization functions.
     */
    /** @brief DisplayPort SVID-specific Structured VDM command codes. */
    enum
    {
        DP_ALT_STATUS = 0x10,
        DP_ALT_CONFIGURE = 0x11
    };

    /**
     * @brief Queue DisplayPort Status, Configure or Attention on SOP.
     * @param[in,out] port Port with an available VDM transmit slot.
     * @param command DP_ALT_STATUS, DP_ALT_CONFIGURE or ATTENTION.
     * @param mode One-based position of the entered DisplayPort mode.
     * @param vdo Status or Configure object to send.
     * @return FSC_SUCCESS when queued or a nonzero result when transmission is unavailable.
     */
    FSC_S32 requestDisplayPortVdm(Port_t* port, FSC_U8 command, FSC_U8 mode, FSC_U32 vdo);

    /**
     * @brief Queue a DP-style Structured VDM for DisplayPort or VirtualLink.
     * @param[in,out] port Port with an available VDM transmit slot.
     * @param svid DP_SID or VLINK_SID.
     * @param command DP_ALT_STATUS, DP_ALT_CONFIGURE or ATTENTION.
     * @param mode Entered object position.
     * @param vdo Status or Configure payload.
     * @return FSC_SUCCESS when queued or a nonzero result when unavailable.
     */
    FSC_S32 requestDisplayPortVdmForSvid(Port_t* port, FSC_U16 svid, FSC_U8 command,
                                        FSC_U8 mode, FSC_U32 vdo);

    /**
     * @brief Queue the response to an incoming DisplayPort Status or Configure.
     * @param[in,out] port Port processing the request in its polling context.
     * @param request Validated Structured VDM request header.
     * @param ack TRUE for ACK or FALSE for NAK.
     * @param vdo Local Status VDO. Used only in a Status ACK.
     * @return FSC_SUCCESS when queued or nonzero when the VDM transmit slot is occupied.
     */
    FSC_S32 replyDisplayPortVdm(Port_t* port, FSC_U32 request, FSC_BOOL ack, FSC_U32 vdo);

    /**
     * @brief Reset VDM discovery, timeout and mode-entry bookkeeping.
     * @param[in,out] port Port holding the VDM transmit slot, negotiated version and callbacks.
     * @return Zero after resetting the local VDM state.
     */
    FSC_S32 initializeVdm(Port_t* port);
    /**
     * @brief Clear learned partner and cable Structured VDM version limits.
     * @param[in,out] port Port holding the VDM transmit slot, negotiated version and callbacks.
     */
    void resetVdmVersions(Port_t* port);
    /**
     * @brief Check whether the selected SOP address can use Structured VDM 2.1.
     * @param[in] port Port with per-SOP negotiated PD revision and Structured VDM version.
     * @param sop USB PD packet address identifying the port partner or a cable plug.
     * @return TRUE when the selected address can use Structured VDM 2.1.
     */
    FSC_BOOL supportsSvdm21(Port_t* port, SopType sop);

    /*
     * Functions to go through PD VDM flow.
     */
    /* Initiations from DPM */
    /**
     * @brief Queue Discover Identity to the partner or the cable plug at an allowed policy state.
     * @param[in,out] port Port holding the VDM transmit slot, negotiated version and callbacks.
     * @param sop USB PD packet address identifying the port partner or a cable plug.
     * @return 0 when queued. 1 when the target or state is ineligible or the cable identity retry
     *     budget is exhausted.
     */
    FSC_S32 requestDiscoverIdentity(Port_t* port, SopType sop);
    /**
     * @brief Queue a Discover SVIDs request to the selected SOP address.
     * @param[in,out] port Port holding the VDM transmit slot, negotiated version and callbacks.
     * @param sop USB PD packet address identifying the port partner or a cable plug.
     * @return 0 when a Discover SVIDs request is queued. 1 when the policy state cannot initiate
     *     it.
     */
    FSC_S32 requestDiscoverSvids(Port_t* port, SopType sop);
    /**
     * @brief Queue Discover Modes for the given SVID and SOP address.
     * @param[in,out] port Port holding the VDM transmit slot, negotiated version and callbacks.
     * @param sop USB PD packet address identifying the port partner or a cable plug.
     * @param svid USB-IF Standard or Vendor ID from the Structured VDM header.
     * @return 0 when the Discover Modes request is queued. 1 when the policy state cannot initiate
     *     it.
     */
    FSC_S32 requestDiscoverModes(Port_t* port, SopType sop, FSC_U16 svid);
    /**
     * @brief Queue a mode Attention with only a Structured VDM header.
     * @param[in,out] port Port holding the VDM transmit slot, negotiated version and callbacks.
     * @param sop USB PD packet address identifying the port partner or a cable plug.
     * @param svid USB-IF Standard or Vendor ID from the Structured VDM header.
     * @param mode One-based object position identifying the active mode.
     * @return 0 when the header-only Attention is queued. 1 when transmission is refused.
     */
    FSC_S32 requestSendAttention(Port_t* port, SopType sop, FSC_U16 svid, FSC_U8 mode);
    /**
     * @brief Queue a general Enter Mode without an additional VDO.
     * @param[in,out] port Port holding the VDM transmit slot, negotiated version and callbacks.
     * @param sop USB PD packet address identifying the port partner or a cable plug.
     * @param svid USB-IF Standard or Vendor ID from the Structured VDM header.
     * @param mode_index One-based Structured VDM mode position.
     * @return 0 when the header-only request is queued. 1 if policy refuses it or the SVID
     *     requires a payload.
     */
    FSC_S32 requestEnterMode(Port_t* port, SopType sop, FSC_U16 svid, FSC_U32 mode_index);
    /**
     * @brief Queue an Enter Mode with a configuration VDO.
     * @param[in,out] port Port holding the VDM transmit slot, negotiated version and callbacks.
     * @param sop USB PD packet address identifying the port partner or a cable plug.
     * @param svid USB-IF Standard or Vendor ID from the Structured VDM header.
     * @param mode_index One-based Structured VDM mode position.
     * @param vdo Mode configuration word sent after the Structured VDM header.
     * @return 0 when queued. 1 when state, SOP, SVDM revision or mode position prevents it.
     */
    FSC_S32 requestEnterModeWithVdo(Port_t* port, SopType sop, FSC_U16 svid,
                                     FSC_U8 mode_index, FSC_U32 vdo);
    /**
     * @brief Queue Attention with a configuration VDO after the header.
     * @param[in,out] port Port holding the VDM transmit slot, negotiated version and callbacks.
     * @param sop USB PD packet address identifying the port partner or a cable plug.
     * @param svid USB-IF Standard or Vendor ID from the Structured VDM header.
     * @param mode_index One-based Structured VDM mode position.
     * @param vdo Mode-specific Attention payload. The selected mode defines its meaning.
     * @return 0 when Attention is queued. 1 when the state or mode wire requirements prevent it.
     */
    FSC_S32 requestSendAttentionWithVdo(Port_t* port, SopType sop, FSC_U16 svid,
                                          FSC_U8 mode_index, FSC_U32 vdo);
    /**
     * @brief Report completed mode messages to the per-port VDM application callbacks.
     * @param[in,out] port Port holding the VDM transmit slot, negotiated version and callbacks.
     * @param success TRUE when the transport completed this VDM successfully.
     */
    void notifyVdmMessageSent(Port_t* port, FSC_BOOL success);
    /**
     * @brief Queue an Exit Mode request for the specified SVID and object position.
     * @param[in,out] port Port holding the VDM transmit slot, negotiated version and callbacks.
     * @param sop USB PD packet address identifying the port partner or a cable plug.
     * @param svid USB-IF Standard or Vendor ID from the Structured VDM header.
     * @param mode_index One-based Structured VDM mode position.
     * @return 0 when queued. 1 when policy is outside Ready.
     */
    FSC_S32 requestExitMode(Port_t* port, SopType sop, FSC_U16 svid, FSC_U32 mode_index);
    /**
     * @brief Declare the legacy request to exit every active mode.
     * @return No result is defined by this source tree. The declaration is retained for compatibility.
     */
    FSC_S32 requestExitAllModes(void);

    /* receiving end */
    /**
     * @brief Validate a received VDM and dispatch its command and SOP address.
     * @param[in,out] port Port holding the VDM transmit slot, negotiated version and callbacks.
     * @param sop USB PD packet address identifying the port partner or a cable plug.
     * @param[in] arr_in Received 32-bit VDM words in wire order, starting with the Structured VDM
     *     header.
     * @param length_in Number of words in arr_in, including the header.
     * @return Handler status, normally 0 for handled. Returns 1 for malformed or unmatched
     *     transactions and propagates command-specific errors.
     */
    FSC_S32 processVdmMessage(Port_t* port, SopType sop, FSC_U32* arr_in, FSC_U32 length_in);
    /**
     * @brief Respond to Discover Identity or decode a matching identity response.
     * @param[in,out] port Port holding the VDM transmit slot, negotiated version and callbacks.
     * @param sop USB PD packet address identifying the port partner or a cable plug.
     * @param[in] arr_in Received 32-bit VDM words in wire order, starting with the Structured VDM
     *     header.
     * @param length_in Number of words in arr_in, including the header.
     * @return 0 when handled, including NAK processing. -1 when the request uses the wrong SID.
     */
    FSC_S32 processDiscoverIdentity(Port_t* port, SopType sop, FSC_U32* arr_in, FSC_U32 length_in);
    /**
     * @brief Respond to Discover SVIDs or decode a matching page of SVIDs.
     * @param[in,out] port Port holding the VDM transmit slot, negotiated version and callbacks.
     * @param sop USB PD packet address identifying the port partner or a cable plug.
     * @param[in] arr_in Received 32-bit VDM words in wire order, starting with the Structured VDM
     *     header.
     * @param length_in Number of words in arr_in, including the header.
     * @return 0 when handled, -1 for the wrong SID, or 1 for an invalid page or response target.
     */
    FSC_S32 processDiscoverSvids(Port_t* port, SopType sop, FSC_U32* arr_in, FSC_U32 length_in);
    /**
     * @brief Respond to Discover Modes or decode the returned Mode VDO list.
     * @param[in,out] port Port holding the VDM transmit slot, negotiated version and callbacks.
     * @param sop USB PD packet address identifying the port partner or a cable plug.
     * @param[in] arr_in Received 32-bit VDM words in wire order, starting with the Structured VDM
     *     header.
     * @param length_in Number of words in arr_in, including the header.
     * @return 0 when handled, including NAK processing. 1 for a response on an unsupported SOP
     *     address.
     */
    FSC_S32 processDiscoverModes(Port_t* port, SopType sop, FSC_U32* arr_in, FSC_U32 length_in);
    /**
     * @brief Validate and process an Enter Mode request or match a response to the pending entry.
     * @param[in,out] port Port holding the VDM transmit slot, negotiated version and callbacks.
     * @param sop USB PD packet address identifying the port partner or a cable plug.
     * @param[in] arr_in Received 32-bit VDM words in wire order, starting with the Structured VDM
     *     header.
     * @param length_in Number of words in arr_in, including the header.
     * @return 0 after handling the request or completion, including NAK and BUSY outcomes.
     */
    FSC_S32 processEnterMode(Port_t* port, SopType sop, FSC_U32* arr_in, FSC_U32 length_in);
    /**
     * @brief Validate and process an Exit Mode request or match a response to the pending exit.
     * @param[in,out] port Port holding the VDM transmit slot, negotiated version and callbacks.
     * @param sop USB PD packet address identifying the port partner or a cable plug.
     * @param[in] arr_in Received 32-bit VDM words in wire order, starting with the Structured VDM
     *     header.
     * @param length_in Number of words in arr_in, including the header.
     * @return 0 after dispatching the exit request or completion, including negative outcomes.
     */
    FSC_S32 processExitMode(Port_t* port, SopType sop, FSC_U32* arr_in, FSC_U32 length_in);
    /**
     * @brief Validate Attention and dispatch the mode position and optional object.
     * @param[in,out] port Port holding the VDM transmit slot, negotiated version and callbacks.
     * @param sop USB PD packet address identifying the port partner or a cable plug.
     * @param[in] arr_in Received 32-bit VDM words in wire order, starting with the Structured VDM
     *     header.
     * @param length_in Number of words in arr_in, including the header.
     * @return 0 when dispatched or ignored. 1 for an invalid application Attention header or object
     *     count.
     */
    FSC_S32 processAttention(Port_t* port, SopType sop, FSC_U32* arr_in, FSC_U32 length_in);
    /**
     * @brief Route an SVID-specific VDM to the supported alternate mode handler.
     * @param[in,out] port Port holding the VDM transmit slot, negotiated version and callbacks.
     * @param sop USB PD packet address identifying the port partner or a cable plug.
     * @param[in] arr_in Received 32-bit VDM words in wire order, starting with the Structured VDM
     *     header.
     * @param length_in Number of words in arr_in, including the header.
     * @return 0 after dispatching to an alternate mode handler or scheduling the default response.
     */
    FSC_S32 processSvidSpecific(Port_t* port, SopType sop, FSC_U32* arr_in, FSC_U32 length_in);

    /* Private function */
    /**
     * @brief Check whether the current policy permits responding to a partner VDM.
     * @param[in,out] port Port holding the VDM transmit slot, negotiated version and callbacks.
     * @param vdm_hdr Received Structured VDM header, including the command under evaluation.
     * @return TRUE when the current policy permits a response to this SOP request.
     */
    FSC_BOOL evalResponseToSopVdm(Port_t* port, doDataObject_t vdm_hdr);
    /**
     * @brief Check whether the current policy permits a cable-directed VDM operation.
     * @param[in,out] port Port holding the VDM transmit slot, negotiated version and callbacks.
     * @param vdm_hdr Received Structured VDM header supplied by the caller.
     * @return Current cable-response permission. This implementation always returns FALSE.
     */
    FSC_BOOL evalResponseToCblVdm(Port_t* port, doDataObject_t vdm_hdr);
    /**
     * @brief Queue a VDM and mark the transaction as expecting a response.
     * @param[in,out] port Port holding the VDM transmit slot, negotiated version and callbacks.
     * @param sop USB PD packet address identifying the port partner or a cable plug.
     * @param[in] arr Array of VDM words with the app payload after the header.
     * @param length Word count, including the Structured VDM header.
     * @param n_pe Policy state that waits for the VDM result.
     */
    void
    sendVdmMessageWithTimeout(Port_t* port, SopType sop, FSC_U32* arr, FSC_U32 length, FSC_S32 n_pe);
    /**
     * @brief Report expiration of the active VDM response deadline.
     * @param[in,out] port Port holding the VDM transmit slot, negotiated version and callbacks.
     */
    void vdmMessageTimeout(Port_t* port);
    /**
     * @brief Arm the response deadline appropriate for the active VDM policy state.
     * @param[in,out] port Port holding the VDM transmit slot, negotiated version and callbacks.
     * @param n_pe Pending result state used to select the entry, exit or ordinary VDM timeout.
     */
    void startVdmTimer(Port_t* port, FSC_S32 n_pe);
    /**
     * @brief Report VDM transmit failure and restore policy state.
     * @param[in,out] port Port holding the VDM transmit slot, negotiated version and callbacks.
     */
    void sendVdmMessageFailed(Port_t* port);
    /**
     * @brief Report the failed or expired VDM to its operation-specific callback and restore
     * policy.
     * @param[in,out] port Port holding the VDM transmit slot, negotiated version and callbacks.
     */
    void resetPolicyState(Port_t* port);

    /**
     * @brief Stage the VDM objects and remember the policy state for transmit completion.
     * @param[in,out] port Port whose single VDM transmit slot is filled.
     * @param sop Destination SOP address for this transaction.
     * @param[in] arr Array of VDM words with the Structured VDM header at element zero.
     * @param length Length of arr in 32-bit words, including the header.
     * @param next_ps Policy state to enter after sending the VDM.
     */
    void
    sendVdmMessage(Port_t* port, SopType sop, FSC_U32* arr, FSC_U32 length, PolicyState_t next_ps);

    /**
     * @brief Check the default mode-discovery masks before automatic mode selection.
     * @param[in,out] port Port holding the VDM transmit slot, negotiated version and callbacks.
     * @param mode_in Raw partner Mode VDO being considered for automatic entry.
     * @return TRUE when automatic entry is enabled and the word equals MODE_AUTO_ENTRY.
     */
    FSC_BOOL evaluateModeEntry(Port_t* port, FSC_U32 mode_in);

#endif /* FSC_HAVE_VDM */

#ifdef __cplusplus
} // extern "C"
#endif

#endif /* __VDM_MANAGER_H__ */
