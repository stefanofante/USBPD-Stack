/*******************************************************************************
 * @file third_party/fusb302/core/vdm/vdm_callbacks_defs.h
 * @brief Callback types and per-port binding for Structured VDM applications.
 *
 * @details VdmManager groups callbacks for discovery responses, mode entry and
 * exit decisions, partner results, Attention and transmit completion.
 * The C core passes the invoking Port_t to each callback. app_context
 * provides borrowed application storage for that port. Install overrides
 * after port initialization and keep the context valid during polling.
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
#ifndef __FSC_VDM_CALLBACKS_DEFS_H__
#define __FSC_VDM_CALLBACKS_DEFS_H__
/*
 * This file defines types for callbacks that the VDM block will use.
 * The intention is for the user to define functions that return data
 * that VDM messages require, ex whether or not to enter a mode.
 */
#ifdef FSC_HAVE_VDM

#include "PD_Types.h"
#include "vdm_types.h"

#ifdef __cplusplus
extern "C"
{
#endif

    typedef struct Port Port_t;

    /**
     * @brief Build the application Identity response.
     * @param port Port responding to Discover Identity.
     * @return The ID Header and any additional identity VDOs selected by the application.
     */
    typedef Identity (*RequestIdentityInfo)(Port_t* port);

    /**
     * @brief Supply the application SVIDs for discovery.
     * @param port Port responding to Discover SVIDs.
     * @return SVID entries and a count, or nack to reject the request.
     */
    typedef SvidInfo (*RequestSvidInfo)(Port_t* port);

    /**
     * @brief Supply the mode list for the requested SVID.
     * @param port Port responding to Discover Modes.
     * @return Mode VDOs in object-position order, or nack. The unnamed second argument is the requested SVID.
     */
    typedef ModesInfo (*RequestModesInfo)(Port_t* port, FSC_U16);

    /**
     * @brief Decide whether to accept a legacy mode entry.
     * @param port UFP receiving the request.
     * @param svid Requested SVID.
     * @param mode_index One-based mode position from the request.
     * @return TRUE to send ACK, FALSE to send NAK.
     */
    typedef FSC_BOOL (*ModeEntryRequest)(Port_t* port, FSC_U16 svid, FSC_U32 mode_index);

    /**
     * @brief Decide whether to accept a mode exit.
     * @param port UFP receiving the request.
     * @param svid Requested SVID.
     * @param mode_index Mode position or EXIT_ALL from the request.
     * @return TRUE to send ACK, FALSE to send NAK.
     */
    typedef FSC_BOOL (*ModeExitRequest)(Port_t* port, FSC_U16 svid, FSC_U32 mode_index);

    /**
     * @brief Deliver the result of a locally initiated mode entry.
     * @param port Initiating DFP.
     * @param success TRUE when the partner sent ACK.
     * @param svid SVID of the requested mode.
     * @param mode_index Object position from the request.
     * @return Application result. The current dispatcher does not consume it.
     */
    typedef FSC_BOOL (*EnterModeResult)(Port_t*  port,
                                        FSC_BOOL success,
                                        FSC_U16  svid,
                                        FSC_U32  mode_index);

    /**
     * @brief Deliver the result of a locally initiated mode exit.
     * @param port Initiating DFP.
     * @param success TRUE when the partner sent ACK.
     * @param svid SVID of the requested mode.
     * @param mode_index Object position from the request.
     */
    typedef void (*ExitModeResult)(Port_t* port, FSC_BOOL success, FSC_U16 svid, FSC_U32 mode_index);

    /**
     * @brief Deliver a partner or cable identity result.
     * @param port Port that requested identity.
     * @param success TRUE when the identity response was decoded.
     * @param sop Address of the partner or cable queried.
     * @param id Resulting Identity data when success is TRUE.
     */
    typedef void (*InformIdentity)(Port_t* port, FSC_BOOL success, SopType sop, Identity id);

    /**
     * @brief Deliver a page of discovered SVIDs.
     * @param port Port that requested the page.
     * @param success TRUE when the page is available.
     * @param sop SOP address of the query.
     * @param svid_info Decoded SVID list and valid entry count.
     */
    typedef void (*InformSvids)(Port_t* port, FSC_BOOL success, SopType sop, SvidInfo svid_info);

    /**
     * @brief Deliver the partner mode list.
     * @param port Port that requested the list.
     * @param success TRUE when the list is available.
     * @param sop SOP address of the query.
     * @param modes_info SVID and Mode VDO list in object-position order.
     */
    typedef void (*InformModes)(Port_t* port, FSC_BOOL success, SopType sop, ModesInfo modes_info);

    /**
     * @brief Dispatch a header-only Attention.
     * @param port Port receiving Attention.
     * @param svid SVID of the active mode.
     * @param mode_index Object position identifying that mode.
     */
    typedef void (*InformAttention)(Port_t* port, FSC_U16 svid, FSC_U8 mode_index);

    /**
     * @brief Validate an Enter Mode carrying one application configuration word.
     * @param port UFP receiving the request.
     * @param svid SVID of the requested mode.
     * @param mode_index One-based position in the local mode list.
     * @param vdo Application mode configuration.
     * @return TRUE to send ACK, FALSE to send NAK.
     */
    typedef FSC_BOOL (*ModeEntryWithVdo)(Port_t* port, FSC_U16 svid,
                                         FSC_U8 mode_index, FSC_U32 vdo);
    /**
     * @brief Deliver an Attention carrying updated application capabilities.
     * @param port DFP receiving Attention.
     * @param svid SVID identifying the application mode.
     * @param mode_index One-based position of the active mode.
     * @param vdo Updated Discover Modes capability word.
     */
    typedef void (*AttentionWithVdo)(Port_t* port, FSC_U16 svid,
                                     FSC_U8 mode_index, FSC_U32 vdo);
    /**
     * @brief Report completion of a mode response or transmitted Attention.
     * @param port Port that sent the message.
     * @param svid SVID identifying the mode application.
     * @param command Structured VDM command number.
     * @param mode_index Object position from the transmitted header.
     * @param success TRUE when the protocol reports successful transmission.
     */
    typedef void (*ModeMessageSent)(Port_t* port, FSC_U16 svid, FSC_U8 command,
                                   FSC_U8 mode_index, FSC_BOOL success);

    /**
     * @brief Deliver a validated DisplayPort VDM or a response timeout.
     * @param port Port carrying the DisplayPort transaction.
     * @param header Structured VDM header. On timeout it is the original request header.
     * @param vdo Payload where present, or zero for a header-only completion or timeout.
     * @param timeout TRUE when the request failed to transmit or its response deadline expired.
     */
    typedef void (*DisplayPortVdm)(Port_t* port, FSC_U32 header, FSC_U32 vdo, FSC_BOOL timeout);

    /**
     * @brief Query whether the application owns Structured VDMs for an SVID.
     * @param port Port invoking the callback.
     * @param svid Standard or vendor identifier carried by the VDM.
     * @return TRUE when the application handles the mode.
     */
    typedef FSC_BOOL (*ManagedMode)(Port_t* port, FSC_U16 svid);

    /** @brief Per-port VDM callback table filled by the core and optionally overridden by the application. */
    typedef struct
    {
        /* callbacks! */
        RequestIdentityInfo req_id_info;
        RequestSvidInfo     req_svid_info;
        RequestModesInfo    req_modes_info;
        ModeEntryRequest    req_mode_entry;
        ModeExitRequest     req_mode_exit;
        EnterModeResult     enter_mode_result;
        ExitModeResult      exit_mode_result;
        InformIdentity      inform_id;
        InformSvids         inform_svids;
        InformModes         inform_modes;
        InformAttention     inform_attention;
        ModeEntryWithVdo     req_mode_entry_with_vdo;
        AttentionWithVdo     inform_attention_with_vdo;
        ModeMessageSent     mode_message_sent;
        ManagedMode         managed_mode; /**< Application-owned Structured VDM SVIDs. */
        DisplayPortVdm      displayport_vdm; /**< Optional per-port DisplayPort application. */
        ManagedMode          required_svdm21; /**< SVID requiring SOP and payload-bearing SVDM 2.1 mode messages. */
        void*               app_context; /**< Application-owned context for this port. */
    } VdmManager;

#ifdef __cplusplus
} // extern "C"
#endif

#endif /* FSC_HAVE_VDM */

#endif /* __FSC_VDM_CALLBACKS_DEFS_H__ */
