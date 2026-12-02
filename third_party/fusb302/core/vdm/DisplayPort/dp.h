/*******************************************************************************
 * @file third_party/fusb302/core/vdm/DisplayPort/dp.h
 * @brief Vendor API for optional FUSB302 DisplayPort Alternate Mode support.
 *
 * @details With FSC_HAVE_DP, the VDM layer initializes per-port DP state and
 * dispatches DP SVID traffic through these callbacks. The status and
 * configuration helpers queue or handle partner VDMs. A board that includes
 * this module must provide GPIO or mux routing for the selected pin
 * assignment and propagate HPD and other partner status to its DP path.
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
#ifdef FSC_HAVE_DP

#ifdef __cplusplus
extern "C"
{
#endif

#ifndef __DISPLAYPORT_DP_H__
#define __DISPLAYPORT_DP_H__

#include "PD_Types.h"
#include "Port.h"
#include "dp_types.h"
#include "platform.h"
#include "vdm_types.h"

    /**
     * @brief Reset the DisplayPort alternate mode state for the port.
     * @param[in,out] port Port whose DisplayPort capabilities, status and state receive defaults.
     */
    void DP_Initialize(struct Port* port);

    /*  Interface used by VDM/policy engines */
    /*  Initiate status request - call to get status of port partner */
    /**
     * @brief Queue a DisplayPort Status Update request to the port partner.
     * @param[in,out] port Port with an active DisplayPort mode position used to build the Status
     *     request.
     */
    void DP_RequestPartnerStatus(struct Port* port);
    /*  Initiate config request - call to configure port partner */
    /**
     * @brief Queue a DisplayPort Configure request with the selected configuration.
     * @param[in,out] port Port whose DisplayPort mode state and partner configuration are
     *     serviced.
     * @param in Selected DisplayPort configuration VDO to send to the partner.
     */
    void DP_RequestPartnerConfig(struct Port* port, DisplayPortConfig_t in);

    /**
     * @brief Logic to decide capability to accecpt from UFP_U
     * @param[in,out] port Port whose DisplayPort mode state and partner configuration are
     *     serviced.
     * @param mode_in Partner's raw DisplayPort Mode VDO to use for role and pin selection.
     * @return TRUE when auto-entry prerequisites and role checks pass. The current implementation
     *     also returns TRUE if pin selection fails.
     */
    FSC_BOOL DP_EvaluateSinkCapability(struct Port* port, FSC_U32 mode_in);

    /*  Process special DisplayPort commands. */
    /*  Returns TRUE when the message isn't processed and FALSE otherwise */
    /**
     * @brief Dispatch a DisplayPort VDM or its response by command number.
     * @param[in,out] port Port whose DisplayPort mode state and partner configuration are
     *     serviced.
     * @param[in] arr_in Structured DisplayPort VDM words. Status and Configure payloads require a
     *     second word where used.
     * @return FALSE for recognized, consumed commands. TRUE when DisplayPort is disabled or the
     *     command is unrecognized.
     */
    FSC_BOOL DP_ProcessCommand(struct Port* port, FSC_U32* arr_in);

    /*  Internal helper functions */
    /*  Send status data to port partner */
    /**
     * @brief Respond to a DisplayPort Status Update with the local status VDO.
     * @param[in,out] port Port whose DisplayPort mode state and partner configuration are
     *     serviced.
     * @param svdmh_in Received DisplayPort Status request header to mirror in the reply.
     */
    void DP_SendPortStatus(struct Port* port, doDataObject_t svdmh_in);

    /*  Reply to a config request (to port partner) */
    /**
     * @brief Acknowledge or reject the partner's DisplayPort configuration request.
     * @param[in,out] port Port whose DisplayPort mode state and partner configuration are
     *     serviced.
     * @param svdmh_in Received DisplayPort Configure header to mirror in the reply.
     * @param success TRUE to send a Configure ACK or FALSE to send a NAK.
     */
    void DP_SendPortConfig(struct Port* port, doDataObject_t svdmh_in, FSC_BOOL success);
    /**
     * @brief Send a DisplayPort Attention carrying the current local status.
     * @param[in,out] port Port whose DisplayPort mode state and partner configuration are
     *     serviced.
     */
    void DP_SendAttention(struct Port* port);

    /**
     * @brief Set the connection role advertised in the DisplayPort Status VDO.
     * @param[in,out] port Port whose DisplayPort mode state and partner configuration are
     *     serviced.
     * @param conn New connection role bits to place in the local DisplayPort Status VDO.
     */
    void DP_SetPortMode(struct Port* port, DisplayPortMode_t conn);

    /*  Internal DP functionality to be customized per system */
    /**
     * @brief Handle the partner's DisplayPort status and configuration changes.
     * @param[in,out] port Port whose DisplayPort mode state and partner configuration are
     *     serviced.
     * @param stat Decoded DisplayPort Status VDO from the partner's Attention.
     */
    void     DP_ProcessPartnerAttention(struct Port* port, DisplayPortStatus_t stat);
    /**
     * @brief Apply the requested DisplayPort pin routing after the partner acknowledges it.
     * @param[in,out] port Port whose DisplayPort mode state and partner configuration are
     *     serviced.
     * @param success TRUE for a Configure ACK. The implementation then applies the pending setup
     *     when its partner status permits it.
     */
    void     DP_ProcessConfigResponse(struct Port* port, FSC_BOOL success);
    /**
     * @brief Validate a received DisplayPort configuration and request platform routing.
     * @param[in,out] port Port whose DisplayPort mode state and partner configuration are
     *     serviced.
     * @param config Decoded DisplayPort Configure VDO from the partner.
     * @return TRUE if the platform accepts the requested pin configuration.
     */
    FSC_BOOL DP_ProcessConfigRequest(struct Port* port, DisplayPortConfig_t config);
    /**
     * @brief Store the partner status and notify the platform.
     * @param[in,out] port Port whose DisplayPort mode state and partner configuration are
     *     serviced.
     * @param status Decoded partner Status VDO.
     * @param success TRUE when the status transaction succeeded and status may be applied.
     */
    void DP_UpdatePartnerStatus(struct Port* port, DisplayPortStatus_t status, FSC_BOOL success);

#endif /* __DISPLAYPORT_DP_H__ */

#ifdef __cplusplus
} // extern "C"
#endif

#endif // FSC_HAVE_DP
