/*******************************************************************************
 * @file third_party/fusb302/core/vdm/vdm_callbacks.h
 * @brief Declarations for the default FUSB302 VDM application callbacks.
 *
 * @details Install or reuse these handlers to answer identity and capability
 * discovery using the configured product and port settings. The callbacks
 * also consume peer results and maintain core mode and cable state.
 * Application adapters can override a handler for their SVID and delegate
 * other requests to the default implementation.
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
/*
 * Using this file to emulate the callbacks that a real DPM would set up for the VDM block.
 * Setting default values etc in here too.
 */

#ifndef __DPM_EMULATION_H__
#define __DPM_EMULATION_H__

#include "PD_Types.h"
#include "platform.h"
#include "vdm_types.h"

#ifdef __cplusplus
extern "C"
{
#endif

#ifdef FSC_HAVE_VDM

    /**
     * @brief Build the default mode list for the requested SVID.
     * @param[in,out] port Port that owns the default VDM configuration and mode bookkeeping.
     * @param svid USB-IF Standard or Vendor ID from the Structured VDM header.
     * @return Configured Mode VDO list, or a result with nack set when mode discovery is
     *     unsupported.
     */
    ModesInfo vdmRequestModesInfo(Port_t* port, FSC_U16 svid);

    /**
     * @brief Build the default Discover Identity response from the VIF product data.
     * @param[in,out] port Port that owns the default VDM configuration and mode bookkeeping.
     * @return Identity response populated from product configuration.
     */
    Identity vdmRequestIdentityInfo(Port_t* port);
    /**
     * @brief Build the default Discover SVIDs response from the port mode settings.
     * @param[in,out] port Port that owns the default VDM configuration and mode bookkeeping.
     * @return Local SVID list or a result with nack set when SVID support is disabled.
     */
    SvidInfo vdmRequestSvidInfo(Port_t* port);
    /**
     * @brief Accept a supported default mode entry and update the mode state.
     * @param[in,out] port Port that owns the default VDM configuration and mode bookkeeping.
     * @param svid USB-IF Standard or Vendor ID from the Structured VDM header.
     * @param mode_index One-based Structured VDM mode position. Exit Mode also supports EXIT_ALL
     *     where implemented.
     * @return TRUE for permitted entry to the configured mode at position one. FALSE otherwise.
     */
    FSC_BOOL vdmModeEntryRequest(Port_t* port, FSC_U16 svid, FSC_U32 mode_index);
    /**
     * @brief Accept a matching mode exit and update the mode state.
     * @param[in,out] port Port that owns the default VDM configuration and mode bookkeeping.
     * @param svid USB-IF Standard or Vendor ID from the Structured VDM header.
     * @param mode_index One-based Structured VDM mode position. Exit Mode also supports EXIT_ALL
     *     where implemented.
     * @return TRUE when the active mode for the configured SVID at position one was cleared. FALSE
     *     otherwise.
     */
    FSC_BOOL vdmModeExitRequest(Port_t* port, FSC_U16 svid, FSC_U32 mode_index);
    /**
     * @brief Update default alternate mode bookkeeping after the Enter Mode response.
     * @param[in,out] port Port that owns the default VDM configuration and mode bookkeeping.
     * @param success TRUE when the associated command was acknowledged or completed successfully.
     * @param svid USB-IF Standard or Vendor ID from the Structured VDM header.
     * @param mode_index One-based Structured VDM mode position. Exit Mode also supports EXIT_ALL
     *     where implemented.
     * @return Always TRUE after updating the default bookkeeping. The input success flag
     *     determines whether mode_entered is set.
     */
    FSC_BOOL vdmEnterModeResult(Port_t* port, FSC_BOOL success, FSC_U16 svid, FSC_U32 mode_index);

    /**
     * @brief Update default alternate mode bookkeeping after the Exit Mode response.
     * @param[in,out] port Port that owns the default VDM configuration and mode bookkeeping.
     * @param success TRUE for an ACK. Default bookkeeping clears the entered state for either
     *     result.
     * @param svid USB-IF Standard or Vendor ID from the Structured VDM header.
     * @param mode_index One-based Structured VDM mode position. Exit Mode also supports EXIT_ALL
     *     where implemented.
     */
    void vdmExitModeResult(Port_t* port, FSC_BOOL success, FSC_U16 svid, FSC_U32 mode_index);
    /**
     * @brief Record the partner or cable attributes from the identity response.
     * @param[in,out] port Port that owns the default VDM configuration and mode bookkeeping.
     * @param success TRUE when the associated command was acknowledged or completed successfully.
     * @param sop USB PD packet address identifying the port partner or a cable plug.
     * @param id Decoded identity VDOs with flags for optional payload objects.
     */
    void vdmInformIdentity(Port_t* port, FSC_BOOL success, SopType sop, Identity id);
    /**
     * @brief Record SVIDs and select candidates for automatic discovery.
     * @param[in,out] port Port that owns the default VDM configuration and mode bookkeeping.
     * @param success TRUE when the associated command was acknowledged or completed successfully.
     * @param sop USB PD packet address identifying the port partner or a cable plug.
     * @param svid_info Decoded SVID list and valid element count returned by the partner.
     */
    void vdmInformSvids(Port_t* port, FSC_BOOL success, SopType sop, SvidInfo svid_info);
    /**
     * @brief Record the discovered mode and evaluate automatic entry.
     * @param[in,out] port Port that owns the default VDM configuration and mode bookkeeping.
     * @param success TRUE when the associated command was acknowledged or completed successfully.
     * @param sop USB PD packet address identifying the port partner or a cable plug.
     * @param modes_info Decoded SVID and its returned Mode VDO list in object-position order.
     */
    void vdmInformModes(Port_t* port, FSC_BOOL success, SopType sop, ModesInfo modes_info);
    /**
     * @brief Handle Attention for the default VDM application.
     * @param[in,out] port Port that owns the default VDM configuration and mode bookkeeping.
     * @param svid USB-IF Standard or Vendor ID from the Structured VDM header.
     * @param mode_index One-based Structured VDM mode position. Exit Mode also supports EXIT_ALL
     *     where implemented.
     */
    void vdmInformAttention(Port_t* port, FSC_U16 svid, FSC_U8 mode_index);
    /**
     * @brief Set the port's default SVID and Mode VDO.
     * @param[in,out] port Port that owns the default VDM configuration and mode bookkeeping.
     */
    void vdmInitDpm(Port_t* port);

#endif /* FSC_HAVE_VDM */
#ifdef __cplusplus
} // extern "C"
#endif
#endif /* __DPM_EMULATION_H__ */
