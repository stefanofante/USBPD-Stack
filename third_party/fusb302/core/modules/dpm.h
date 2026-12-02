/*******************************************************************************
 * @file third_party/fusb302/core/modules/dpm.h
 * @brief Power policy and negotiated-revision interface used by the FUSB302 core.
 *
 * @details Use DPM_Init() and DPM_AddPort() before policy runs, then store the DPM
 * handle in the port. The policy layer reads Source and Sink PDOs and
 * requests supply changes through these calls. Protocol and VDM code query
 * the revision for the particular SOP address. PDO array indices are
 * zero-based in this API even though RDO object positions start at one.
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
#ifndef MODULES_DPM_H_
#define MODULES_DPM_H_

#include "platform.h"
#include "PD_Types.h"
#include "TypeC_Types.h"
#include "vdm_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/*****************************************************************************
 * Forward declarations
 *****************************************************************************/
typedef struct devicePolicy_t DevicePolicy_t;
typedef DevicePolicy_t* DevicePolicyPtr_t;

typedef struct Port Port_t;

/**
 * Configuration structure for port. Port looks at the structure to decide
 * policy settings. This is shared variables by both Port and DPM.
 */
typedef struct
{
    USBTypeCPort    PortType;                  /* Snk/Src/DRP */
    FSC_BOOL        SrcPreferred;              /* Source preferred (DRP) */
    FSC_BOOL        SnkPreferred;              /* Sink preferred (DRP) */
    FSC_BOOL        SinkGotoMinCompatible;     /* Sink GotoMin supported. */
    FSC_BOOL        SinkUSBSuspendOperation;   /* USB suspend capable */
    FSC_BOOL        SinkUSBCommCapable;        /* USB communications capable */
    FSC_U32         SinkRequestMaxVoltage;     /* Sink Maximum voltage */
    FSC_U32         SinkRequestMaxPower;       /* Sink Maximum power */
    FSC_U32         SinkRequestOpPower;        /* Sink Operating power */
    FSC_BOOL        audioAccSupport;           /* Audio Acc support */
    FSC_BOOL        poweredAccSupport;         /* Powered Acc support */
    FSC_BOOL        reqDRSwapToDfpAsSink;      /* Request DR swap as sink */
    FSC_BOOL        reqDRSwapToUfpAsSrc;       /* Request DR swap as source */
    FSC_BOOL        reqVconnSwapToOnAsSink;    /* Request Vconn swap */
    FSC_BOOL        reqVconnSwapToOffAsSrc;    /* Request Vconn swap */
    FSC_BOOL        reqPRSwapAsSrc;            /* Request PR swap as source */
    FSC_BOOL        reqPRSwapAsSnk;            /* Request PR swap as sink*/
    USBTypeCCurrent RpVal;                     /* Pull up value to use */
    FSC_U8          PdRevPreferred;           /* PD Rev to use */
} PortConfig_t;

/**
 * @brief Initializes the DPM object pointer
 * @param[out] dpm Receives the singleton policy manager after its state and port count are reset.
 */
void DPM_Init(DevicePolicyPtr_t *dpm);

/**
 * @brief Adds port to the list of ports managed by dpm
 * @param[in,out] dpm Policy manager with a free slot in its NUM_PORTS table.
 * @param[in] port Port kept by pointer for the lifetime of the registration.
 * @return True when a free slot accepted the port.
 */
FSC_BOOL DPM_AddPort(DevicePolicyPtr_t dpm, Port_t *port);

/**
 * @brief Get source cap header for the port object.
 * @param[in] dpm Device policy context supplied by the caller. The current implementation uses
 *     per-port data.
 * @param[in] port Port owning the requested power capabilities or revision state.
 * @return Pointer to the stored local Source_Capabilities header. Its object count describes the
 *     local Source PDO array.
 */
sopMainHeader_t* DPM_GetSourceCapHeader(DevicePolicyPtr_t dpm, Port_t *port);

/**
 * @brief Get sink cap header for the port object
 * @param[in] dpm Device policy context supplied by the caller. The current implementation uses
 *     per-port data.
 * @param[in] port Port owning the requested power capabilities or revision state.
 * @return Pointer to the stored local Sink_Capabilities header. Its object count describes the
 *     local Sink PDO array.
 */
sopMainHeader_t* DPM_GetSinkCapHeader(DevicePolicyPtr_t dpm, Port_t *port);

/**
 * @brief Get the source cap for the port object
 * @param[in] dpm Device policy context supplied by the caller. The current implementation uses
 *     per-port data.
 * @param[in] port Port owning the requested power capabilities or revision state.
 * @return Pointer to the first local Source PDO owned by port.
 */
doDataObject_t* DPM_GetSourceCap(DevicePolicyPtr_t dpm, Port_t *port);

/**
 * @brief Get sink cap for the port object
 * @param[in] dpm Device policy context supplied by the caller. The current implementation uses
 *     per-port data.
 * @param[in] port Port owning the requested power capabilities or revision state.
 * @return Pointer to the first local Sink PDO owned by port.
 */
doDataObject_t* DPM_GetSinkCap(DevicePolicyPtr_t dpm, Port_t *port);

/**
 * @brief Called by the usb PD/TypeC core to ask device policy to transition to the capability
 * advertised specified by port and index.
 * @param[in] dpm Device policy context supplied by the caller. The current implementation uses
 *     per-port data.
 * @param[in] port Source port holding the received Request object and advertised PDOs.
 * @param index Zero-based local Source PDO index previously validated by policy.
 * @return TRUE after issuing the applicable platform calls. Hardware readiness is checked
 *     separately.
 */
FSC_BOOL DPM_TransitionSource(DevicePolicyPtr_t dpm,
                              Port_t *port, FSC_U8 index);

/**
 * @brief Check VBUS against the voltage range for a requested Source PDO.
 * @param[in] dpm Device policy context supplied by the caller. The current implementation uses
 *     per-port data.
 * @param[in,out] port Source port with current power contract and a VBUS measurement path.
 * @param index Zero-based local Source PDO index previously validated by policy.
 * @return TRUE when the measured VBUS is within the allowed fixed or PPS request window.
 */
FSC_BOOL DPM_IsSourceCapEnabled(DevicePolicyPtr_t dpm,
                                Port_t *port, FSC_U8 index);

/**
 * @brief Returns appropriate spec revision value per SOP*.
 * @param[in] port Port owning the requested power capabilities or revision state.
 * @param sop USB PD packet address identifying the port partner or a cable plug.
 * @return Negotiated SOP or cable PD revision. Other SOP addresses fall back to PD 2.0.
 */
SpecRev DPM_SpecRev(Port_t *port, SopType sop);

/**
 * @brief Sets appropriate spec revision value per SOP* and adjusts for compatibility.
 * @param[in] port Port owning the requested power capabilities or revision state.
 * @param sop USB PD packet address identifying the port partner or a cable plug.
 * @param rev Revision reported by the peer. Values outside the supported enum are capped before
 *     applying compatibility limits.
 */
void DPM_SetSpecRev(Port_t *port, SopType sop, SpecRev rev);

#ifdef FSC_HAVE_VDM
/**
 * @brief Returns appropriate SVDM revision value per SOP*.
 * @param[in] port Port owning the requested power capabilities or revision state.
 * @param sop USB PD packet address identifying the port partner or a cable plug.
 * @return V1P0 for PD 2.0 or V2P0 for the PD 3.x header format. The VDM layer tracks minor
 *     versions separately.
 */
SvdmVersion DPM_SVdmVer(Port_t *port, SopType sop);
#endif /* FSC_HAVE_VDM */

/**
 * @brief Returns appropriate number of retries (based on spec rev) per SOP*.
 * @param[in] port Port owning the requested power capabilities or revision state.
 * @param sop USB PD packet address identifying the port partner or a cable plug.
 * @return Two retries for PD 3.0 or three for the other supported revision.
 */
FSC_U8 DPM_Retries(Port_t *port, SopType sop);

#ifdef __cplusplus
} // extern "C"
#endif

#endif /* MODULES_DPM_H_ */
