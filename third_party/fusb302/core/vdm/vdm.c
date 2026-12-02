/*******************************************************************************
 * @file third_party/fusb302/core/vdm/vdm.c
 * @brief Structured VDM codec, dispatch and transaction state for FUSB302 USB PD.
 *
 * @details The module builds discovery and mode requests, validates incoming words
 * against SOP and the pending command, and tracks SVDM revisions per
 * address. It supplies the payload-bearing Enter Mode and Attention paths that carry
 * an additional VDO. The Policy Engine handles wire transmit, timeout
 * servicing and the return to Ready.
 *
 * Call queue functions from a permitted policy state and interpret success
 * as acceptance for transmission. Response and transmit-complete callbacks
 * deliver the resulting transaction outcome.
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
#include "vdm.h"
#include "platform.h"
#include "PDPolicy.h"
#include "PD_Types.h"
#include "vdm_types.h"
#include "bitfield_translators.h"
#include "fsc_vdm_defs.h"

#ifdef FSC_HAVE_VDM

#ifdef FSC_HAVE_DP
#include "DisplayPort/dp.h"
#endif /* FSC_HAVE_DP */

/**
 * @brief Identify modes using the DP Status and Configure message format.
 * @param svid Standard or vendor identifier carried by the Structured VDM.
 * @return TRUE for VESA DisplayPort or NVIDIA VirtualLink.
 */
static FSC_BOOL isDpStyleSvid(FSC_U16 svid)
{
    return svid == DP_SID || svid == VLINK_SID;
}

/**
 * @brief Check whether the bound policy owns an alternate-mode SVID.
 * @param port Port owning the application callbacks.
 * @param svid Standard or vendor identifier from the message.
 * @return TRUE when the application owns the transaction.
 */
static FSC_BOOL isManagedSvid(Port_t *port, FSC_U16 svid)
{
    return port->vdmm.managed_mode && port->vdmm.managed_mode(port, svid);
}

/**
 * @brief Check an application's requirement for SOP and SVDM 2.1 mode messages.
 * @param port PD port owning the application callbacks.
 * @param svid Standard or vendor identifier carried by this VDM.
 * @return TRUE if the application requires the strict version and payload format.
 */
static FSC_BOOL needsSvdm21(Port_t *port, FSC_U16 svid)
{
    return port->vdmm.required_svdm21 && port->vdmm.required_svdm21(port, svid);
}

enum { SVDM_1_0 = 1, SVDM_2_1 = (V2P0 << 2) + 2 };

/**
 * @brief Combine the major and minor Structured VDM fields into a comparable version.
 * @param header Structured VDM header with the on-wire major and minor fields.
 * @return Comparable internal code formed from the major and minor fields.
 */
static FSC_U8 wireVdmVersion(doDataObject_t header)
{
    return (header.SVDM.Version << 2) + header.SVDM.VersionMinor + 1;
}

/**
 * @brief Return the current Structured VDM version for a port-partner or cable address.
 * @param[in,out] port Port holding the VDM transmit slot, negotiated version and callbacks.
 * @param sop USB PD packet address identifying the port partner or a cable plug.
 * @return VDM 1.0 at PD 2.0, otherwise the learned common version or the local 2.1 maximum.
 */
static FSC_U8 portVdmVersion(Port_t *port, SopType sop)
{
    if (DPM_SVdmVer(port, sop) != V2P0)
        return SVDM_1_0;

    if (sop <= SOP_TYPE_SOP2 && port->svdm_common_versions[sop])
        return port->svdm_common_versions[sop];
    return SVDM_2_1;
}

/*
 * Check whether the selected SOP address can use Structured VDM 2.1.
 * port — Port with per-SOP negotiated PD revision and Structured VDM version.
 * sop — USB PD packet address identifying the port partner or a cable plug.
 * Result — TRUE when the selected address can use Structured VDM 2.1.
 */
FSC_BOOL supportsSvdm21(Port_t *port, SopType sop)
{
    return portVdmVersion(port, sop) == SVDM_2_1;
}

/*
 * Clear learned partner and cable Structured VDM version limits.
 * port — Port holding the VDM transmit slot, negotiated version and callbacks.
 */
void resetVdmVersions(Port_t *port)
{
    port->svdm_common_versions[SOP_TYPE_SOP] = 0;
    port->svdm_common_versions[SOP_TYPE_SOP1] = 0;
    port->svdm_common_versions[SOP_TYPE_SOP2] = 0;
}

/**
 * @brief Put the selected Structured VDM version into an outgoing request header.
 * @param[in,out] port Port holding the VDM transmit slot, negotiated version and callbacks.
 * @param sop USB PD packet address identifying the port partner or a cable plug.
 * @param[in,out] header Outgoing header whose Structured VDM major and minor bits are written.
 */
static void setVdmVersion(Port_t *port, SopType sop, doDataObject_t *header)
{
    FSC_U8 version = portVdmVersion(port, sop) - 1;
    header->SVDM.Version = version >> 2;
    header->SVDM.VersionMinor = version & 3;
}

/**
 * @brief Limit the outgoing response header to the supported request version.
 * @param[in,out] port Port holding the VDM transmit slot, negotiated version and callbacks.
 * @param sop USB PD packet address identifying the port partner or a cable plug.
 * @param request Received header limiting the response's version.
 * @param[in,out] response Outgoing Structured VDM header whose version bits are written.
 */
static void setVdmResponseVersion(Port_t *port, SopType sop, doDataObject_t request,
                                  doDataObject_t *response)
{
    setVdmVersion(port, sop, response);
    if (wireVdmVersion(request) < wireVdmVersion(*response))
    {
        response->SVDM.Version = request.SVDM.Version;
        response->SVDM.VersionMinor = request.SVDM.VersionMinor;
    }
}

/**
 * @brief Record the peer's Structured VDM version for subsequent requests.
 * @param[in,out] port Port holding the VDM transmit slot, negotiated version and callbacks.
 * @param sop USB PD packet address identifying the port partner or a cable plug.
 * @param peer Incoming Structured VDM header used to learn the common version for sop.
 */
static void rememberVdmVersion(Port_t *port, SopType sop, doDataObject_t peer)
{
    if (sop <= SOP_TYPE_SOP2 && wireVdmVersion(peer) < portVdmVersion(port, sop))
        port->svdm_common_versions[sop] = wireVdmVersion(peer);
}

/*
 * Initialize the VDM Manager (no definition/configuration object necessary).
 * returns 0 on success.
 * */
/*
 * Reset VDM discovery, timeout and mode-entry bookkeeping.
 * port — Port holding the VDM transmit slot, negotiated version and callbacks.
 * Result — Zero after resetting the local VDM state.
 */
FSC_S32 initializeVdm(Port_t *port)
{
    resetVdmVersions(port);
    port->vdm_timeout = FALSE;
    port->vdm_expectingresponse = FALSE;
    port->AutoModeEntryEnabled = FALSE;

#ifdef FSC_HAVE_DP
    DP_Initialize(port);
#endif /* FSC_HAVE_DP */

    return 0;
}

/* call this routine to issue Discover Identity commands
 * Discover Identity only valid for SOP/SOP'
 * returns 0 if successful
 * returns >0 if not SOP or SOP', or if Policy State is wrong
 */
/*
 * Queue Discover Identity to the partner or the cable plug at an allowed policy state.
 * port — Port holding the VDM transmit slot, negotiated version and callbacks.
 * sop — USB PD packet address identifying the port partner or a cable plug.
 * Result — 0 when queued. 1 when the target or state is ineligible or the cable identity retry
 *     budget is exhausted.
 */
FSC_S32 requestDiscoverIdentity(Port_t *port, SopType sop)
{
    doDataObject_t __vdmh = { 0 };
    FSC_U32 __length = 1;
    FSC_U32 __arr[__length ];
    PolicyState_t __n_pe;
    if (sop == SOP_TYPE_SOP1 &&
        (port->cable_identity_good_crc ||
         port->discoverIdCounter + DPM_Retries(port, sop) + 1 > nDiscoverIdentityCount))
        return 1;

    FSC_U32 i;
    for (i = 0; i < __length; i++)
    {
        __arr[i] = 0;
    }

    if ((port->PolicyState == peSinkReady)
            || (port->PolicyState == peSourceReady))
    {
        /* different states for port partner discovery vs cable discovery */
        port->originalPolicyState = port->PolicyState;
        if (sop == SOP_TYPE_SOP)
        {
            __n_pe = peDfpUfpVdmIdentityRequest;
        }
        else if (sop == SOP_TYPE_SOP1)
        {
            __n_pe = peDfpCblVdmIdentityRequest;
        }
        else
        {
            return 1;
        }

        /* PD SID to be used for Discover Identity command */
        __vdmh.SVDM.SVID = PD_SID;
        /* structured VDM Header */
        __vdmh.SVDM.VDMType = STRUCTURED_VDM;
        /* version 1.0 or 2.0 */
        setVdmVersion(port, sop, &__vdmh);
        /* does not matter for Discover Identity */
        __vdmh.SVDM.ObjPos = 0;
        /* we are initiating discovery */
        __vdmh.SVDM.CommandType = INITIATOR;
        /* discover identity command! */
        __vdmh.SVDM.Command = DISCOVER_IDENTITY;

        __arr[0] = __vdmh.object;
        sendVdmMessageWithTimeout(port, sop, __arr, __length, __n_pe);
    }
    /* allow cable discovery in special earlier states */
    else if ((sop == SOP_TYPE_SOP1) &&
              ((port->PolicyState == peSourceSendCaps)
              || (port->PolicyState == peSourceDiscovery)))
    {
        port->originalPolicyState = port->PolicyState;
        __n_pe = peSrcVdmIdentityRequest;
        /* PD SID to be used for Discover Identity command */
        __vdmh.SVDM.SVID = PD_SID;
        /* structured VDM Header */
        __vdmh.SVDM.VDMType = STRUCTURED_VDM;
        /* version 1.0 or 2.0 */
        setVdmVersion(port, sop, &__vdmh);
        /* does not matter for Discover Identity */
        __vdmh.SVDM.ObjPos = 0;
        /* we are initiating discovery */
        __vdmh.SVDM.CommandType = INITIATOR;
        /* discover identity command! */
        __vdmh.SVDM.Command = DISCOVER_IDENTITY;

        __arr[0] = __vdmh.object;

        sendVdmMessageWithTimeout(port, sop, __arr, __length, __n_pe);
    }
    else
    {
        return 1;
    }

    if (sop == SOP_TYPE_SOP1)
    {
        port->discoverIdCounter += DPM_Retries(port, sop) + 1;
        port->cable_identity_sent_at = platform_get_system_time();
    }
    return 0;
}

/* call this routine to issue Discover SVID commands
 * Discover SVIDs command valid with SOP*.
 */
/*
 * Queue a Discover SVIDs request to the selected SOP address.
 * port — Port holding the VDM transmit slot, negotiated version and callbacks.
 * sop — USB PD packet address identifying the port partner or a cable plug.
 * Result — 0 when a Discover SVIDs request is queued. 1 when the policy state cannot initiate it.
 */
FSC_S32 requestDiscoverSvids(Port_t *port, SopType sop)
{
    doDataObject_t __vdmh = { 0 };
    FSC_U32 __length = 1;
    FSC_U32 arr[__length ];
    PolicyState_t __n_pe;
    FSC_U32 i;
    for (i = 0; i < __length; i++)
    {
        arr[i] = 0;
    }

    if ((port->PolicyState != peSinkReady)
            && (port->PolicyState != peSourceReady))
    {
        return 1;
    }
    else
    {
        port->originalPolicyState = port->PolicyState;
        __n_pe = peDfpVdmSvidsRequest;

        /* PD SID to be used for Discover SVIDs command */
        __vdmh.SVDM.SVID = PD_SID;
        /* structured VDM Header */
        __vdmh.SVDM.VDMType = STRUCTURED_VDM;
        /* version 1.0 or 2.0 */
        setVdmVersion(port, sop, &__vdmh);
        /* does not matter for Discover SVIDs */
        __vdmh.SVDM.ObjPos = 0;
        /* we are initiating discovery */
        __vdmh.SVDM.CommandType = INITIATOR;
        /* Discover SVIDs command! */
        __vdmh.SVDM.Command = DISCOVER_SVIDS;

        arr[0] = __vdmh.object;

        sendVdmMessageWithTimeout(port, sop, arr, __length, __n_pe);
    }
    return 0;
}

/* call this routine to issue Discover Modes
 * Discover Modes command valid with SOP*.
 */
/*
 * Queue Discover Modes for the given SVID and SOP address.
 * port — Port holding the VDM transmit slot, negotiated version and callbacks.
 * sop — USB PD packet address identifying the port partner or a cable plug.
 * svid — USB-IF Standard or Vendor ID from the Structured VDM header.
 * Result — 0 when the Discover Modes request is queued. 1 when the policy state cannot initiate it.
 */
FSC_S32 requestDiscoverModes(Port_t *port, SopType sop, FSC_U16 svid)
{
    doDataObject_t __vdmh = { 0 };
    FSC_U32 __length = 1;
    FSC_U32 __arr[__length ];
    PolicyState_t __n_pe;
    FSC_U32 i;
    for (i = 0; i < __length; i++)
    {
        __arr[i] = 0;
    }

    if ((port->PolicyState != peSinkReady)
            && (port->PolicyState != peSourceReady))
    {
        return 1;
    }
    else
    {
        port->originalPolicyState = port->PolicyState;
        __n_pe = peDfpVdmModesRequest;

        /* Use the SVID that was discovered */
        __vdmh.SVDM.SVID = svid;
        /* structured VDM Header */
        __vdmh.SVDM.VDMType = STRUCTURED_VDM;
        /* version 1.0 or 2.0 */
        setVdmVersion(port, sop, &__vdmh);
        /* does not matter for Discover Modes */
        __vdmh.SVDM.ObjPos = 0;
        /* we are initiating discovery */
        __vdmh.SVDM.CommandType = INITIATOR;
        /* Discover MODES command! */
        __vdmh.SVDM.Command = DISCOVER_MODES;

        __arr[0] = __vdmh.object;

        sendVdmMessageWithTimeout(port, sop, __arr, __length, __n_pe);
    }
    return 0;
}

/**
 * @brief Build and queue an Attention VDM with an optional mode-specific object.
 * @param[in,out] port Port holding the VDM transmit slot, negotiated version and callbacks.
 * @param sop USB PD packet address identifying the port partner or a cable plug.
 * @param svid USB-IF Standard or Vendor ID from the Structured VDM header.
 * @param mode One-based object position identifying the active mode.
 * @param[in] vdo Optional pointer to one mode-specific word. Some modes require this object.
 * @return 0 when queued. 1 when the policy state, target or mode format prevents transmission.
 */
static FSC_S32 sendAttentionRequest(Port_t *port, SopType sop, FSC_U16 svid,
                                    FSC_U8 mode, const FSC_U32 *vdo)
{
    doDataObject_t header = { 0 };
    FSC_U32 objects[2];

    if (port->PolicyState != peSinkReady && port->PolicyState != peSourceReady)
        return 1;
    if (needsSvdm21(port, svid) && (!vdo || sop != SOP_TYPE_SOP ||
                            !supportsSvdm21(port, sop) ||
                            (!port->PolicyIsSource && port->PolicyHasContract &&
                             port->SinkCurrent != utcc3p0A)))
        return 1;

    header.SVDM.SVID = svid;
    header.SVDM.VDMType = STRUCTURED_VDM;
    setVdmVersion(port, sop, &header);
    header.SVDM.ObjPos = mode;
    header.SVDM.CommandType = INITIATOR;
    header.SVDM.Command = ATTENTION;
    objects[0] = header.object;
    if (vdo)
        objects[1] = *vdo;

    port->originalPolicyState = port->PolicyState;
    sendVdmMessage(port, sop, objects, vdo ? 2 : 1, port->PolicyState);
    return 0;
}

/*
 * Queue a mode Attention with only a Structured VDM header.
 * port — Port holding the VDM transmit slot, negotiated version and callbacks.
 * sop — USB PD packet address identifying the port partner or a cable plug.
 * svid — USB-IF Standard or Vendor ID from the Structured VDM header.
 * mode — One-based object position identifying the active mode.
 * Result — 0 when the header-only Attention is queued. 1 when transmission is refused.
 */
FSC_S32 requestSendAttention(Port_t *port, SopType sop, FSC_U16 svid, FSC_U8 mode)
{
    return sendAttentionRequest(port, sop, svid, mode, 0);
}

/*
 * Queue Attention with a configuration VDO after the header.
 * port — Port holding the VDM transmit slot, negotiated version and callbacks.
 * sop — USB PD packet address identifying the port partner or a cable plug.
 * svid — USB-IF Standard or Vendor ID from the Structured VDM header.
 * mode — One-based object position identifying the active mode.
 * vdo — Mode-specific Attention payload. Interpretation depends on the selected mode.
 * Result — 0 when Attention is queued. 1 when the state or mode wire requirements prevent it.
 */
FSC_S32 requestSendAttentionWithVdo(Port_t *port, SopType sop, FSC_U16 svid,
                                   FSC_U8 mode, FSC_U32 vdo)
{
    return sendAttentionRequest(port, sop, svid, mode, &vdo);
}

/*
 * Respond to Discover Identity or decode a matching identity response.
 * port — Port holding the VDM transmit slot, negotiated version and callbacks.
 * sop — USB PD packet address identifying the port partner or a cable plug.
 * arr_in — Received 32-bit VDM words in wire order, starting with the Structured VDM
 *     header.
 * length_in — Number of words in arr_in, including the header.
 * Result — 0 when handled, including NAK processing. -1 when the request uses the wrong SID.
 */
FSC_S32 processDiscoverIdentity(Port_t *port, SopType sop, FSC_U32* arr_in,
                                FSC_U32 length_in)
{
    doDataObject_t vdmh_in = { 0 };
    doDataObject_t vdmh_out = { 0 };

    IdHeader idh;
    CertStatVdo csvdo;
    Identity id = { 0 };
    ProductVdo pvdo;

    FSC_U32 arr[7] = { 0 };
    FSC_U32 length;
    FSC_BOOL result;

    vdmh_in.object = arr_in[0];

    /* Must NAK or not respond to Discover ID with wrong SVID */
    if (vdmh_in.SVDM.SVID != PD_SID) return -1;

    if (vdmh_in.SVDM.CommandType == INITIATOR)
    {
        port->originalPolicyState = port->PolicyState;
        if (sop == SOP_TYPE_SOP &&
            evalResponseToSopVdm(port, vdmh_in) == TRUE)
        {
                rememberVdmVersion(port, sop, vdmh_in);
                SetPEState(port, peUfpVdmGetIdentity);
                id = port->vdmm.req_id_info(port);
                SetPEState(port, peUfpVdmSendIdentity);
        }
        else if (sop == SOP_TYPE_SOP1 &&
                 evalResponseToCblVdm(port, vdmh_in) == TRUE)
        {
                SetPEState(port, peCblGetIdentity);
                id = port->vdmm.req_id_info(port);
                if (id.nack) {
                    SetPEState(port, peCblGetIdentityNak);
                }
                else {
                    SetPEState(port, peCblSendIdentity);
                }
        }
        else
        {
            /* Message not applicable or not a valid request */
            id.nack = TRUE;
        }

        /* always use PS_SID for Discover Identity, even on response */
        vdmh_out.SVDM.SVID = PD_SID;
        /* Discovery Identity is Structured */
        vdmh_out.SVDM.VDMType = STRUCTURED_VDM;
        /* version 1.0 or 2.0 */
        setVdmResponseVersion(port, sop, vdmh_in, &vdmh_out);
        /* doesn't matter for Discover Identity */
        vdmh_out.SVDM.ObjPos = 0;
        if (id.nack) {
            vdmh_out.SVDM.CommandType = RESPONDER_NAK;
        }
        else {
            vdmh_out.SVDM.CommandType = RESPONDER_ACK;
        }
        /* Reply with same command, Discover Identity */
        vdmh_out.SVDM.Command = DISCOVER_IDENTITY;
        arr[0] = vdmh_out.object;
        length = 1;

        if (id.nack == FALSE)
        {
            /* put capabilities into ID Header */
            idh = id.id_header;

            /* put test ID into Cert Stat VDO Object */
            csvdo = id.cert_stat_vdo;

            arr[1] = getBitsForIdHeader(idh);
            length++;
            arr[2] = getBitsForCertStatVdo(csvdo);
            length++;

            /* Product VDO should be sent for all */
            pvdo = id.product_vdo;
            arr[length] = getBitsForProductVdo(pvdo);
            length++;
            if (id.has_ufp_vdo && sop == SOP_TYPE_SOP &&
                DPM_SVdmVer(port, sop) == V2P0)
            {
                arr[length++] = id.ufp_vdo;
            }

            /* Cable VDO should be sent when we are a Passive Cable or Active Cable */
            if ((idh.product_type_ufp == PASSIVE_CABLE)
                    || (idh.product_type_ufp == ACTIVE_CABLE))
            {
                CableVdo cvdo_out;
                cvdo_out = id.cable_vdo;
                arr[length] = getBitsForCableVdo(cvdo_out);
                length++;
            }

            /* AMA VDO should be sent when we are an AMA! */
            if (idh.product_type_ufp == AMA)
            {
                AmaVdo amavdo_out;
                amavdo_out = id.ama_vdo;

                arr[length] = getBitsForAmaVdo(amavdo_out);
                length++;
            }
        }

        sendVdmMessage(port, sop, arr, length, port->originalPolicyState);
        return 0;
    }
    else
    {
        /* Incoming responses, ACKs, NAKs, BUSYs */
        if ((port->PolicyState == peDfpUfpVdmIdentityRequest)
                && (sop == SOP_TYPE_SOP))
        {
            if (vdmh_in.SVDM.CommandType == RESPONDER_ACK)
            {
                SetPEState(port, peDfpUfpVdmIdentityAcked);
            }
            else
            {
                SetPEState(port, peDfpUfpVdmIdentityNaked);
                port->AutoVdmState = AUTO_VDM_DONE;
            }
        }
        else if ((port->PolicyState == peDfpCblVdmIdentityRequest)
                && (sop == SOP_TYPE_SOP1))
        {
            if (vdmh_in.SVDM.CommandType == RESPONDER_ACK)
            {
                SetPEState(port, peDfpCblVdmIdentityAcked);
            }
            else
            {
                SetPEState(port, peDfpCblVdmIdentityNaked);
            }
        }
        else if ((port->PolicyState == peSrcVdmIdentityRequest)
                && (sop == SOP_TYPE_SOP1))
        {
            if (vdmh_in.SVDM.CommandType == RESPONDER_ACK)
            {
                SetPEState(port, peSrcVdmIdentityAcked);
            }
            else
            {
                SetPEState(port, peSrcVdmIdentityNaked);
            }
        }
        else
        {
            /* TODO: something weird happened. */
            return 0;
        }

        if (vdmh_in.SVDM.CommandType == RESPONDER_ACK && length_in >= 4)
        {
            result = TRUE;
            rememberVdmVersion(port, sop, vdmh_in);
            id.id_header = getIdHeader(arr_in[1]);
            id.cert_stat_vdo = getCertStatVdo(arr_in[2]);

            if ((id.id_header.product_type_ufp == HUB) ||
                (id.id_header.product_type_ufp == PERIPHERAL) ||
                (id.id_header.product_type_ufp == AMA))
            {
                id.has_product_vdo = TRUE;
                /* !!! assuming it is before AMA VDO */
                id.product_vdo = getProductVdo(arr_in[3]);
            }

            if (length_in >= 5 && sop == SOP_TYPE_SOP1 &&
                ((id.id_header.product_type_ufp == PASSIVE_CABLE) ||
                 (id.id_header.product_type_ufp == ACTIVE_CABLE)))
            {
                id.has_cable_vdo = TRUE;
                id.cable_vdo = getCableVdo(arr_in[4]);
                if (id.id_header.product_type_ufp == ACTIVE_CABLE && length_in >= 6 &&
                    vdmh_in.SVDM.Version == V2P0)
                {
                    id.has_active_cable_vdo2 = TRUE;
                    id.cable_is_optically_isolated = (arr_in[5] & (1u << 2)) != 0;
                }
                port->cblPresent = TRUE;
            }

            if (length_in >= 5 && id.id_header.product_type_ufp == AMA)
            {
                id.has_ama_vdo = TRUE;
                /* !!! assuming it is after Product VDO */
                id.ama_vdo = getAmaVdo(arr_in[4]);
            }
        }
        else
        {
            result = FALSE;
        }

        port->vdmm.inform_id(port, result, sop, id);
        port->vdm_expectingresponse = FALSE;
        SetPEState(port, port->originalPolicyState);
        TimerDisable(&port->VdmTimer);
        port->VdmTimerStarted = FALSE;
        return 0;
    }
}

/*
 * Respond to Discover SVIDs or decode a matching page of SVIDs.
 * port — Port holding the VDM transmit slot, negotiated version and callbacks.
 * sop — USB PD packet address identifying the port partner or a cable plug.
 * arr_in — Received 32-bit VDM words in wire order, starting with the Structured VDM
 *     header.
 * length_in — Number of words in arr_in, including the header.
 * Result — 0 when handled, -1 for the wrong SID, or 1 for an invalid page or response target.
 */
FSC_S32 processDiscoverSvids(Port_t *port, SopType sop, FSC_U32* arr_in,
                             FSC_U32 length_in)
{
    doDataObject_t vdmh_in = { 0 };
    doDataObject_t vdmh_out = { 0 };

    SvidInfo svid_info;

    FSC_U32 i;
    FSC_U16 top16;
    FSC_U16 bottom16;

    FSC_U32 arr[7] = { 0 };
    FSC_U32 length;

    vdmh_in.object = arr_in[0];

    /* Must NAK or not respond to Discover SVIDs with wrong SVID */
    if (vdmh_in.SVDM.SVID != PD_SID) return -1;

    if (vdmh_in.SVDM.CommandType == INITIATOR)
    {
        port->originalPolicyState = port->PolicyState;
        if (sop == SOP_TYPE_SOP &&
            evalResponseToSopVdm(port, vdmh_in) == TRUE)
        {
            /* assuming that the splitting of SVID info is done outside this block */
            svid_info = port->vdmm.req_svid_info(port);
            SetPEState(port, peUfpVdmGetSvids);
            SetPEState(port, peUfpVdmSendSvids);
        }
        else if (sop == SOP_TYPE_SOP1 &&
                 evalResponseToCblVdm(port, vdmh_in) == TRUE)
        {
            SetPEState(port, peCblGetSvids);
            svid_info = port->vdmm.req_svid_info(port);
            if (svid_info.nack) {
                SetPEState(port, peCblGetSvidsNak);
            }
            else {
                SetPEState(port, peCblSendSvids);
            }
        }
        else
        {
            /* Message not applicable or not a valid request */
            svid_info.nack = TRUE;
        }

        /* always use PS_SID for Discover SVIDs, even on response */
        vdmh_out.SVDM.SVID = PD_SID;
        /* Discovery SVIDs is Structured */
        vdmh_out.SVDM.VDMType = STRUCTURED_VDM;
        /* version 1.0 or 2.0 */
        setVdmResponseVersion(port, sop, vdmh_in, &vdmh_out);
        /* doesn't matter for Discover SVIDs */
        vdmh_out.SVDM.ObjPos = 0;
        if (svid_info.nack) {
            vdmh_out.SVDM.CommandType = RESPONDER_NAK;
        }
        else {
            vdmh_out.SVDM.CommandType = RESPONDER_ACK;
        }
        /* Reply with same command, Discover SVIDs */
        vdmh_out.SVDM.Command = DISCOVER_SVIDS;

        length = 0;
        arr[length] = vdmh_out.object;
        length++;

        if (svid_info.nack == FALSE)
        {
            FSC_U32 i;
            /* prevent segfaults */
            if (svid_info.num_svids > MAX_NUM_SVIDS)
            {
                SetPEState(port, port->originalPolicyState);
                return 1;
            }

            for (i = 0; i < svid_info.num_svids; i++)
            {
                /* check if i is even */
                if (!(i & 0x1))
                {
                    length++;

                    /* setup new word to send */
                    arr[length - 1] = 0;

                    /* if even, shift SVID up to the top 16 bits */
                    arr[length - 1] |= svid_info.svids[i];
                    arr[length - 1] <<= 16;
                }
                else
                {
                    /* if odd, fill out the bottom 16 bits */
                    arr[length - 1] |= svid_info.svids[i];
                }
            }
            /* An incomplete page ends with a zero SVID. An odd count already
             * has one in the lower half of its last object. */
            if (svid_info.num_svids < MAX_NUM_SVIDS && !(svid_info.num_svids & 1u))
            {
                arr[length++] = 0;
            }
        }

        sendVdmMessage(port, sop, arr, length, port->originalPolicyState);
        return 0;
    }
    else
    { /* Incoming responses, ACKs, NAKs, BUSYs */
        svid_info.num_svids = 0;

        if (port->PolicyState != peDfpVdmSvidsRequest)
        {
            return 1;
        }
        else if (vdmh_in.SVDM.CommandType == RESPONDER_ACK)
        {
            for (i = 1; i < length_in; i++)
            {
                top16 = (arr_in[i] >> 16) & 0x0000FFFF;
                bottom16 = (arr_in[i] >> 0) & 0x0000FFFF;

                /* if top 16 bits are 0, we're done getting SVIDs */
                if (top16 == 0x0000)
                {
                    break;
                }
                else
                {
                    svid_info.svids[2 * (i - 1)] = top16;
                    svid_info.num_svids += 1;
                }
                /* if bottom 16 bits are 0 we're done getting SVIDs */
                if (bottom16 == 0x0000)
                {
                    break;
                }
                else
                {
                    svid_info.svids[2 * (i - 1) + 1] = bottom16;
                    svid_info.num_svids += 1;
                }
            }
            SetPEState(port, peDfpVdmSvidsAcked);
        }
        else
        {
            SetPEState(port, peDfpVdmSvidsNaked);
        }

        port->vdmm.inform_svids(port, port->PolicyState == peDfpVdmSvidsAcked,
                                sop, svid_info);

        port->vdm_expectingresponse = FALSE;
        TimerDisable(&port->VdmTimer);
        port->VdmTimerStarted = FALSE;
        SetPEState(port, port->originalPolicyState);
        return 0;
    }

    return 0;
}

/*
 * Respond to Discover Modes or decode the returned Mode VDO list.
 * port — Port holding the VDM transmit slot, negotiated version and callbacks.
 * sop — USB PD packet address identifying the port partner or a cable plug.
 * arr_in — Received 32-bit VDM words in wire order, starting with the Structured VDM
 *     header.
 * length_in — Number of words in arr_in, including the header.
 * Result — 0 when handled, including NAK processing. 1 for a response on an unsupported SOP
 *     address.
 */
FSC_S32 processDiscoverModes(Port_t *port, SopType sop, FSC_U32* arr_in,
                             FSC_U32 length_in)
{
    doDataObject_t vdmh_in = { 0 };
    doDataObject_t vdmh_out = { 0 };

    ModesInfo modes_info = { 0 };

    FSC_U32 i;
    FSC_U32 arr[7] = { 0 };
    FSC_U32 length;

    vdmh_in.object = arr_in[0];
    if (vdmh_in.SVDM.CommandType == INITIATOR)
    {

        port->originalPolicyState = port->PolicyState;
        if (sop == SOP_TYPE_SOP &&
            evalResponseToSopVdm(port, vdmh_in) == TRUE)
        {
            modes_info = port->vdmm.req_modes_info(port, vdmh_in.SVDM.SVID);
            SetPEState(port, peUfpVdmGetModes);
            SetPEState(port, peUfpVdmSendModes);
        }
        else if (sop == SOP_TYPE_SOP1 &&
                 evalResponseToCblVdm(port, vdmh_in) == TRUE)
        {
            port->originalPolicyState = port->PolicyState;
            SetPEState(port, peCblGetModes);
            modes_info = port->vdmm.req_modes_info(port, vdmh_in.SVDM.SVID);
            if (modes_info.nack) {
                SetPEState(port, peCblGetModesNak);
            }
            else {
                SetPEState(port, peCblSendModes);
            }
        }
        else
        {
            /* Message not applicable or not a valid request */
            modes_info.nack = TRUE;
        }

        /* reply with SVID we're being asked about */
        vdmh_out.SVDM.SVID = vdmh_in.SVDM.SVID;
        /* Discovery Modes is Structured */
        vdmh_out.SVDM.VDMType = STRUCTURED_VDM;
        /* version 1.0 or 2.0 */
        setVdmResponseVersion(port, sop, vdmh_in, &vdmh_out);
        /* doesn't matter for Discover Modes */
        vdmh_out.SVDM.ObjPos = 0;
        if (modes_info.nack) {
            vdmh_out.SVDM.CommandType = RESPONDER_NAK;
        }
        else {
            vdmh_out.SVDM.CommandType = RESPONDER_ACK;
        }
        /* Reply with same command, Discover Modes */
        vdmh_out.SVDM.Command = DISCOVER_MODES;

        length = 0;
        arr[length] = vdmh_out.object;
        length++;

        if (modes_info.nack == FALSE)
        {
            FSC_U32 j;

            for (j = 0; j < modes_info.num_modes; j++)
            {
                arr[j + 1] = modes_info.modes[j];
                length++;
            }
        }

        sendVdmMessage(port, sop, arr, length, port->originalPolicyState);
        return 0;
    }
    else
    { /* Incoming responses, ACKs, NAKs, BUSYs */
        if (port->PolicyState != peDfpVdmModesRequest)
        {
            return 1;
        }
        else
        {
            if (vdmh_in.SVDM.CommandType == RESPONDER_ACK)
            {
                modes_info.svid = vdmh_in.SVDM.SVID;
                modes_info.num_modes = length_in - 1;

                for (i = 1; i < length_in; i++)
                {
                    modes_info.modes[i - 1] = arr_in[i];
                }
                SetPEState(port, peDfpVdmModesAcked);
            }
            else
            {
                SetPEState(port, peDfpVdmModesNaked);
            }

            port->vdmm.inform_modes(port,
                                    port->PolicyState == peDfpVdmModesAcked,
                                    sop, modes_info);
            port->vdm_expectingresponse = FALSE;
            TimerDisable(&port->VdmTimer);
            port->VdmTimerStarted = FALSE;
            SetPEState(port, port->originalPolicyState);
        }

        return 0;
    }
}

/*
 * Validate and process an Enter Mode request or match a response to the pending entry.
 * port — Port holding the VDM transmit slot, negotiated version and callbacks.
 * sop — USB PD packet address identifying the port partner or a cable plug.
 * arr_in — Received 32-bit VDM words in wire order, starting with the Structured VDM
 *     header.
 * length_in — Number of words in arr_in, including the header.
 * Result — 0 after handling the request or completion, including NAK and BUSY outcomes.
 */
FSC_S32 processEnterMode(Port_t *port, SopType sop, FSC_U32* arr_in,
                         FSC_U32 length_in)
{
    doDataObject_t svdmh_in = { 0 };
    doDataObject_t svdmh_out = { 0 };

    FSC_BOOL mode_entered = FALSE;
    FSC_U32 arr_out[7] = { 0 };
    FSC_U32 length_out;

    svdmh_in.object = arr_in[0];
    if (svdmh_in.SVDM.CommandType == INITIATOR)
    {
        port->originalPolicyState = port->PolicyState;
        if (sop == SOP_TYPE_SOP &&
            evalResponseToSopVdm(port, svdmh_in) == TRUE)
        {
            SetPEState(port, peUfpVdmEvaluateModeEntry);
            if (needsSvdm21(port, svdmh_in.SVDM.SVID) ||
                (length_in == 2 && isManagedSvid(port, svdmh_in.SVDM.SVID)))
            {
                if (length_in == 2 && port->vdmm.req_mode_entry_with_vdo)
                {
                    mode_entered = port->vdmm.req_mode_entry_with_vdo(
                        port, svdmh_in.SVDM.SVID, svdmh_in.SVDM.ObjPos, arr_in[1]);
                }
            }
            else
            {
                mode_entered = port->vdmm.req_mode_entry(port,
                    svdmh_in.SVDM.SVID, svdmh_in.SVDM.ObjPos);
            }
            /* if DPM says OK, respond with ACK */
            if (mode_entered) {
                SetPEState(port, peUfpVdmModeEntryAck);
            }
            else {
                SetPEState(port, peUfpVdmModeEntryNak);
            }
        }
        else if (sop == SOP_TYPE_SOP1 &&
                 evalResponseToCblVdm(port, svdmh_in) == TRUE)
        {
            SetPEState(port, peCblEvaluateModeEntry);
            mode_entered = port->vdmm.req_mode_entry(port,
                svdmh_in.SVDM.SVID, svdmh_in.SVDM.ObjPos);
            /* if DPM says OK, respond with ACK */
            if (mode_entered) {
                SetPEState(port, peCblModeEntryAck);
            }
            else {
                SetPEState(port, peCblModeEntryNak);
            }
        }
        else
        {
            mode_entered = FALSE;
        }

        /*
         * most of the message response will be the same
         * whether we entered the mode or not
         */
        /* reply with SVID we're being asked about */
        svdmh_out.SVDM.SVID = svdmh_in.SVDM.SVID;
        /* Enter Mode is Structured */
        svdmh_out.SVDM.VDMType = STRUCTURED_VDM;
        /* version 1.0 or 2.0 */
        setVdmResponseVersion(port, sop, svdmh_in, &svdmh_out);
        /* reflect the object position */
        svdmh_out.SVDM.ObjPos = svdmh_in.SVDM.ObjPos;
        /* Reply with same command, Enter Mode */
        svdmh_out.SVDM.Command = ENTER_MODE;

        svdmh_out.SVDM.CommandType = (mode_entered == TRUE) ?
                                       RESPONDER_ACK : RESPONDER_NAK;

        arr_out[0] = svdmh_out.object;
        length_out = 1;

        sendVdmMessage(port, sop, arr_out, length_out,
                       port->originalPolicyState);
        return 0;
    }
    else
    { /* Incoming responses, ACKs, NAKs, BUSYs */
        if (svdmh_in.SVDM.CommandType != RESPONDER_ACK)
        {
            SetPEState(port, peDfpVdmModeEntryNaked);
            port->vdmm.enter_mode_result(port, FALSE, svdmh_in.SVDM.SVID,
                                         svdmh_in.SVDM.ObjPos);
        }
        else
        {
            SetPEState(port, peDfpVdmModeEntryAcked);
            port->vdmm.enter_mode_result(port, TRUE, svdmh_in.SVDM.SVID,
                                         svdmh_in.SVDM.ObjPos);
        }
        SetPEState(port, port->originalPolicyState);
        port->vdm_expectingresponse = FALSE;
        TimerDisable(&port->VdmTimer);
        port->VdmTimerStarted = FALSE;
        return 0;
    }
}

/*
 * Validate and process an Exit Mode request or match a response to the pending exit.
 * port — Port holding the VDM transmit slot, negotiated version and callbacks.
 * sop — USB PD packet address identifying the port partner or a cable plug.
 * arr_in — Received 32-bit VDM words in wire order, starting with the Structured VDM
 *     header.
 * length_in — Number of words in arr_in, including the header.
 * Result — 0 after dispatching the exit request or completion, including negative outcomes.
 */
FSC_S32 processExitMode(Port_t *port, SopType sop, FSC_U32* arr_in,
                        FSC_U32 length_in)
{
    doDataObject_t vdmh_in = { 0 };
    doDataObject_t vdmh_out = { 0 };

    FSC_BOOL mode_exited = FALSE;
    FSC_U32 arr[7] = { 0 };
    FSC_U32 length;

    vdmh_in.object = arr_in[0];
    if (vdmh_in.SVDM.CommandType == INITIATOR)
    {
        port->originalPolicyState = port->PolicyState;
        if (sop == SOP_TYPE_SOP &&
            evalResponseToSopVdm(port, vdmh_in) == TRUE)
        {
            SetPEState(port, peUfpVdmModeExit);
            mode_exited = port->vdmm.req_mode_exit(port, vdmh_in.SVDM.SVID,
                                                     vdmh_in.SVDM.ObjPos);

            /* if DPM says OK, respond with ACK */
            if (mode_exited) {
                SetPEState(port, peUfpVdmModeExitAck);
            }
            else {
                SetPEState(port, peUfpVdmModeExitNak);
            }
        }
        else if (sop == SOP_TYPE_SOP1 &&
                evalResponseToCblVdm(port, vdmh_in))
        {
            SetPEState(port, peCblModeExit);
            mode_exited = port->vdmm.req_mode_exit(port, vdmh_in.SVDM.SVID,
                                                     vdmh_in.SVDM.ObjPos);

            /* if DPM says OK, respond with ACK */
            if (mode_exited) {
                SetPEState(port, peCblModeExitAck);
            }
            else {
                SetPEState(port, peCblModeExitNak);
            }
        }
        else
        {
            mode_exited = FALSE;
        }
        /*
         * most of the message response will be the same whether we
         * exited the mode or not
         */
        /* reply with SVID we're being asked about */
        vdmh_out.SVDM.SVID = vdmh_in.SVDM.SVID;
        /* Exit Mode is Structured */
        vdmh_out.SVDM.VDMType = STRUCTURED_VDM;
        /* version 1.0 or 2.0 */
        setVdmResponseVersion(port, sop, vdmh_in, &vdmh_out);
        /* reflect the object position */
        vdmh_out.SVDM.ObjPos = vdmh_in.SVDM.ObjPos;
        /* Reply with same command, Exit Mode */
        vdmh_out.SVDM.Command = EXIT_MODE;
        vdmh_out.SVDM.CommandType = (mode_exited == TRUE) ?
                                      RESPONDER_ACK : RESPONDER_NAK;
        arr[0] = vdmh_out.object;
        length = 1;

        sendVdmMessage(port, sop, arr, length, port->originalPolicyState);
        return 0;
    }
    else
    {
        if (vdmh_in.SVDM.CommandType == RESPONDER_BUSY)
        {
            port->vdmm.exit_mode_result(port, FALSE, vdmh_in.SVDM.SVID,
                                        vdmh_in.SVDM.ObjPos);
            if (port->originalPolicyState == peSourceReady)
            {
                SetPEState(port, peSourceHardReset);
            }
            else if (port->originalPolicyState == peSinkReady)
            {
                SetPEState(port, peSinkHardReset);
            }
            else
            {
                /* TODO: should never reach here, but you never know... */
            }
        }
        else if (vdmh_in.SVDM.CommandType == RESPONDER_NAK)
        {
            port->vdmm.exit_mode_result(port, FALSE, vdmh_in.SVDM.SVID,
                                        vdmh_in.SVDM.ObjPos);
            SetPEState(port, port->originalPolicyState);

            TimerDisable(&port->VdmTimer);
            port->VdmTimerStarted = FALSE;
        }
        else
        {
            SetPEState(port, peDfpVdmExitModeAcked);
            port->vdmm.exit_mode_result(port, TRUE, vdmh_in.SVDM.SVID,
                                        vdmh_in.SVDM.ObjPos);
            SetPEState(port, port->originalPolicyState);

            TimerDisable(&port->VdmTimer);
            port->VdmTimerStarted = FALSE;
        }
        port->vdm_expectingresponse = FALSE;
        return 0;
    }
}

/*
 * Validate Attention and dispatch the mode position and optional object.
 * port — Port holding the VDM transmit slot, negotiated version and callbacks.
 * sop — USB PD packet address identifying the port partner or a cable plug.
 * arr_in — Received 32-bit VDM words in wire order, starting with the Structured VDM
 *     header.
 * length_in — Number of words in arr_in, including the header.
 * Result — 0 when dispatched or ignored. 1 for an invalid application Attention header or object count.
 */
FSC_S32 processAttention(Port_t *port, SopType sop, FSC_U32* arr_in,
                         FSC_U32 length_in)
{
    doDataObject_t vdmh_in = { 0 };
    vdmh_in.object = arr_in[0];

    if (needsSvdm21(port, vdmh_in.SVDM.SVID))
    {
        if (sop != SOP_TYPE_SOP || length_in != 2 || port->vdm_expectingresponse ||
            vdmh_in.SVDM.CommandType != INITIATOR ||
            !port->vdmm.inform_attention_with_vdo)
        {
            return 1;
        }
        port->vdmm.inform_attention_with_vdo(port, vdmh_in.SVDM.SVID,
                                             vdmh_in.SVDM.ObjPos, arr_in[1]);
        return 0;
    }

    port->originalPolicyState = port->PolicyState;
    SetPEState(port, peDfpVdmAttentionRequest);
    SetPEState(port, port->originalPolicyState);

#ifdef FSC_HAVE_DP
    if (vdmh_in.SVDM.SVID == DP_SID) {
        DP_ProcessCommand(port, arr_in);
    }
    else
#endif /* FSC_HAVE_DP */
    {
        port->vdmm.inform_attention(port, vdmh_in.SVDM.SVID,
                                    vdmh_in.SVDM.ObjPos);
    }
    return 0;
}

/*
 * Route an SVID-specific VDM to the supported alternate mode handler.
 * port — Port holding the VDM transmit slot, negotiated version and callbacks.
 * sop — USB PD packet address identifying the port partner or a cable plug.
 * arr_in — Received 32-bit VDM words in wire order, starting with the Structured VDM
 *     header.
 * length_in — Number of words in arr_in, including the header.
 * Result — 0 after dispatching to an alternate mode handler or scheduling the default response.
 */
FSC_S32 processSvidSpecific(Port_t *port, SopType sop, FSC_U32* arr_in,
                            FSC_U32 length_in)
{
    doDataObject_t vdmh_out = { 0 };
    doDataObject_t vdmh_in = { 0 };
    FSC_U32 arr[7] = { 0 };
    FSC_U32 length;

    vdmh_in.object = arr_in[0];

#ifdef FSC_HAVE_DP
    if (vdmh_in.SVDM.SVID == DP_SID)
    {
        if (!DP_ProcessCommand(port, arr_in))
        {
            return 0; /* DP code will send response, so return */
        }
    }
#endif /* FSC_HAVE_DP */

    /* in this case the command is unrecognized. Reply with a NAK. */
    /* reply with SVID we received */
    vdmh_out.SVDM.SVID = vdmh_in.SVDM.SVID;
    /* All are structured in this switch-case */
    vdmh_out.SVDM.VDMType = STRUCTURED_VDM;
    /* version 1.0 or 2.0 */
    setVdmResponseVersion(port, sop, vdmh_in, &vdmh_out);
    /* value doesn't matter here */
    vdmh_out.SVDM.ObjPos = 0;
    /* Command unrecognized, so NAK */
    vdmh_out.SVDM.CommandType = RESPONDER_NAK;
    /* Reply with same command */
    vdmh_out.SVDM.Command = vdmh_in.SVDM.Command;

    arr[0] = vdmh_out.object;
    length = 1;

    sendVdmMessage(port, sop, arr, length, port->originalPolicyState);
    return 0;
}

/*
 * Determine message applicability or whether to a response is required
 * port — Port holding the VDM transmit slot, negotiated version and callbacks.
 * vdm_hdr — Received Structured VDM header, including the command under evaluation.
 * Result — TRUE when the current policy permits a response to this SOP request.
 */
FSC_BOOL evalResponseToSopVdm(Port_t *port, doDataObject_t vdm_hdr)
{
    FSC_BOOL response = TRUE;

    if (port->PolicyIsDFP == TRUE && !Responds_To_Discov_SOP_DFP) {
        response = FALSE;
    }
    else if (port->PolicyIsDFP == FALSE && !Responds_To_Discov_SOP_UFP) {
        response = FALSE;
    }
    else if (DPM_SpecRev(port, SOP_TYPE_SOP) < USBPDSPECREV3p0 &&
             port->PolicyIsDFP == TRUE) {
        /* See message applicability */
        response = FALSE;
    }
    else if (!(port->PolicyState == peSourceReady ||
               port->PolicyState == peSinkReady)) {
        /* Neither sink ready or source ready state */
        response = FALSE;
    }
    return response;
}

/*
 * Determine message applicability or whether to a response is required
 * port — Port holding the VDM transmit slot, negotiated version and callbacks.
 * vdm_hdr — Received Structured VDM header supplied by the caller.
 * Result — Current cable-response permission. This implementation always returns FALSE.
 */
FSC_BOOL evalResponseToCblVdm(Port_t *port, doDataObject_t vdm_hdr)
{
    FSC_BOOL response = TRUE;
    if (port->PolicyState != peCblReady) {
        response = FALSE;
    }
    return response;
}

/**
 * Determine message applicability or whether to a response is required
 */


/**
 * @brief Validate and deliver a port-specific DisplayPort SVID command.
 * @param[in,out] port Port owning the receive and pending transmit state.
 * @param sop Address on which the message arrived. DisplayPort uses SOP only.
 * @param header Incoming DisplayPort Structured VDM header.
 * @param[in] words Received VDM words including the header at position zero.
 * @param length Number of received words.
 * @return Zero for a delivered command or nonzero for invalid framing or correlation.
 */
static FSC_S32 processDisplayPortVdm(Port_t *port, SopType sop, doDataObject_t header,
                                    const FSC_U32 *words, FSC_U32 length)
{
    const FSC_U8 command = header.SVDM.Command;
    const FSC_U8 type = header.SVDM.CommandType;

    if (sop != SOP_TYPE_SOP || header.SVDM.ObjPos == 0 || header.SVDM.ObjPos >= EXIT_ALL)
        return 1;

    if (type == INITIATOR)
    {
        if (length != 2 || (command != ATTENTION &&
            (port->vdm_expectingresponse || port->sendingVdmData ||
             !evalResponseToSopVdm(port, header))))
            return 1;
    }
    else
    {
        const doDataObject_t sent = port->vdm_msg_obj[0];
        const FSC_U32 expected = command == DP_ALT_STATUS && type == RESPONDER_ACK ? 2 : 1;
        if (command == ATTENTION || !port->vdm_expectingresponse ||
            port->VdmMsgTxSop != sop || sent.SVDM.ObjPos != header.SVDM.ObjPos ||
            sent.SVDM.SVID != header.SVDM.SVID || sent.SVDM.Command != command || length != expected)
            return 1;

        /* Restore Ready before handing completion to the application. */
        port->vdm_expectingresponse = FALSE;
        port->VdmTimerStarted = FALSE;
        TimerDisable(&port->VdmTimer);
        SetPEState(port, port->originalPolicyState);
    }

    port->vdmm.displayport_vdm(port, header.object, length == 2 ? words[1] : 0, FALSE);
    return 0;
}

/* returns 0 on success, 1+ otherwise */
/*
 * Validate a received VDM and dispatch its command and SOP address.
 * port — Port holding the VDM transmit slot, negotiated version and callbacks.
 * sop — USB PD packet address identifying the port partner or a cable plug.
 * arr_in — Received 32-bit VDM words in wire order, starting with the Structured VDM
 *     header.
 * length_in — Number of words in arr_in, including the header.
 * Result — Handler status, normally 0 for handled. Returns 1 for malformed or unmatched
 *     transactions and propagates command-specific errors.
 */
FSC_S32 processVdmMessage(Port_t *port, SopType sop, FSC_U32* arr_in,
                          FSC_U32 length_in)
{
    FSC_S32 result = 0;
    doDataObject_t vdmh_in = { 0 };

    if (length_in == 0 || length_in > 7)
        return 1;
    vdmh_in.object = arr_in[0];

    if (vdmh_in.SVDM.VDMType == STRUCTURED_VDM)
    {
        doDataObject_t sent = port->vdm_msg_obj[0];
        const FSC_BOOL response = vdmh_in.SVDM.CommandType != INITIATOR;
        const FSC_BOOL identity = vdmh_in.SVDM.Command == DISCOVER_IDENTITY &&
                                  vdmh_in.SVDM.SVID == PD_SID;
        const FSC_BOOL strictMode = needsSvdm21(port, vdmh_in.SVDM.SVID);

        if ((vdmh_in.SVDM.Version == V1P0 && vdmh_in.SVDM.VersionMinor != 0) ||
            (response && port->vdm_expectingresponse &&
             (sop != port->VdmMsgTxSop || sent.SVDM.SVID != vdmh_in.SVDM.SVID ||
              sent.SVDM.Command != vdmh_in.SVDM.Command)))
            return 1;

        /* Discover Identity can establish the common SVDM version before later commands. */
        if (identity && response && port->vdm_expectingresponse &&
            (sop == SOP_TYPE_SOP1 || sop == SOP_TYPE_SOP2))
            DPM_SetSpecRev(port, sop, port->PolicyRxHeader.SpecRevision);

        if (response && wireVdmVersion(vdmh_in) > portVdmVersion(port, sop))
            return 1;
        if (strictMode)
        {
            if (sop != SOP_TYPE_SOP || !supportsSvdm21(port, sop) ||
                wireVdmVersion(vdmh_in) != SVDM_2_1)
                return 1;
            if (vdmh_in.SVDM.CommandType == INITIATOR &&
                (port->vdm_expectingresponse ||
                 ((vdmh_in.SVDM.Command == DISCOVER_MODES ||
                   vdmh_in.SVDM.Command == EXIT_MODE) && length_in != 1)))
                return 1;
        }
        const FSC_BOOL displayport = isDpStyleSvid(vdmh_in.SVDM.SVID) &&
                                     port->vdmm.displayport_vdm;
        if (displayport)
        {
            const FSC_U8 command = vdmh_in.SVDM.Command;
            if (command == DP_ALT_STATUS || command == DP_ALT_CONFIGURE || command == ATTENTION)
                return processDisplayPortVdm(port, sop, vdmh_in, arr_in, length_in);
            if (sop != SOP_TYPE_SOP ||
                ((command == ENTER_MODE || command == EXIT_MODE) &&
                 (length_in != 1 || (!response &&
                  (port->vdm_expectingresponse || port->sendingVdmData)))))
                return 1;
        }

        const FSC_BOOL managed = isManagedSvid(port, vdmh_in.SVDM.SVID);
        const FSC_U8 modeCommand = vdmh_in.SVDM.Command;
        if (managed && !response && (modeCommand == ENTER_MODE || modeCommand == EXIT_MODE) &&
            (port->vdm_expectingresponse || port->sendingVdmData ||
             (modeCommand == ENTER_MODE ? length_in > 2 : length_in != 1)))
            return 1;

        /* An application owns the transaction for the requested SVID and object position. */
        if (response && (strictMode || displayport || managed ||
            (port->vdm_expectingresponse && (needsSvdm21(port, sent.SVDM.SVID) ||
                                            isManagedSvid(port, sent.SVDM.SVID)))))
        {
            if (!port->vdm_expectingresponse || sop != port->VdmMsgTxSop ||
                sent.SVDM.SVID != vdmh_in.SVDM.SVID ||
                sent.SVDM.Command != modeCommand ||
                sent.SVDM.ObjPos != vdmh_in.SVDM.ObjPos ||
                ((modeCommand == ENTER_MODE || modeCommand == EXIT_MODE) && length_in != 1))
                return 1;
        }

        if (vdmh_in.SVDM.CommandType != INITIATOR)
        {
            if (strictMode && vdmh_in.SVDM.Command == EXIT_MODE &&
                vdmh_in.SVDM.CommandType == RESPONDER_BUSY)
                return 1;
            port->vdm_response_type = (CmdType)vdmh_in.SVDM.CommandType;
        }

        // different actions for different commands
        switch (vdmh_in.SVDM.Command)
        {
        case DISCOVER_IDENTITY:
            result = processDiscoverIdentity(port, sop, arr_in, length_in);
            break;
        case DISCOVER_SVIDS:
            result = processDiscoverSvids(port, sop, arr_in, length_in);
            break;
        case DISCOVER_MODES:
            result = processDiscoverModes(port, sop, arr_in, length_in);
            break;
        case ENTER_MODE:
            result = processEnterMode(port, sop, arr_in, length_in);
            break;
        case EXIT_MODE:
            result = processExitMode(port, sop, arr_in, length_in);
            break;
        case ATTENTION:
            result = processAttention(port, sop, arr_in, length_in);
            break;
        default:
            // SVID-Specific commands go here
            result = processSvidSpecific(port, sop, arr_in, length_in);
            break;
        }

        return result;
    }
    else
    {
        /* TODO: Unstructured messages */
        /* Unstructured VDM's not supported at this time */
        if (DPM_SpecRev(port, sop) == USBPDSPECREV3p0)
        {
            /* Not supported in PD3.0, ignored in PD2.0 */
            SetPEState(port, peNotSupported);
        }
        return 1;
    }
}

/*
 * Use the shared transmit slot and negotiated SOP header version for DP commands.
 * Status and Configure use the existing policy response timers.
 */
FSC_S32 requestDisplayPortVdm(Port_t *port, FSC_U8 command, FSC_U8 mode, FSC_U32 vdo)
{
    return requestDisplayPortVdmForSvid(port, DP_SID, command, mode, vdo);
}

/* Both DP-style modes use the selected SVID on every transaction. */
FSC_S32 requestDisplayPortVdmForSvid(Port_t *port, FSC_U16 svid, FSC_U8 command,
                                    FSC_U8 mode, FSC_U32 vdo)
{
    doDataObject_t header = { 0 };
    FSC_U32 words[2];

    if (!isDpStyleSvid(svid) ||
        (port->PolicyState != peSourceReady && port->PolicyState != peSinkReady) ||
        port->sendingVdmData || port->vdm_expectingresponse || mode == 0 || mode >= EXIT_ALL ||
        (!port->PolicyIsSource && port->PolicyHasContract &&
         DPM_SpecRev(port, SOP_TYPE_SOP) >= USBPDSPECREV3p0 && port->SinkCurrent != utcc3p0A))
        return 1;

    if (command == ATTENTION)
        return requestSendAttentionWithVdo(port, SOP_TYPE_SOP, svid, mode, vdo);
    if (command != DP_ALT_STATUS && command != DP_ALT_CONFIGURE)
        return 1;

    header.SVDM.SVID = svid;
    header.SVDM.VDMType = STRUCTURED_VDM;
    header.SVDM.ObjPos = mode;
    header.SVDM.Command = command;
    setVdmVersion(port, SOP_TYPE_SOP, &header);
    words[0] = header.object;
    words[1] = vdo;
    port->originalPolicyState = port->PolicyState;
    sendVdmMessageWithTimeout(port, SOP_TYPE_SOP, words, 2,
        command == DP_ALT_STATUS ? peDpRequestStatus : peDpRequestConfig);
    return 0;
}

/* Mirror the request's SVID, command, object position and supported revision. */
FSC_S32 replyDisplayPortVdm(Port_t *port, FSC_U32 request, FSC_BOOL ack, FSC_U32 vdo)
{
    doDataObject_t header = { 0 };
    doDataObject_t response;
    FSC_U32 words[2];

    header.object = request;
    if (port->sendingVdmData || port->vdm_expectingresponse ||
        !isDpStyleSvid(header.SVDM.SVID) || header.SVDM.VDMType != STRUCTURED_VDM ||
        header.SVDM.CommandType != INITIATOR || header.SVDM.ObjPos == 0 ||
        header.SVDM.ObjPos == EXIT_ALL ||
        (header.SVDM.Command != DP_ALT_STATUS && header.SVDM.Command != DP_ALT_CONFIGURE))
        return 1;
    response = header;
    setVdmResponseVersion(port, SOP_TYPE_SOP, header, &response);
    response.SVDM.CommandType = ack ? RESPONDER_ACK : RESPONDER_NAK;
    words[0] = response.object;
    words[1] = vdo;
    port->originalPolicyState = port->PolicyState;
    sendVdmMessage(port, SOP_TYPE_SOP, words,
                   ack && header.SVDM.Command == DP_ALT_STATUS ? 2 : 1,
                   port->originalPolicyState);
    return 0;
}

/* call this function to enter a mode */
/**
 * @brief Build an Enter Mode VDM with the optional mode configuration object.
 * @param[in,out] port Port holding the VDM transmit slot, negotiated version and callbacks.
 * @param sop USB PD packet address identifying the port partner or a cable plug.
 * @param svid USB-IF Standard or Vendor ID from the Structured VDM header.
 * @param mode_index One-based Structured VDM mode position. Exit Mode also supports EXIT_ALL where
 *     implemented.
 * @param[in] vdo Optional pointer to the mode configuration word. Some modes require it.
 * @return 0 when queued. 1 when policy is unavailable or the target, revision or mode
 *     position is invalid.
 */
static FSC_S32 sendEnterModeRequest(Port_t *port, SopType sop, FSC_U16 svid,
                                     FSC_U32 mode_index, const FSC_U32 *vdo)
{
    doDataObject_t header = { 0 };
    FSC_U32 objects[2];

    if (port->PolicyState != peSinkReady && port->PolicyState != peSourceReady)
        return 1;
    if (needsSvdm21(port, svid) && (!vdo || sop != SOP_TYPE_SOP ||
                            !supportsSvdm21(port, sop) ||
                            mode_index < 1 || mode_index > NUM_VDM_MODES))
        return 1;

    header.SVDM.SVID = svid;
    header.SVDM.VDMType = STRUCTURED_VDM;
    setVdmVersion(port, sop, &header);
    header.SVDM.ObjPos = mode_index;
    header.SVDM.CommandType = INITIATOR;
    header.SVDM.Command = ENTER_MODE;
    objects[0] = header.object;
    if (vdo)
        objects[1] = *vdo;

    port->originalPolicyState = port->PolicyState;
    sendVdmMessageWithTimeout(port, sop, objects, vdo ? 2 : 1, peDfpVdmModeEntryRequest);
    return 0;
}

/*
 * Queue a general Enter Mode without an additional VDO.
 * port — Port holding the VDM transmit slot, negotiated version and callbacks.
 * sop — USB PD packet address identifying the port partner or a cable plug.
 * svid — USB-IF Standard or Vendor ID from the Structured VDM header.
 * mode_index — One-based Structured VDM mode position.
 * Result — 0 when the header-only request is queued. 1 if policy refuses it or the SVID requires a
 *     payload.
 */
FSC_S32 requestEnterMode(Port_t *port, SopType sop, FSC_U16 svid, FSC_U32 mode_index)
{
    return sendEnterModeRequest(port, sop, svid, mode_index, 0);
}

/*
 * Queue an Enter Mode with a configuration VDO.
 * port — Port holding the VDM transmit slot, negotiated version and callbacks.
 * sop — USB PD packet address identifying the port partner or a cable plug.
 * svid — USB-IF Standard or Vendor ID from the Structured VDM header.
 * mode_index — One-based Structured VDM mode position.
 * vdo — Mode configuration word sent after the Structured VDM header.
 * Result — 0 when queued. 1 when state, SOP, SVDM revision or mode position prevents it.
 */
FSC_S32 requestEnterModeWithVdo(Port_t *port, SopType sop, FSC_U16 svid,
                               FSC_U8 mode_index, FSC_U32 vdo)
{
    return sendEnterModeRequest(port, sop, svid, mode_index, &vdo);
}

/* call this function to exit a mode */
/*
 * Queue an Exit Mode request for the specified SVID and object position.
 * port — Port holding the VDM transmit slot, negotiated version and callbacks.
 * sop — USB PD packet address identifying the port partner or a cable plug.
 * svid — USB-IF Standard or Vendor ID from the Structured VDM header.
 * mode_index — One-based Structured VDM mode position.
 * Result — 0 when queued. 1 when policy is outside Ready.
 */
FSC_S32 requestExitMode(Port_t *port, SopType sop, FSC_U16 svid,
                        FSC_U32 mode_index)
{
    doDataObject_t vdmh = { 0 };
    FSC_U32 length = 1;
    FSC_U32 arr[length ];
    PolicyState_t n_pe;
    FSC_U32 i;
    for (i = 0; i < length; i++)
    {
        arr[i] = 0;
    }

    if ((port->PolicyState != peSinkReady)
            && (port->PolicyState != peSourceReady))
    {
        return 1;
    }
    else
    {
        port->originalPolicyState = port->PolicyState;
        n_pe = peDfpVdmModeExitRequest;

        /* Use SVID specified upon function call */
        vdmh.SVDM.SVID = svid;
        /* structured VDM Header */
        vdmh.SVDM.VDMType = STRUCTURED_VDM;
        /* version 1.0 or 2.0 */
        setVdmVersion(port, sop, &vdmh);
        /* select mode */
        vdmh.SVDM.ObjPos = mode_index;
        /* we are initiating mode entering */
        vdmh.SVDM.CommandType = INITIATOR;
        /* Exit Mode command! */
        vdmh.SVDM.Command = EXIT_MODE;

        arr[0] = vdmh.object;
        sendVdmMessageWithTimeout(port, sop, arr, length, n_pe);
    }
    return 0;
}

/* call this function to send an attention command to specified SOP type */
/**
 * @brief Report failure through the unimplemented legacy Attention entry point.
 * @param sop Legacy destination address argument, currently unused.
 * @param obj_pos Legacy mode object position argument, currently unused.
 * @return Always 1. This legacy function never queues a message.
 */
FSC_S32 sendAttention(SopType sop, FSC_U32 obj_pos)
{
    // TODO
    return 1;
}

/*
 * Queue a VDM and mark the transaction as expecting a response.
 * port — Port holding the VDM transmit slot, negotiated version and callbacks.
 * sop — USB PD packet address identifying the port partner or a cable plug.
 * arr — Array of VDM words with the app payload after the header.
 * length — Word count, including the Structured VDM header.
 * n_pe — Policy state that waits for the VDM result.
 */
void sendVdmMessageWithTimeout(Port_t *port, SopType sop, FSC_U32* arr,
                               FSC_U32 length, FSC_S32 n_pe)
{
    sendVdmMessage(port, sop, arr, length, n_pe);
    port->vdm_response_type = INITIATOR;
    port->vdm_expectingresponse = TRUE;
}

/*
 * Arm the response deadline appropriate for the active VDM policy state.
 * port — Port holding the VDM transmit slot, negotiated version and callbacks.
 * n_pe — Pending result state used to select the entry, exit or ordinary VDM timeout.
 */
void startVdmTimer(Port_t *port, FSC_S32 n_pe)
{
    /* start the appropriate timer */
    switch (n_pe)
    {
    case peDfpUfpVdmIdentityRequest:
    case peDfpCblVdmIdentityRequest:
    case peSrcVdmIdentityRequest:
    case peDfpVdmSvidsRequest:
    case peDfpVdmModesRequest:
        TimerStart(&port->VdmTimer, tVDMSenderResponse);
        port->VdmTimerStarted = TRUE;
        break;
    case peDfpVdmModeEntryRequest:
        TimerStart(&port->VdmTimer, tVDMWaitModeEntry);
        port->VdmTimerStarted = TRUE;
        break;
    case peDfpVdmModeExitRequest:
        TimerStart(&port->VdmTimer, tVDMWaitModeExit);
        port->VdmTimerStarted = TRUE;
        break;
    case peDpRequestStatus:
    case peDpRequestConfig:
        TimerStart(&port->VdmTimer, tVDMSenderResponse);
        port->VdmTimerStarted = TRUE;
        break;
    default:
        TimerDisable(&port->VdmTimer);
        /* timeout immediately */
        port->VdmTimerStarted = TRUE;
        break;
    }
}

/*
 * Report completed mode messages to the per-port VDM application callbacks.
 * port — Port holding the VDM transmit slot, negotiated version and callbacks.
 * success — TRUE when the transport completed this VDM successfully.
 */
void notifyVdmMessageSent(Port_t *port, FSC_BOOL success)
{
    if (!port->sendingVdmData || !port->vdmm.mode_message_sent)
        return;

    doDataObject_t header = port->vdm_msg_obj[0];
    if (header.SVDM.VDMType != STRUCTURED_VDM ||
        (!needsSvdm21(port, header.SVDM.SVID) && !isDpStyleSvid(header.SVDM.SVID) &&
         !isManagedSvid(port, header.SVDM.SVID)))
        return;

    if ((header.SVDM.CommandType == RESPONDER_ACK &&
         (header.SVDM.Command == ENTER_MODE || header.SVDM.Command == EXIT_MODE ||
          (isDpStyleSvid(header.SVDM.SVID) && header.SVDM.Command == DP_ALT_CONFIGURE))) ||
        (header.SVDM.CommandType == INITIATOR && header.SVDM.Command == ATTENTION))
    {
        port->vdmm.mode_message_sent(port, header.SVDM.SVID, header.SVDM.Command,
                                     header.SVDM.ObjPos, success);
    }
}

/*
 * Report VDM transmit failure and restore policy state.
 * port — Port holding the VDM transmit slot, negotiated version and callbacks.
 */
void sendVdmMessageFailed(Port_t *port)
{
    resetPolicyState(port);
}

/* call this function when VDM Message Timer expires */
/*
 * Report expiration of the active VDM response deadline.
 * port — Port holding the VDM transmit slot, negotiated version and callbacks.
 */
void vdmMessageTimeout(Port_t *port)
{
    resetPolicyState(port);
}

/*
 * Report the failed or expired VDM to its operation-specific callback and restore policy.
 * port — Port holding the VDM transmit slot, negotiated version and callbacks.
 */
void resetPolicyState(Port_t *port)
{
    /* fake empty id Discover Identity for NAKs */
    Identity __id = { 0 };
    SvidInfo __svid_info = { 0 };
    ModesInfo __modes_info = { 0 };

    port->vdm_expectingresponse = FALSE;
    port->vdm_response_type = INITIATOR;
    port->VdmTimerStarted = FALSE;
    TimerDisable(&port->VdmTimer);

    if (port->PolicyState == peGiveVdm)
    {
        SetPEState(port, port->vdm_next_ps);
    }

    if (port->VdmMsgTxSop == SOP_TYPE_SOP1 &&
        port->cblPresent &&
        !(port->PolicyState == peDfpVdmSvidsRequest && port->vdmm.managed_mode) &&
        !isManagedSvid(port, port->vdm_msg_obj[0].SVDM.SVID))
    {
        /* Managed mode entry and exit determine when cable state needs recovery. */
        port->cblRstState = CBL_RST_START;
    }

    switch (port->PolicyState)
    {
    case peDfpUfpVdmIdentityRequest:
        SetPEState(port, peDfpUfpVdmIdentityNaked);
        /* informing of a NAK */
        port->vdmm.inform_id(port, FALSE, SOP_TYPE_SOP, __id);
        SetPEState(port, port->originalPolicyState);
        break;
    case peDfpCblVdmIdentityRequest:
        SetPEState(port, peDfpCblVdmIdentityNaked);
        /* informing of a NAK from cable */
        port->vdmm.inform_id(port, FALSE, SOP_TYPE_SOP1, __id);
        SetPEState(port, port->originalPolicyState);
        break;
    case peDfpVdmSvidsRequest:
        SetPEState(port, peDfpVdmSvidsNaked);
        port->vdmm.inform_svids(port, FALSE, port->VdmMsgTxSop, __svid_info);
        SetPEState(port, port->originalPolicyState);
        break;
    case peDfpVdmModesRequest:
        SetPEState(port, peDfpVdmModesNaked);
        port->vdmm.inform_modes(port, FALSE, port->VdmMsgTxSop, __modes_info);
        SetPEState(port, port->originalPolicyState);
        break;
    case peDfpVdmModeEntryRequest:
        SetPEState(port, peDfpVdmModeEntryNaked);
        port->vdmm.enter_mode_result(port, FALSE, port->vdm_msg_obj[0].SVDM.SVID,
                                     port->vdm_msg_obj[0].SVDM.ObjPos);
        SetPEState(port, port->originalPolicyState);
        break;
    case peDfpVdmModeExitRequest:
        port->vdmm.exit_mode_result(port, FALSE, port->vdm_msg_obj[0].SVDM.SVID,
                                    port->vdm_msg_obj[0].SVDM.ObjPos);

        if (needsSvdm21(port, port->vdm_msg_obj[0].SVDM.SVID) ||
            isManagedSvid(port, port->vdm_msg_obj[0].SVDM.SVID))
        {
            /* The application owns mode-exit and hard-reset recovery. */
            SetPEState(port, port->originalPolicyState);
            return;
        }

        /* Legacy mode exit timeout recovery. */
        if (port->originalPolicyState == peSinkReady)
        {
            SetPEState(port, peSinkHardReset);
        }
        else if (port->originalPolicyState == peSourceReady)
        {
            SetPEState(port, peSourceHardReset);
        }
        else
        {
            // TODO: should never reach here, but...
        }
        return;
    case peSrcVdmIdentityRequest:
        SetPEState(port, peSrcVdmIdentityNaked);
        /* informing of a NAK from cable */
        port->vdmm.inform_id(port, FALSE, SOP_TYPE_SOP1, __id);
        SetPEState(port, port->originalPolicyState);
        break;
    case peDpRequestStatus:
    case peDpRequestConfig:
        SetPEState(port, port->originalPolicyState);
        if (port->vdmm.displayport_vdm)
            port->vdmm.displayport_vdm(port, port->vdm_msg_obj[0].object, 0, TRUE);
        break;
    default:
        SetPEState(port, port->originalPolicyState);
        break;
    }
}

/*
 * Check the default mode-discovery masks before automatic mode selection.
 * port — Port holding the VDM transmit slot, negotiated version and callbacks.
 * mode_in — Raw partner Mode VDO being considered for automatic entry.
 * Result — TRUE when automatic entry is enabled and the word equals MODE_AUTO_ENTRY.
 */
FSC_BOOL evaluateModeEntry(Port_t *port, FSC_U32 mode_in)
{
    return (mode_in == MODE_AUTO_ENTRY && port->AutoModeEntryEnabled) ? TRUE : FALSE;
}

#endif // FSC_HAVE_VDM
