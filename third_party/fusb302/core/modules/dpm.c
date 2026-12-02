/*******************************************************************************
 * @file third_party/fusb302/core/modules/dpm.c
 * @brief Device Policy Manager for per-port USB PD capabilities and revisions.
 *
 * @details DPM_Init() resets the shared instance and DPM_AddPort() registers its
 * ports. The Policy Engine queries the initialized port's PDO header and
 * array, asks the platform to switch the supply and checks VBUS against
 * the selected PDO. The protocol and VDM layers use its per-SOP negotiated
 * revision and retry decisions.
 *
 * Register no more than NUM_PORTS live ports. The board must meet the
 * power and measurement capabilities advertised by its VIF settings.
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
#include "vendor_info.h"
#include "dpm.h"
#include "platform.h"
#include "TypeC.h"
#include "fusb30X.h"
#include <stddef.h>

typedef enum
{
    dpmSelectSourceCap,
    dpmIdle,
} DpmState_t;

/** Definition of DPM interface
 *
 */
struct devicePolicy_t
{
    Port_t          *ports[NUM_PORTS];     ///< List of port managed
    FSC_U8           num_ports;
    DpmState_t       dpm_state;
};

static DevicePolicy_t devicePolicyMgr; ///< Shared device policy and registered port list.

/*
 * Reset the shared Device Policy Manager and return its handle.
 * dpm — Receives the singleton policy manager after its state and port count are reset.
 */
void DPM_Init(DevicePolicy_t **dpm)
{
    devicePolicyMgr.num_ports = 0;
    devicePolicyMgr.dpm_state = dpmIdle;

    *dpm = &devicePolicyMgr;
}

/*
 * Register a port with the Device Policy Manager.
 * dpm — Policy manager with a free slot in its NUM_PORTS table.
 * port — Port kept by pointer for the lifetime of the registration.
 */
FSC_BOOL DPM_AddPort(DevicePolicy_t *dpm, Port_t *port)
{
    if (dpm == NULL || port == NULL || dpm->num_ports >= NUM_PORTS)
        return FALSE;
    dpm->ports[dpm->num_ports++] = port;
    return TRUE;
}

/*
 * Return the header accompanying the local Source PDO array.
 * dpm — Device policy context supplied by the caller. The current implementation uses
 *     per-port data.
 * port — Port owning the requested power capabilities or revision state.
 * Result — Pointer to the stored local Source_Capabilities header. Its object count describes the
 *     local Source PDO array.
 */
sopMainHeader_t* DPM_GetSourceCapHeader(DevicePolicy_t *dpm, Port_t *port)
{
    /* The DPM has access to all ports.  If needed, update this port here based
     * on the status of other ports - e.g. power sharing, etc.
     */
    return &(port->src_cap_header);
}

/*
 * Return the header accompanying the local Sink PDO array.
 * dpm — Device policy context supplied by the caller. The current implementation uses
 *     per-port data.
 * port — Port owning the requested power capabilities or revision state.
 * Result — Pointer to the stored local Sink_Capabilities header. Its object count describes the
 *     local Sink PDO array.
 */
sopMainHeader_t* DPM_GetSinkCapHeader(DevicePolicy_t *dpm, Port_t *port)
{
    /* The DPM has access to all ports.  If needed, update this port here based
     * on the status of other ports - e.g. power sharing, etc.
     */
    return &(port->snk_cap_header);
}

/*
 * Return the per-port Source PDO array.
 * dpm — Device policy context supplied by the caller. The current implementation uses
 *     per-port data.
 * port — Port owning the requested power capabilities or revision state.
 * Result — Pointer to the first local Source PDO owned by port.
 */
doDataObject_t* DPM_GetSourceCap(DevicePolicy_t *dpm, Port_t *port)
{
    /* The DPM has access to all ports.  If needed, update this port here based
     * on the status of other ports - e.g. power sharing, etc.
     */
    return port->src_caps;
}

/*
 * Return the per-port Sink PDO array.
 * dpm — Device policy context supplied by the caller. The current implementation uses
 *     per-port data.
 * port — Port owning the requested power capabilities or revision state.
 * Result — Pointer to the first local Sink PDO owned by port.
 */
doDataObject_t* DPM_GetSinkCap(DevicePolicy_t *dpm, Port_t *port)
{
    /* The DPM has access to all ports.  If needed, update this port here based
     * on the status of other ports - e.g. power sharing, etc.
     */
    return port->snk_caps;
}

/*
 * Apply the platform power settings for the requested Source PDO.
 * dpm — Device policy context supplied by the caller. The current implementation uses
 *     per-port data.
 * port — Source port holding the received Request object and advertised PDOs.
 * index — Zero-based local Source PDO index previously validated by policy.
 * Result — TRUE after issuing the applicable platform calls. Hardware readiness is checked
 *     separately.
 */
FSC_BOOL DPM_TransitionSource(DevicePolicy_t *dpm, Port_t *port, FSC_U8 index)
{
    if (index >= port->src_cap_header.NumDataObjects)
        return FALSE;

    FSC_U32 voltage = 0;

    if (port->src_caps[index].PDO.SupplyType == pdoTypeFixed)
    {
      /* Convert 10mA units to mA for setting supply current */
      platform_set_pps_current(port->PortID,
                               port->PolicyRxDataObj[0].FVRDO.OpCurrent*10);

      if (port->src_caps[index].FPDOSupply.Voltage == 100)
      {
          platform_set_pps_voltage(port->PortID, 250);
          platform_set_vbus_lvl_enable(port->PortID, VBUS_LVL_5V, TRUE, TRUE);
      }
      else
      {
          /* Convert 50mV units to 20mV for setting supply voltage */
          voltage = (port->src_caps[index].FPDOSupply.Voltage * 5) / 2;
          platform_set_pps_voltage(port->PortID, voltage);
          platform_set_vbus_lvl_enable(port->PortID, VBUS_LVL_HV, TRUE, TRUE);
      }
    }
    else if (port->src_caps[index].PDO.SupplyType == pdoTypeAugmented)
    {
      /* PPS request is already in 20mV units */
      platform_set_pps_voltage(port->PortID,
                               port->PolicyRxDataObj[0].PPSRDO.Voltage);

      /* Convert 50mA units to mA for setting supply current */
      platform_set_pps_current(port->PortID,
                               port->PolicyRxDataObj[0].PPSRDO.OpCurrent * 50);
      platform_set_vbus_lvl_enable(port->PortID, VBUS_LVL_HV, TRUE, TRUE);
    }

    else
    {
        return FALSE;
    }

    return TRUE;
}

/*
 * Check VBUS against the voltage range for a requested Source PDO.
 * dpm — Device policy context supplied by the caller. The current implementation uses
 *     per-port data.
 * port — Source port with current power contract and a VBUS measurement path.
 * index — Zero-based local Source PDO index previously validated by policy.
 * Result — TRUE when the measured VBUS is within the allowed fixed or PPS request window.
 */
FSC_BOOL DPM_IsSourceCapEnabled(DevicePolicy_t *dpm, Port_t *port, FSC_U8 index)
{
    if (index >= port->src_cap_header.NumDataObjects)
        return FALSE;

    const FSC_U32 errors = DeviceGetErrorCount(port->I2cAddr);
    FSC_BOOL status = FALSE;
    FSC_U32 sourceVoltage = 0;

    if (port->src_caps[index].PDO.SupplyType == pdoTypeFixed)
    {
      sourceVoltage = port->src_caps[index].FPDOSupply.Voltage;

      if (!isVBUSOverVoltage(port,
            VBUS_MV_NEW_MAX(VBUS_PD_TO_MV(sourceVoltage)) + MDAC_MV_LSB) &&
          isVBUSOverVoltage(port,
            VBUS_MV_NEW_MIN(VBUS_PD_TO_MV(sourceVoltage))))
      {
          status = TRUE;
      }
    }
    else if (port->src_caps[index].PDO.SupplyType == pdoTypeAugmented)
    {
      sourceVoltage = port->USBPDContract.PPSRDO.Voltage;

      if (!isVBUSOverVoltage(port,
            VBUS_MV_NEW_MAX(VBUS_PPS_TO_MV(sourceVoltage)) + MDAC_MV_LSB) &&
          isVBUSOverVoltage(port,
            VBUS_MV_NEW_MIN(VBUS_PPS_TO_MV(sourceVoltage))))
      {
          status = TRUE;
      }
    }

    return status && DeviceGetErrorCount(port->I2cAddr) == errors;
}

/*
 * Read the negotiated PD revision for a partner or cable address.
 * port — Port owning the requested power capabilities or revision state.
 * sop — USB PD packet address identifying the port partner or a cable plug.
 * Result — Negotiated SOP or cable PD revision. Other SOP addresses fall back to PD 2.0.
 */
SpecRev DPM_SpecRev(Port_t *port, SopType sop)
{
    if (sop == SOP_TYPE_SOP)
    {
        /* Port Partner */
        return port->PdRevSop;
    }
    else if (sop == SOP_TYPE_SOP1 || sop == SOP_TYPE_SOP2)
    {
        /* Cable marker */
        return port->PdRevCable;
    }
    else
    {
        /* Debug, default, etc. Handle as needed. */
        return USBPDSPECREV2p0;
    }
}

/*
 * Update the negotiated PD revision for the selected SOP address.
 * port — Port owning the requested power capabilities or revision state.
 * sop — USB PD packet address identifying the port partner or a cable plug.
 * rev — Revision reported by the peer. Values outside the supported enum are capped before
 *     applying compatibility limits.
 */
void DPM_SetSpecRev(Port_t *port, SopType sop, SpecRev rev)
{
    if (rev >= USBPDSPECREVMAX)
    {
        /* Compliance test tries invalid revision value */
        rev = USBPDSPECREVMAX - 1;
    }

    /* Never raise a negotiated partner revision during the current attachment. */
    if (sop == SOP_TYPE_SOP && port->PdRevSop > rev)
    {
        port->PdRevSop = rev;
    }
    else if (sop == SOP_TYPE_SOP1 || sop == SOP_TYPE_SOP2)
    {
        port->PdRevCable = rev;
    }

    /* Adjust according to compatibility table */
    if (port->PdRevSop == USBPDSPECREV2p0 &&
        port->PdRevCable == USBPDSPECREV3p0)
    {
        port->PdRevCable = USBPDSPECREV2p0;
    }
}

#ifdef FSC_HAVE_VDM
/*
 * Map the negotiated PD revision to the Structured VDM major version.
 * port — Port owning the requested power capabilities or revision state.
 * sop — USB PD packet address identifying the port partner or a cable plug.
 * Result — V1P0 for PD 2.0 or V2P0 for the PD 3.x header format. The VDM layer tracks minor
 *     versions separately.
 */
SvdmVersion DPM_SVdmVer(Port_t *port, SopType sop)
{
    return (DPM_SpecRev(port, sop) == USBPDSPECREV2p0) ? V1P0 : V2P0;
}
#endif /* FSC_HAVE_VDM */

/*
 * Return the protocol retry count for the selected SOP revision.
 * port — Port owning the requested power capabilities or revision state.
 * sop — USB PD packet address identifying the port partner or a cable plug.
 * Result — Two retries for PD 3.0 or three for the other supported revision.
 */
FSC_U8 DPM_Retries(Port_t *port, SopType sop)
{
    SpecRev rev = DPM_SpecRev(port, sop);

    return (rev == USBPDSPECREV3p0) ? 2 : 3;
}
