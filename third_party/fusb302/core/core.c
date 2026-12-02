/*******************************************************************************
 * @file third_party/fusb302/core/core.c
 * @brief Application entry points for the portable FUSB302 state machines.
 *
 * @details core_initialize() configures one Port_t for the board's FUSB302 I2C
 * address. core_state_machine() services pending Type-C and PD work and
 * core_get_next_timeout() exposes the next timer deadline to the application.
 * Other entry points expose orientation, configure advertised role/current
 * or schedule a local Hard Reset.
 *
 * Bring up the board bus before initialization. Poll from a context that can
 * perform synchronous I2C. An interrupt may wake that context.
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
#include "core.h"
#include "TypeC.h"
#include "PDProtocol.h"
#include "fusb30X.h"
#include "PDPolicy.h"
#include "TypeC_Types.h"
#include "PD_Types.h"
#include "version.h"
/*
 * Call this function to initialize the core.
 */
/*
 * Initialize the portable FUSB302 core for a port and its controller address.
 * port — Storage for one FUSB302 port to initialize and place in the unattached
 *     state.
 * i2cAddr — Seven-bit I2C address of the FUSB302, without the R/W bit.
 */
FSC_BOOL core_initialize(Port_t *port, FSC_U8 i2cAddr)
{
    const FSC_U32 errors = DeviceGetErrorCount(i2cAddr);
    if (!PortInit(port, i2cAddr))
        return FALSE;
    core_set_state_unattached(port);
    if (DeviceGetErrorCount(i2cAddr) != errors)
    {
        SetStateDisabled(port);
        return FALSE;
    }
    core_enable_typec(port, TRUE);
    return TRUE;
}

/*
 * Call this function to enable or disable the core Type-C state machine.
 */
/*
 * Enable or disable the Type-C state machine for the port.
 * port — Port whose Type-C polling state is gated.
 * enable — TRUE to run Type-C detection, or FALSE to disable it.
 */
void core_enable_typec(Port_t *port, FSC_BOOL enable)
{
    port->SMEnabled = enable;
}

/*
 * Call this function to enable or disable the core PD state machines.
 */
/*
 * Allow or prevent PD activation on the specified port.
 * port — Port whose PD activation flag is updated.
 * enable — TRUE to permit USB PD on an eligible attachment.
 */
void core_enable_pd(Port_t *port, FSC_BOOL enable)
{
    port->USBPDEnabled = enable;
}

/*
 * Call this function to run the state machines.
 */
/*
 * Check Hard Reset timing and service the Type-C state machine.
 * port — Initialized port to service after an interrupt or pending timer.
 * May run the Type-C, protocol and PD policy state machines and invoke their observers.
 */
void core_state_machine(Port_t *port)
{
    FSC_U8 data;

    /* Check on HardReset timeout (shortcut for SenderResponse timeout) */
    if ((port->WaitingOnHR == TRUE) &&
        TimerExpired(&port->PolicyStateTimer))
    {
        data = port->Registers.Control.byte[3] | 0x40;  /* Hard Reset bit */
        DeviceWrite(port->I2cAddr, regControl3, 1, &data);
    }

    /* Update the current port being used and process the port */
    /* The Protocol and Policy functions are called from within this call */
    StateMachineTypeC(port);
}

/*
 * Check for the next required timeout to support timer interrupt functionality
 */
/*
 * Return the earliest pending timer in platform ticks, or zero when none is armed.
 * port — Initialized port with its timer pointer list populated.
 * Result — Ticks until the first deadline, one if a timer is overdue, or zero if none is armed.
 */
FSC_U32 core_get_next_timeout(Port_t *port)
{
  FSC_U32 nexttime = 0;
  FSC_U8 i;

  for (i = 0; i < FSC_NUM_TIMERS; ++i)
  {
    const FSC_U32 time = TimerRemaining(port->Timers[i]);
    /* Zero denotes a disabled timer. An already due timer reports one tick. */
    if (time != 0 && (nexttime == 0 || time < nexttime)) nexttime = time;
  }

  return nexttime;
}

/*
 * Return the low component of the core firmware version.
 * Result — Least significant component of the core firmware version.
 */
FSC_U8 core_get_rev_lower(void)
{
    return FSC_TYPEC_CORE_FW_REV_LOWER;
}

/*
 * Return the middle component of the core firmware version.
 * Result — Middle component of the core firmware version.
 */
FSC_U8 core_get_rev_middle(void)
{
    return FSC_TYPEC_CORE_FW_REV_MIDDLE;
}

/*
 * Return the high component of the core firmware version.
 * Result — Most significant component of the core firmware version.
 */
FSC_U8 core_get_rev_upper(void)
{
    return FSC_TYPEC_CORE_FW_REV_UPPER;
}

/*
 * Read the CC pin currently selected for the local attachment.
 * port — Port whose current active CC line is read.
 * Result — CC1, CC2 or CCNone encoded as a byte.
 */
FSC_U8 core_get_cc_orientation(Port_t *port)
{
    return port->CCPin;
}

/*
 * Initiate a local USB PD Hard Reset.
 * port — Initialized FUSB302 port whose Type-C or PD state is affected.
 */
void core_send_hard_reset(Port_t *port)
{
    SetPEState(port, port->PolicyIsSource ? peSourceSendHardReset : peSinkSendHardReset);
}

/*
 * Force the Type-C state machine to restart attachment detection.
 * port — Initialized FUSB302 port whose Type-C or PD state is affected.
 */
void core_set_state_unattached(Port_t *port)
{
    SetStateUnattached(port);
}

/*
 * Reinitialize PD on the current Type-C attachment.
 * port — Initialized FUSB302 port whose Type-C or PD state is affected.
 */
void core_reset_pd(Port_t *port)
{
    port->USBPDEnabled = TRUE;
    USBPDEnable(port, TRUE, port->sourceOrSink);
}

/*
 * Read the current available to the Sink in milliamperes.
 * port — Port whose current contract or debounced Rp is queried.
 * Result — Sink current in milliamperes. Uses the fixed-contract operating current when present, or
 *     maps Rp to 500, 1500 or 3000 mA. Returns zero for Source or unknown current.
 */
FSC_U16 core_get_advertised_current(Port_t *port)
{
    FSC_U16 current = 0;

    if (port->sourceOrSink == SINK)
    {
        if (port->PolicyHasContract)
        {
            /* If there is a PD contract - return contract current. */
            /* TODO - add PPS handling, etc. */
            current = port->USBPDContract.FVRDO.OpCurrent * 10;
        }
        else
        {
            /* Otherwise, return the TypeC advertised value... or... */
            /* Note for Default: This can be
             * 500mA for USB 2.0
             * 900mA for USB 3.1
             * Up to 1.5A for USB BC 1.2
             */
            switch (port->SinkCurrent)
            {
            case utccDefault:
                current = 500;
                break;
            case utcc1p5A:
                current = 1500;
                break;
            case utcc3p0A:
                current = 3000;
                break;
            case utccNone:
            default:
                current = 0;
                break;
            }
        }
    }
    return current;
}

/*
 * Update the current advertised by the Source's Rp termination.
 * port — Initialized FUSB302 port whose Type-C or PD state is affected.
 * value — USBTypeCCurrent value to apply to the Source Rp advertisement.
 */
void core_set_advertised_current(Port_t *port, FSC_U8 value)
{
    UpdateCurrentAdvert(port, value);
}

/*
 * Configure the port as a dual-role Type-C port.
 * port — Initialized FUSB302 port whose Type-C or PD state is affected.
 */
void core_set_drp(Port_t *port)
{
#ifdef FSC_HAVE_DRP
    port->PortConfig.PortType = USBTypeC_DRP;
    port->PortConfig.SnkPreferred = FALSE;
    port->PortConfig.SrcPreferred = FALSE;
    SetStateUnattached(port);
#endif /* FSC_HAVE_DRP */
}

/*
 * Select the Sink preference on a dual-role port.
 * port — Initialized FUSB302 port whose Type-C or PD state is affected.
 */
void core_set_try_snk(Port_t *port)
{
#ifdef FSC_HAVE_DRP
    port->PortConfig.PortType = USBTypeC_DRP;
    port->PortConfig.SnkPreferred = TRUE;
    port->PortConfig.SrcPreferred = FALSE;
    SetStateUnattached(port);
#endif /* FSC_HAVE_DRP */
}

/*
 * Select the Source preference on a dual-role port.
 * port — Initialized FUSB302 port whose Type-C or PD state is affected.
 */
void core_set_try_src(Port_t *port)
{
#ifdef FSC_HAVE_DRP
    port->PortConfig.PortType = USBTypeC_DRP;
    port->PortConfig.SnkPreferred = FALSE;
    port->PortConfig.SrcPreferred = TRUE;
    SetStateUnattached(port);
#endif /* FSC_HAVE_DRP */
}

/*
 * Configure the port for a fixed Type-C Source role.
 * port — Initialized FUSB302 port whose Type-C or PD state is affected.
 */
void core_set_source(Port_t *port)
{
#ifdef FSC_HAVE_SRC
    port->PortConfig.PortType = USBTypeC_Source;
    SetStateUnattached(port);
#endif /* FSC_HAVE_SRC */
}

/*
 * Configure the port for a fixed Type-C Sink role.
 * port — Initialized FUSB302 port whose Type-C or PD state is affected.
 */
void core_set_sink(Port_t *port)
{
#ifdef FSC_HAVE_SNK
    port->PortConfig.PortType = USBTypeC_Sink;
    SetStateUnattached(port);
#endif /* FSC_HAVE_SNK */
}
