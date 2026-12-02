/*******************************************************************************
 * @file third_party/fusb302/core/Log.c
 * @brief Bounded circular log for Type-C and PD policy state transitions.
 *
 * @details With FSC_DEBUG enabled, state setters append a numeric state and a packed
 * platform timestamp. Initialize each StateLog before writing. A full ring
 * rejects new records. GetStateLog() drains complete five-byte records for
 * HostComm, while ReadStateLog() returns individual entries. Use this API
 * within the context that owns the corresponding port state.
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
#include "Log.h"

#ifdef FSC_DEBUG

/*
 * Reset the circular state log's read and write positions.
 * log — State log whose valid-entry count and ring indices are reset.
 */
void InitializeStateLog(StateLog *log)
{
    log->Count = 0;
    log->End = 0;
    log->Start = 0;
}

/*
 * Append a state transition and its timestamp if space is available.
 * log — Ring receiving the state transition.
 * state — Numeric Type-C or policy state identifier.
 * time — Packed log timestamp with seconds in the high 16 bits and 100 microsecond units in
 *     the low 16 bits.
 * Result — TRUE if the transition was appended or FALSE if the ring was full.
 */
FSC_BOOL WriteStateLog(StateLog *log, FSC_U16 state, FSC_U32 time)
{
    if(!IsStateLogFull(log))
    {
        FSC_U8 index = log->End;
        log->logQueue[index].state = state;
        log->logQueue[index].time_s = time >> 16;     /* Upper 16: seconds */
        log->logQueue[index].time_ms = time & 0xFFFF; /* Lower 16: 0.1ms */

        log->End += 1;
        if(log->End == LOG_SIZE)
        {
            log->End = 0;
        }

        log->Count += 1;

        return TRUE;
    }
    else
    {
        return FALSE;
    }
}

/*
 * Consume the oldest state and timestamp from the log.
 * log — Ring from which the oldest entry is removed.
 * state — State identifier written on success.
 * time_ms — Low timestamp field in 100 microsecond units, written on success.
 * time_s — High timestamp field in whole seconds, written on success.
 * Result — TRUE when an entry was consumed. FALSE when empty, with all outputs untouched.
 */
FSC_BOOL ReadStateLog(StateLog *log, FSC_U16 * state,
                      FSC_U16 * time_ms, FSC_U16 * time_s)
{
    if(!IsStateLogEmpty(log))
    {
        FSC_U8 index = log->Start;
        *state = log->logQueue[index].state;
        *time_ms = log->logQueue[index].time_ms;
        *time_s = log->logQueue[index].time_s;

        log->Start += 1;
        if(log->Start == LOG_SIZE)
        {
            log->Start = 0;
        }

        log->Count -= 1;
        return TRUE;
    }
    else
    {
        return FALSE;
    }
}

/*
 * Encode and consume the queued state transitions for the debug host.
 * log — Ring whose serialized entries are consumed.
 * data — Destination for five-byte records containing state, fractional time and whole
 *     seconds.
 * bufLen — Destination capacity in bytes.
 * Result — Number of bytes written. Only complete records are consumed.
 */
FSC_U32 GetStateLog(StateLog *log, FSC_U8 *data, FSC_U8 bufLen)
{
    FSC_S32 i;
    FSC_S32 entries = log->Count;
    FSC_U16 state_temp;
    FSC_U16 time_tms_temp;
    FSC_U16 time_s_temp;
    FSC_U32 len = 0;

    for (i = 0; i < entries; i++)
    {
        if (bufLen < 5 ) { break; }
        if (ReadStateLog(log, &state_temp, &time_tms_temp, &time_s_temp))
        {
            data[len++] = state_temp;
            data[len++] = (FSC_U8) time_tms_temp;
            data[len++] = (time_tms_temp >> 8);
            data[len++] = (FSC_U8) time_s_temp;
            data[len++] = (time_s_temp) >> 8;
            bufLen -= 5;
        }
    }

    return len;
}
/*
 * Check whether a write would overwrite an unread state transition.
 * log — Initialized state log whose entry count is checked.
 * Result — TRUE when the ring contains LOG_SIZE entries.
 */
FSC_BOOL IsStateLogFull(StateLog *log)
{
    return (log->Count == LOG_SIZE) ? TRUE : FALSE;
}

/*
 * Check whether the state log has any unread entries.
 * log — Initialized state log whose entry count is checked.
 * Result — TRUE when no unread entries remain.
 */
FSC_BOOL IsStateLogEmpty(StateLog *log)
{
    return (!log->Count) ? TRUE : FALSE;
}

#endif /* FSC_DEBUG */
