/*******************************************************************************
 * @file third_party/fusb302/core/Log.h
 * @brief State transition record layout and debug ring API.
 *
 * @details Under FSC_DEBUG, Port_t embeds state logs used by the Type-C and PD state
 * setters. InitializeStateLog() resets the ring indices, WriteStateLog()
 * appends a record and the read functions consume records. The packed time
 * uses seconds in the high halfword and tenths of a millisecond in the low
 * halfword. HostComm consumes the serialized form.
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
#ifndef FSC_LOG_H
#define FSC_LOG_H

#include "platform.h"

#ifdef __cplusplus
extern "C"
{
#endif

#ifdef FSC_DEBUG

#define LOG_SIZE 64

    typedef struct
    {
        FSC_U16 state;
        FSC_U16 time_ms;
        FSC_U16 time_s;
    } StateLogEntry;

    typedef struct
    {
        StateLogEntry logQueue[LOG_SIZE];
        FSC_U8        Start;
        FSC_U8        End;
        FSC_U8        Count;
    } StateLog;

    /**
     * @brief Initializes the log values.
     * @param[out] log State log whose valid-entry count and ring indices are reset.
     */
    void InitializeStateLog(StateLog* log);

    /**
     * @brief Write a single state entry to the log and advance the log pointer
     * @param[in,out] log Ring receiving the state transition.
     * @param state Numeric Type-C or policy state identifier.
     * @param time Packed log timestamp with seconds in the high 16 bits and 100 microsecond units
     *     in the low 16 bits.
     * @return TRUE if the transition was appended or FALSE if the ring was full.
     */
    FSC_BOOL WriteStateLog(StateLog* log, FSC_U16 state, FSC_U32 time);

    /**
     * @brief Read a single entry from the log and advance the log pointer
     * @param[in,out] log Ring from which the oldest entry is removed.
     * @param[out] state State identifier written on success.
     * @param[out] time_tenthms Low timestamp field in 100 microsecond units, written on success.
     * @param[out] time_s High timestamp field in whole seconds, written on success.
     * @return TRUE when an entry was consumed. FALSE when empty, with all outputs untouched.
     */
    FSC_BOOL ReadStateLog(StateLog* log, FSC_U16* state, FSC_U16* time_tenthms, FSC_U16* time_s);

    /**
     * @brief Fill a byte buffer with log data
     * @param[in,out] log Ring whose serialized entries are consumed.
     * @param[out] data Destination for five-byte records containing state, fractional time and
     *     whole seconds.
     * @param bufLen Destination capacity in bytes.
     * @return Number of bytes written. Only complete records are consumed.
     */
    FSC_U32 GetStateLog(StateLog* log, FSC_U8* data, FSC_U8 bufLen);

    /**
     * @brief Check state of log, whether Full or Empty.
     * @param[in] log Initialized state log whose entry count is checked.
     * @return TRUE when the ring contains LOG_SIZE entries.
     */
    FSC_BOOL IsStateLogFull(StateLog* log);
    /**
     * @brief Check whether the state log has any unread entries.
     * @param[in] log Initialized state log whose entry count is checked.
     * @return TRUE when no unread entries remain.
     */
    FSC_BOOL IsStateLogEmpty(StateLog* log);

#endif // FSC_DEBUG

#ifdef __cplusplus
} // extern "C"
#endif

#endif /* FSC_LOG_H */
