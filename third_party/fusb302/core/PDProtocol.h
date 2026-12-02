/*******************************************************************************
 * @file third_party/fusb302/core/PDProtocol.h
 * @brief FUSB302 protocol servicing, framing and debug-ring access.
 *
 * @details The Type-C loop calls USBPDProtocol() while PD is active. The policy layer
 * uses the resulting transmit status and packet-ready flags in Port_t.
 * The framing helpers operate on that same port's FIFO buffers and SOP state.
 * Under FSC_DEBUG, host tooling can drain complete encoded records through
 * ReadUSBPDBuffer().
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
#ifndef _PDPROTOCOL_H_
#define _PDPROTOCOL_H_

/////////////////////////////////////////////////////////////////////////////
//                              Required headers
/////////////////////////////////////////////////////////////////////////////
#include "Port.h"
#include "platform.h"

#ifdef __cplusplus
extern "C"
{
#endif

#ifdef FSC_DEBUG
#include "Log.h"
#endif /* FSC_DEBUG */

    /* USB PD Protocol Layer Routines */
    /**
     * @brief Service protocol TX, RX and reset state transitions for one port.
     * @param[in,out] port Active PD port with current FUSB302 interrupt flags and protocol state.
     */
    void USBPDProtocol(Port_t* port);
    /**
     * @brief Emit the cable reset ordered set through the FUSB302 transmit FIFO.
     * @param[in,out] port Port whose FUSB302 FIFO, protocol flags and message counters belong to
     *     this transaction.
     */
    void ProtocolSendCableReset(Port_t* port);
    /**
     * @brief Service a received packet or start a pending transmit while the PHY is idle.
     * @param[in,out] port Port whose FUSB302 FIFO, protocol flags and message counters belong to
     *     this transaction.
     */
    void ProtocolIdle(Port_t* port);
    /**
     * @brief Wait for confirmation that the FUSB302 sent the Hard Reset.
     * @param[in,out] port Port whose FUSB302 FIFO, protocol flags and message counters belong to
     *     this transaction.
     */
    void ProtocolResetWait(Port_t* port);
    /**
     * @brief Service the receive-wait state in the protocol interface.
     * @details Legacy declaration without a definition in this core.
     */
    void ProtocolRxWait(void);
    /**
     * @brief Read and validate a FIFO frame, suppress duplicate MessageIDs and dispatch the
     * payload to policy.
     * @param[in,out] port Port whose receive buffers, SOP address and MessageID history are
     *     updated.
     * @param HeaderReceived TRUE when the caller already extracted SOP and header from the FIFO.
     * @details A failed FIFO read discards the incomplete frame before it reaches policy.
     */
    void ProtocolGetRxPacket(Port_t* port, FSC_BOOL HeaderReceived);
    /**
     * @brief Serialize a PD header and payload into FIFO tokens and trigger the PHY.
     * @param[in,out] port Port whose FUSB302 FIFO, protocol flags and message counters belong to
     *     this transaction.
     */
    void ProtocolTransmitMessage(Port_t* port);
    /**
     * @brief Poll transmit interrupts and route GoodCRC, retry and collision outcomes.
     * @param[in,out] port Port whose FUSB302 FIFO, protocol flags and message counters belong to
     *     this transaction.
     */
    void ProtocolSendingMessage(Port_t* port);
    /**
     * @brief Wait for the PHY transmit status in the protocol interface.
     * @details Legacy declaration without a definition in this core.
     */
    void ProtocolWaitForPHYResponse(void);
    /**
     * @brief Validate the received GoodCRC against the pending transmit MessageID.
     * @param[in,out] port Port awaiting GoodCRC for a transmission, with per-SOP MessageID
     *     counters.
     * @details Protocol returns to idle on a matched result or read failure. A non-GoodCRC frame
     * is passed to the receive path.
     */
    void ProtocolVerifyGoodCRC(Port_t* port);
    /**
     * @brief Load the SOP and FIFO tokens for a manual GoodCRC.
     * @param[in,out] port Port whose FUSB302 FIFO, protocol flags and message counters belong to
     *     this transaction.
     * @param sop SOP address encoded in the manually generated acknowledgement.
     */
    void ProtocolSendGoodCRC(Port_t* port, SopType sop);
    /**
     * @brief Append the ordered-set tokens for the selected SOP address.
     * @param[in,out] port Port whose FUSB302 FIFO, protocol flags and message counters belong to
     *     this transaction.
     * @param sop SOP address used to choose the ordered-set tokens appended to TX staging.
     */
    void ProtocolLoadSOP(Port_t* port, SopType sop);
    /**
     * @brief Append the CRC generation, EOP and TX completion tokens.
     * @param[in,out] port Port whose FUSB302 FIFO, protocol flags and message counters belong to
     *     this transaction.
     */
    void ProtocolLoadEOP(Port_t* port);
    /**
     * @brief Set the FUSB302 Send Hard Reset bit and wait for completion.
     * @param[in,out] port Port whose FUSB302 FIFO, protocol flags and message counters belong to
     *     this transaction.
     */
    void ProtocolSendHardReset(Port_t* port);
    /**
     * @brief Discard unread FUSB302 receive FIFO bytes.
     * @param[in,out] port Port whose FUSB302 FIFO, protocol flags and message counters belong to
     *     this transaction.
     */
    void ProtocolFlushRxFIFO(Port_t* port);
    /**
     * @brief Discard untransmitted FUSB302 transmit FIFO bytes.
     * @param[in,out] port Port whose FUSB302 FIFO, protocol flags and message counters belong to
     *     this transaction.
     */
    void ProtocolFlushTxFIFO(Port_t* port);
    /**
     * @brief Reset transmit, receive and MessageID state and optionally reset the PHY.
     * @param[in,out] port Port whose FUSB302 FIFO, protocol flags and message counters belong to
     *     this transaction.
     * @param ResetPDLogic TRUE to reset FUSB302 PD logic in addition to clearing software state.
     */
    void ResetProtocolLayer(Port_t* port, FSC_BOOL ResetPDLogic);

#ifdef FSC_DEBUG
    /* Logging and debug functions */
    /**
     * @brief Append a protocol token event to the PD debug ring.
     * @param[in,out] port Port whose protocol debug ring receives a two-byte token record.
     * @param transmitter TRUE for a locally transmitted token or FALSE for a received token.
     * @param token Debug token identifier recorded in the payload.
     * @return TRUE when appended or FALSE when the ring cannot make room.
     */
    FSC_BOOL StoreUSBPDToken(Port_t* port, FSC_BOOL transmitter, USBPD_BufferTokens_t token);
    /**
     * @brief Append a complete PD message and its direction and SOP to the debug ring.
     * @param[in,out] port Port whose protocol debug ring receives a packet record.
     * @param Header PD message header, including the data object count.
     * @param[in] DataObject Payload array containing at least Header.NumDataObjects objects.
     * @param transmitter TRUE for TX or FALSE for RX.
     * @param SOPType SOP address encoded in the packet record.
     * @return TRUE when appended or FALSE when the ring cannot make room.
     */
    FSC_BOOL StoreUSBPDMessage(Port_t*         port,
                               sopMainHeader_t Header,
                               doDataObject_t* DataObject,
                               FSC_BOOL        transmitter,
                               FSC_U8          SOPType);
    /**
     * @brief Read the encoded size of the next message in the debug ring.
     * @param[in] port Port owning the protocol ring being inspected.
     * @return Encoded length in bytes of the oldest complete record, or zero when empty.
     */
    FSC_U8   GetNextUSBPDMessageSize(Port_t* port);
    /**
     * @brief Return the number of unread bytes in the PD debug ring.
     * @param[in] port Port owning the protocol ring being inspected.
     * @return Number of queued unread bytes, accounting for wraparound.
     */
    FSC_U8   GetUSBPDBufferNumBytes(Port_t* port);
    /**
     * @brief Reserve space in the debug ring, discarding the oldest complete records if needed.
     * @param[in,out] port Port whose debug-ring read index may advance to discard old records.
     * @param intReqSize Number of new bytes to reserve, smaller than PDBUFSIZE.
     * @return TRUE when there is room for the record or FALSE if the request cannot fit.
     */
    FSC_BOOL ClaimBufferSpace(Port_t* port, FSC_S32 intReqSize);
    /**
     * @brief Copy complete debug records into the caller's buffer and advance the ring.
     * @param[in,out] port Port whose encoded debug messages are consumed.
     * @param[out] pData Destination for complete token and packet records.
     * @param bytesAvail Destination capacity in bytes.
     * @return Number of bytes copied, which can be zero if empty or if the first record cannot
     *     fit.
     */
    FSC_U8   ReadUSBPDBuffer(Port_t* port, FSC_U8* pData, FSC_U8 bytesAvail);

    /**
     * @brief Select the local Hard Reset policy state for the current power role.
     * @param[in,out] port Port whose FUSB302 FIFO, protocol flags and message counters belong to
     *     this transaction.
     */
    void SendUSBPDHardReset(Port_t* port);

#endif /* FSC_DEBUG */

#ifdef __cplusplus
} // extern "C"
#endif

#endif /* _PDPROTOCOL_H_ */
