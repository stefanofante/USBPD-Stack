/*******************************************************************************
 * @file third_party/fusb302/core/modules/HostComm.h
 * @brief Initialization and buffer interface for the FUSB302 debug command parser.
 *
 * @details With the debug parser compiled in, call HCom_Init() with the live port
 * array and count. Copy one complete HostCmd_t packet into HCom_InBuf(),
 * call HCom_Process(), then copy the reply from HCom_OutBuf(). Buffers are
 * shared and reused for the next command. Use the same execution context
 * as port state access.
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
#ifndef _HOSTCOMM_H
#define _HOSTCOMM_H

#include "platform.h"
#include "hcmd.h"
#include "Port.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifdef FSC_DEBUG
/**
 * @brief Bind the debug packet handler to the port array and static buffers.
 * @param[in] port Base of the application-owned array of initialized ports.
 * @param num Number of entries in the array.
 */
void HCom_Init(Port_t *port, FSC_U8 num);

/**
 * @brief Dispatch the pending debug packet using the port selected in its request.
 * @details Consumes the staged request from HCom_InBuf and replaces the response returned by
 * HCom_OutBuf.
 */
void HCom_Process(void);

/**
 * @brief Returns pointer to input buffer of length HCOM_MSG_LENGTH /
 * @return Writable pointer to the static HCMD_SIZE-byte request buffer.
 */
FSC_U8* HCom_InBuf(void);

/**
 * @brief Returns pointer to output buffer of length HCOM_MSG_LENGTH /
 * @return Pointer to the static HCMD_SIZE-byte response from the last dispatch.
 */
FSC_U8* HCom_OutBuf(void);

#endif /* FSC_DEBUG */

#ifdef __cplusplus
} // extern "C"
#endif

#endif	/* HOSTCOMM_H */
