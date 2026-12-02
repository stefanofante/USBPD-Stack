/*******************************************************************************
 * @file third_party/fusb302/core/fusb30X.c
 * @brief FUSB302 register and FIFO transfer wrappers over the board I2C hooks.
 *
 * @details The protocol and Type-C engines call DeviceRead() and DeviceWrite() with
 * a controller address, a one-byte register pointer and a byte count.
 * The wrappers pass those values to platform_i2c_read/write() and return
 * the platform's success result. Complete board initialization first and
 * use a receive buffer only after a successful transfer.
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
#include "fusb30X.h"
#include "platform.h"

/*
 * Write bytes to a controller register or FIFO through the platform I2C hook.
 * i2cAddr — Seven-bit I2C address of the controller.
 * regAddr — Starting hardware register or FIFO address.
 * length — Number of bytes to transmit.
 * data — Caller buffer holding length bytes.
 * Result — TRUE on a complete write or FALSE on platform failure.
 */
FSC_BOOL DeviceWrite(FSC_U8 i2cAddr, FSC_U8 regAddr,
                     FSC_U8 length, FSC_U8* data)
{
    return platform_i2c_write(i2cAddr, FUSB300AddrLength, length,
                              length, FUSB300IncSize, regAddr, data);
}

/*
 * Read bytes from a controller register or FIFO through the platform I2C hook.
 * i2cAddr — Seven-bit I2C address of the controller.
 * regAddr — Starting hardware register or FIFO address.
 * length — Requested transfer length in bytes.
 * data — Buffer with room for length bytes. Treat its contents as unusable if the
 *     transfer fails.
 * Result — TRUE on a complete read or FALSE on platform failure.
 */
FSC_BOOL DeviceRead(FSC_U8 i2cAddr, FSC_U8 regAddr,
                    FSC_U8 length, FSC_U8* data)
{
    return platform_i2c_read(i2cAddr, FUSB300AddrLength, length,
                             length, FUSB300IncSize, regAddr, data);
}
