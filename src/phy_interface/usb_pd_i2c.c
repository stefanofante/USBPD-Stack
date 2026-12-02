/*
 * Copyright 2019 NXP
 * All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file usb_pd_i2c.c
 * @brief USB PD I2C communication implementation
 *
 * @details Implements I2C wrapper for PTN5110 TCPC communication.
 *          Provides blocking read/write operations with automatic retry,
 *          bus recovery on error, and multi-instance support with mutex protection.
 *          Wraps HAL_I2cMaster API for platform independence.
 *
 * @copyright Copyright 2019 NXP
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include <string.h>

#include "support/fsl_common.h"
#include "support/fsl_adapter_i2c.h"
#include "usb_pd.h"
#include "usb_pd_i2c.h"
#include "support/fsl_os_abstraction.h"

/*******************************************************************************
 * Definitions
 ******************************************************************************/

typedef struct _i2c_driver_adpter
{
    HAL_I2C_MASTER_HANDLE_DEFINE(i2cMasterHandleBuffer);
    hal_i2c_master_config_t i2cMasterConfig;
    OSA_MUTEX_HANDLE_DEFINE(i2cMutex);
    PD_I2cReleaseBus i2cReleaseBus;
    uint8_t refCount;
} i2c_driver_adapter_t;

/*******************************************************************************
 * Variables
 ******************************************************************************/

static i2c_driver_adapter_t s_I2CDriverInstance[USB_PD_I2C_INSTANCE_COUNT];

/*******************************************************************************
 * Prototypes
 ******************************************************************************/

#if PD_CONFIG_TARGET_STM32
#include "port/stm32/usb_pd_port_stm32.h"
#endif

/** @brief Report whether this call runs in a context that cannot block on I2C. */
static bool PD_I2cInInterrupt(void)
{
#if PD_CONFIG_TARGET_ESP32S3
    return xPortInIsrContext();
#elif PD_CONFIG_TARGET_STM32
    return __get_IPSR() != 0U;
#else
    return false;
#endif
}

/*******************************************************************************
 * Code
 ******************************************************************************/

pd_status_t PD_I2cInit(usb_pd_i2c_handle *i2cHandle,
                       uint8_t i2cInstance,
                       uint32_t i2cSrcFreq,
                       PD_I2cReleaseBus i2cReleaseBus)
{
    uint8_t index;
    i2c_driver_adapter_t *i2cAdapter = NULL;
    OSA_SR_ALLOC();

    OSA_ENTER_CRITICAL();
    for (index = 0; index < USB_PD_I2C_INSTANCE_COUNT; index++)
    {
        if ((s_I2CDriverInstance[index].refCount != 0U) &&
            (s_I2CDriverInstance[index].i2cMasterConfig.instance == i2cInstance))
        {
            s_I2CDriverInstance[index].refCount++;
            *i2cHandle = &s_I2CDriverInstance[index];
            OSA_EXIT_CRITICAL();
            return kStatus_PD_Success;
        }
    }

    for (index = 0; index < USB_PD_I2C_INSTANCE_COUNT; index++)
    {
        if (s_I2CDriverInstance[index].refCount == 0U)
        {
            (void)memset(&s_I2CDriverInstance[index], 0, sizeof(i2c_driver_adapter_t));
            s_I2CDriverInstance[index].refCount = 1;
            i2cAdapter                          = &s_I2CDriverInstance[index];
            break;
        }
    }
    OSA_EXIT_CRITICAL();

    if (i2cAdapter == NULL)
    {
        return kStatus_PD_Error;
    }

    i2cAdapter->i2cReleaseBus                = i2cReleaseBus;
    i2cAdapter->i2cMasterConfig.srcClock_Hz  = i2cSrcFreq;
    i2cAdapter->i2cMasterConfig.baudRate_Bps = 400000UL;
    i2cAdapter->i2cMasterConfig.enableMaster = true;
    i2cAdapter->i2cMasterConfig.instance     = i2cInstance;
    if (HAL_I2cMasterInit(&i2cAdapter->i2cMasterHandleBuffer[0], &i2cAdapter->i2cMasterConfig) !=
        kStatus_HAL_I2cSuccess)
    {
        i2cAdapter->refCount = 0;
        return kStatus_PD_Error;
    }

    if (OSA_MutexCreate(&i2cAdapter->i2cMutex[0]) != KOSA_StatusSuccess)
    {
        (void)HAL_I2cMasterDeinit(&i2cAdapter->i2cMasterHandleBuffer[0]);
        i2cAdapter->refCount = 0;
        return kStatus_PD_Error;
    }

    *i2cHandle = i2cAdapter;

    return kStatus_PD_Success;
}

pd_status_t PD_I2cDeinit(usb_pd_i2c_handle i2cHandle)
{
    i2c_driver_adapter_t *i2cAdapter = (i2c_driver_adapter_t *)i2cHandle;
    OSA_SR_ALLOC();

    if (i2cHandle == NULL)
    {
        return kStatus_PD_Error;
    }

    OSA_ENTER_CRITICAL();
    if (i2cAdapter->refCount > 0U)
    {
        i2cAdapter->refCount--;
        if (i2cAdapter->refCount > 0U)
        {
            OSA_EXIT_CRITICAL();
            return kStatus_PD_Success;
        }
    }
    OSA_EXIT_CRITICAL();

    if (HAL_I2cMasterDeinit(&i2cAdapter->i2cMasterHandleBuffer[0]) != kStatus_HAL_I2cSuccess)
    {
        return kStatus_PD_Error;
    }

    (void)OSA_MutexDestroy(&i2cAdapter->i2cMutex[0]);

    return kStatus_PD_Success;
}

/**
 * @brief Transfer complete register data while holding the bus mutex.
 * @param i2cHandle Initialized board bus instance.
 * @param slave Seven-bit I2C address.
 * @param registerAddr Register pointer with width specified by registerLen.
 * @param registerLen Register pointer length in bytes.
 * @param data Destination for reads or source for writes.
 * @param num Transfer size.
 * @param direction Read or write operation.
 * @return kStatus_PD_Success only after a complete transfer.
 */
static pd_status_t PD_I2cTransferBlocking(usb_pd_i2c_handle i2cHandle,
                                          uint32_t slave, uint32_t registerAddr,
                                          uint8_t registerLen, uint8_t *data,
                                          uint32_t num, hal_i2c_direction_t direction)
{
    i2c_driver_adapter_t *adapter = (i2c_driver_adapter_t *)i2cHandle;
    hal_i2c_master_transfer_t transfer = {0};
    hal_i2c_status_t status = kStatus_HAL_I2cError;

    if (!adapter || !data || !num || slave > 0x7fU || PD_I2cInInterrupt() ||
        OSA_MutexLock(&adapter->i2cMutex[0], osaWaitForever_c) != KOSA_StatusSuccess)
    {
        return kStatus_PD_Error;
    }

    transfer.data = data;
    transfer.dataSize = num;
    transfer.subaddress = registerAddr;
    transfer.subaddressSize = registerLen;
    transfer.slaveAddress = (uint8_t)slave;
    transfer.direction = direction;
    for (unsigned attempt = 0; attempt < I2C_TRANSFER_RETRY_COUNT; ++attempt)
    {
        status = HAL_I2cMasterTransferBlocking(&adapter->i2cMasterHandleBuffer[0], &transfer);
        if (status == kStatus_HAL_I2cSuccess)
            break;

        // A missing controller is expected during selection. Recover only when a board
        // provided a callback and another attempt can use the restarted driver.
        if (adapter->i2cReleaseBus && attempt + 1U < I2C_TRANSFER_RETRY_COUNT)
        {
            if (HAL_I2cMasterDeinit(&adapter->i2cMasterHandleBuffer[0]) != kStatus_HAL_I2cSuccess)
                break;
            adapter->i2cReleaseBus();
            if (HAL_I2cMasterInit(&adapter->i2cMasterHandleBuffer[0], &adapter->i2cMasterConfig) !=
                kStatus_HAL_I2cSuccess)
                break;
        }
    }

    if (OSA_MutexUnlock(&adapter->i2cMutex[0]) != KOSA_StatusSuccess)
        return kStatus_PD_Error;
    return status == kStatus_HAL_I2cSuccess ? kStatus_PD_Success : kStatus_PD_Error;
}

pd_status_t PD_I2cReadBlocking(usb_pd_i2c_handle i2cHandle,
                               uint32_t slave,
                               uint32_t registerAddr,
                               uint8_t registerLen,
                               uint8_t *data,
                               uint32_t num)
{
    return PD_I2cTransferBlocking(i2cHandle, slave, registerAddr, registerLen, data, num, kHAL_I2cRead);
}

pd_status_t PD_I2cWriteBlocking(usb_pd_i2c_handle i2cHandle,
                                uint32_t slave,
                                uint32_t registerAddr,
                                uint8_t registerLen,
                                uint8_t *data,
                                uint32_t num)
{
    return PD_I2cTransferBlocking(i2cHandle, slave, registerAddr, registerLen, data, num, kHAL_I2cWrite);
}
