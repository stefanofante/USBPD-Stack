/**
 * @file usbpd_task.hpp
 * @brief STM32Cube application entry points for the dual-controller Sink example.
 */
#pragma once

#include "port/stm32/usb_pd_port_stm32.h"

/**
 * @brief Use as the body of a FreeRTOS task started by a Cube project.
 * @param phy Persistent Cube configuration, including its initialized I2C handle.
 * @param[in] contractChanged Optional callback for explicit contract transitions.
 * @details Returns to the calling task on identification or startup failure.
 */
void runUsbPdTask(pd_phy_stm32_config_t& phy, void (*contractChanged)(bool) = nullptr);
