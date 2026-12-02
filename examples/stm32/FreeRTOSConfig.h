/**
 * @file FreeRTOSConfig.h
 * @brief FreeRTOS settings for the standalone STM32 Nucleo USB PD examples.
 *
 * The 1 kHz scheduler tick drives the USB PD software timer. The example
 * shares SysTick between the Cube HAL and the scheduler, and uses four NVIC
 * priority bits on the supported boards.
 */
#ifndef USBPD_EXAMPLE_FREERTOS_CONFIG_H
#define USBPD_EXAMPLE_FREERTOS_CONFIG_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif
extern uint32_t SystemCoreClock; /**< Current CMSIS core frequency in Hz. */
#ifdef __cplusplus
}
#endif

#define configCPU_CLOCK_HZ SystemCoreClock
#define configTICK_RATE_HZ 1000U
#define configUSE_PREEMPTION 1
#define configUSE_IDLE_HOOK 0
#define configUSE_TICK_HOOK 0
#define configMAX_PRIORITIES 5
#define configMINIMAL_STACK_SIZE 128U
#define configMAX_TASK_NAME_LEN 16
#define configUSE_16_BIT_TICKS 0
#define configSUPPORT_STATIC_ALLOCATION 1
#define configSUPPORT_DYNAMIC_ALLOCATION 1
#define configTOTAL_HEAP_SIZE (12U * 1024U)
#define configUSE_MUTEXES 1
#define configUSE_TIMERS 1
#define configTIMER_TASK_PRIORITY (configMAX_PRIORITIES - 1)
#define configTIMER_QUEUE_LENGTH 8
#define configTIMER_TASK_STACK_DEPTH 256U

/* Cortex-M stores implemented priority bits in the high nibble. */
#define configKERNEL_INTERRUPT_PRIORITY (15U << 4)
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY 5U
#define configMAX_SYSCALL_INTERRUPT_PRIORITY (configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY << 4)
#define INCLUDE_vTaskDelay 1
#define INCLUDE_vTaskDelete 1
#define INCLUDE_xTaskGetSchedulerState 1
#define INCLUDE_xTimerPendFunctionCall 1

#define vPortSVCHandler SVC_Handler
#define xPortPendSVHandler PendSV_Handler

#endif
