/**
 * @file include/FSCTypes.h
 * @brief Shared primitive types for the FUSB302 C core and C++ adapters.
 *
 * @details FSC integer aliases specify the field widths used by PD objects, register
 * layouts and timer arithmetic. FSC_BOOL and its literals provide a common
 * spelling for C and C++. FSC_SUCCESS is the zero-valued status used by the
 * VDM queue API.
 *
 * Include this header before declaring structures or functions using these
 * types. Compile the board adapter and C library with compatible layouts.
 * The packed attribute follows the compiler configuration.
 */

/**
 * FSCTypes.h – Arduino/ESP32-S3 compatible
 */
#ifndef FSCTYPES_H_
#define FSCTYPES_H_

/* ---- Standard fixed-width integers ---- */
#ifdef __cplusplus
#include <cstdint>
using FSC_S8  = int8_t;
using FSC_S16 = int16_t;
using FSC_S32 = int32_t;
using FSC_U8  = uint8_t;
using FSC_U16 = uint16_t;
using FSC_U32 = uint32_t;
#else
#include <stdint.h>
typedef int8_t   FSC_S8;
typedef int16_t  FSC_S16;
typedef int32_t  FSC_S32;
typedef uint8_t  FSC_U8;
typedef uint16_t FSC_U16;
typedef uint32_t FSC_U32;
#endif

/* ---- Boolean type (works for both C and C++) ---- */
#ifdef __cplusplus
typedef bool FSC_BOOL;
#else
#include <stdbool.h> /* Provides bool and its literals to C translation units. */
typedef bool FSC_BOOL;
#endif

#ifndef FALSE
#define FALSE false
#endif
#ifndef TRUE
#define TRUE true
#endif

// FSC Status Codes
#ifndef FSC_SUCCESS
#define FSC_SUCCESS 0
#endif


/* Use packed layout for byte-oriented protocol structs on GNU-compatible compilers. */
#if !defined(__PACKED)
#if defined(__GNUC__)
#define __PACKED __attribute__((packed))
#else
#define __PACKED
#endif
#endif

#endif /* FSCTYPES_H_ */
