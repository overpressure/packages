// Copyright 2026, overpressure contributors.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Read the PICO 4 lens separation (IPD) from the GD32 MCU.
 *
 * The MCU on the UART behind /dev/ttyHS1 moves the lenses, drives the panel
 * backlight and runs the fan. IPD and brightness transactions share the same
 * exclusive flock() with pico4-fan.
 *
 * @ingroup drv_pico4
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PICO4_IPD_DEVICE "/dev/ttyHS1"

//! Lens position request: A0 08 00 00 00, XOR checksum.
extern const uint8_t pico4_ipd_get_position[6];

/*!
 * Parse a reply to the position request: 79 a_lo a_hi b_lo b_hi xor. One value
 * is the lens separation in 0.01 mm (5700..7300), the other the Hall sensor
 * ADC; they are told apart by range. Returns false for a malformed reply.
 */
bool
pico4_ipd_parse_position(const uint8_t *reply, size_t size, double *out_ipd_m);

/*!
 * Ask the MCU once. Returns 0 and the lens separation in metres, or a negative
 * errno value (-EBUSY when the port stays locked for a second).
 */
int
pico4_ipd_read(const char *device, double *out_ipd_m);

//! The dashboard's usable backlight range. Zero is reserved for screen-off.
#define PICO4_MIN_BRIGHTNESS 30

//! Get the GD32 backlight level, 0..100. Returns zero on success or a negative errno.
int
pico4_brightness_read(const char *device, int *out_level);

//! Set a level in the dashboard range and wait for the MCU's acknowledgement.
int
pico4_brightness_write(const char *device, int level);

#ifdef __cplusplus
}
#endif
