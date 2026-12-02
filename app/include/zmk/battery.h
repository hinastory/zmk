/*
 * Copyright (c) 2021 The ZMK Contributors
 *
 * SPDX-License-Identifier: MIT
 */

#pragma once

#include <stdint.h>
#include <zephyr/sys/util.h>

uint8_t zmk_battery_state_of_charge(void);

#if IS_ENABLED(CONFIG_ZMK_BATTERY_FULL_CHARGE_CALIBRATION)
// Call when the charger has just finished a charge while external power is
// still present: the cell then sits at CONFIG_ZMK_BATTERY_FULL_CHARGE_MV.
// Measures now, stores the correction, and re-reports the level. Blocks for
// one ADC sample (~10 ms); call from a work item, not an ISR.
int zmk_battery_calibrate_full(void);
#endif
