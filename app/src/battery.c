/*
 * Copyright (c) 2020 The ZMK Contributors
 *
 * SPDX-License-Identifier: MIT
 */

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/bluetooth/services/bas.h>

#include <zephyr/logging/log.h>

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#include <zmk/event_manager.h>
#include <zmk/battery.h>
#include <zmk/events/battery_state_changed.h>
#include <zmk/events/activity_state_changed.h>
#include <zmk/activity.h>
#include <zmk/workqueue.h>

static uint8_t last_state_of_charge = 0;

// zmk_battery_calibrate_full() runs on the system work queue, the periodic
// update on the low-priority one; both sample the same ADC.
static K_MUTEX_DEFINE(battery_lock);

#if IS_ENABLED(CONFIG_ZMK_BATTERY_FULL_CHARGE_CALIBRATION)
#include <zephyr/settings/settings.h>
#include <stdlib.h>

// Added to every voltage reading before it is turned into a percentage.
static int16_t calibration_mv = 0;

static int battery_cal_set(const char *name, size_t len, settings_read_cb read_cb, void *cb_arg) {
    const char *next;
    if (settings_name_steq(name, "mv", &next) && !next) {
        int16_t v;
        if (len != sizeof(v)) {
            return -EINVAL;
        }
        int rc = read_cb(cb_arg, &v, sizeof(v));
        if (rc < 0) {
            return rc;
        }
        if (abs(v) <= CONFIG_ZMK_BATTERY_CALIBRATION_MAX_MV) {
            calibration_mv = v;
            LOG_INF("Battery calibration loaded: %+d mV", v);
        }
        return 0;
    }
    return -ENOENT;
}

SETTINGS_STATIC_HANDLER_DEFINE(battery_cal, "bat/cal", NULL, battery_cal_set, NULL, NULL);
#endif

uint8_t zmk_battery_state_of_charge(void) { return last_state_of_charge; }

#if DT_HAS_CHOSEN(zmk_battery)
static const struct device *const battery = DEVICE_DT_GET(DT_CHOSEN(zmk_battery));
#else
#warning                                                                                           \
    "Using a node labeled BATTERY for the battery sensor is deprecated. Set a zmk,battery chosen node instead. (Ignore this if you don't have a battery sensor.)"
static const struct device *battery;
#endif

#if IS_ENABLED(CONFIG_ZMK_BATTERY_REPORTING_FETCH_MODE_LITHIUM_VOLTAGE) ||                        \
    IS_ENABLED(CONFIG_ZMK_BATTERY_FULL_CHARGE_CALIBRATION)
static uint8_t __maybe_unused lithium_ion_mv_to_pct(int16_t bat_mv) {
    // Simple linear approximation of a battery based off adafruit's discharge graph:
    // https://learn.adafruit.com/li-ion-and-lipoly-batteries/voltages

    if (bat_mv >= 4200) {
        return 100;
    } else if (bat_mv <= 3450) {
        return 0;
    }

    return bat_mv * 2 / 15 - 459;
}

#endif

#if IS_ENABLED(CONFIG_ZMK_BATTERY_LIION_CURVE)
// Resting voltage of a single Li-ion/LiPo cell against remaining charge,
// after the usual published curves, with the top end moved so a cell that
// has rested after a full charge (about 4.14 V) reads 100%.
static const struct {
    int16_t mv;
    uint8_t pct;
} liion_curve[] = {
    {4140, 100}, {4100, 92}, {4060, 85}, {4020, 80}, {3980, 75}, {3950, 70}, {3910, 65},
    {3870, 60},  {3850, 55}, {3840, 50}, {3820, 45}, {3800, 40}, {3790, 35}, {3770, 30},
    {3750, 25},  {3730, 20}, {3710, 15}, {3690, 10}, {3610, 5},  {3400, 0},
};

static uint8_t liion_curve_mv_to_pct(int mv) {
    if (mv >= liion_curve[0].mv) {
        return 100;
    }
    for (size_t i = 1; i < ARRAY_SIZE(liion_curve); i++) {
        if (mv >= liion_curve[i].mv) {
            const int hi_mv = liion_curve[i - 1].mv, lo_mv = liion_curve[i].mv;
            const int hi_pct = liion_curve[i - 1].pct, lo_pct = liion_curve[i].pct;
            return lo_pct + (mv - lo_mv) * (hi_pct - lo_pct) / (hi_mv - lo_mv);
        }
    }
    return 0;
}
#endif

static int zmk_battery_update_locked(const struct device *battery) {
    struct sensor_value state_of_charge;
    int rc;

#if IS_ENABLED(CONFIG_ZMK_BATTERY_REPORTING_FETCH_MODE_STATE_OF_CHARGE)

    rc = sensor_sample_fetch_chan(battery, SENSOR_CHAN_GAUGE_STATE_OF_CHARGE);
    if (rc != 0) {
        LOG_DBG("Failed to fetch battery values: %d", rc);
        return rc;
    }

    rc = sensor_channel_get(battery, SENSOR_CHAN_GAUGE_STATE_OF_CHARGE, &state_of_charge);

    if (rc != 0) {
        LOG_DBG("Failed to get battery state of charge: %d", rc);
        return rc;
    }

#if IS_ENABLED(CONFIG_ZMK_BATTERY_FULL_CHARGE_CALIBRATION)
    {
        struct sensor_value voltage;
        if (sensor_channel_get(battery, SENSOR_CHAN_GAUGE_VOLTAGE, &voltage) == 0) {
            const int mv = voltage.val1 * 1000 + voltage.val2 / 1000;
#if IS_ENABLED(CONFIG_ZMK_BATTERY_LIION_CURVE)
            state_of_charge.val1 = liion_curve_mv_to_pct(mv + calibration_mv);
#else
            state_of_charge.val1 = lithium_ion_mv_to_pct(mv + calibration_mv);
#endif
            // DEBUG BRANCH ONLY: every sample at INF, with the activity state,
            // to compare readings under load (active) with resting (idle).
            LOG_INF("BATDBG raw %d mV cal %+d mV -> %d mV %d%% state %s", mv, calibration_mv,
                    mv + calibration_mv, state_of_charge.val1,
                    zmk_activity_get_state() == ZMK_ACTIVITY_ACTIVE ? "active" : "idle");
        }
    }
#endif
#elif IS_ENABLED(CONFIG_ZMK_BATTERY_REPORTING_FETCH_MODE_LITHIUM_VOLTAGE)
    rc = sensor_sample_fetch_chan(battery, SENSOR_CHAN_VOLTAGE);
    if (rc != 0) {
        LOG_DBG("Failed to fetch battery values: %d", rc);
        return rc;
    }

    struct sensor_value voltage;
    rc = sensor_channel_get(battery, SENSOR_CHAN_VOLTAGE, &voltage);

    if (rc != 0) {
        LOG_DBG("Failed to get battery voltage: %d", rc);
        return rc;
    }

    uint16_t mv = voltage.val1 * 1000 + (voltage.val2 / 1000);
    state_of_charge.val1 = lithium_ion_mv_to_pct(mv);

    LOG_DBG("State of change %d from %d mv", state_of_charge.val1, mv);
#else
#error "Not a supported reporting fetch mode"
#endif

    if (last_state_of_charge != state_of_charge.val1) {
        last_state_of_charge = state_of_charge.val1;

        rc = raise_zmk_battery_state_changed(
            (struct zmk_battery_state_changed){.state_of_charge = last_state_of_charge});

        if (rc != 0) {
            LOG_ERR("Failed to raise battery state changed event: %d", rc);
            return rc;
        }
    }

#if IS_ENABLED(CONFIG_BT_BAS)
    if (bt_bas_get_battery_level() != last_state_of_charge) {
        LOG_DBG("Setting BAS GATT battery level to %d.", last_state_of_charge);

        rc = bt_bas_set_battery_level(last_state_of_charge);

        if (rc != 0) {
            LOG_WRN("Failed to set BAS GATT battery level (err %d)", rc);
            return rc;
        }
    }
#endif

    return rc;
}

static int zmk_battery_update(const struct device *battery) {
    k_mutex_lock(&battery_lock, K_FOREVER);
    const int rc = zmk_battery_update_locked(battery);
    k_mutex_unlock(&battery_lock);
    return rc;
}

#if IS_ENABLED(CONFIG_ZMK_BATTERY_FULL_CHARGE_CALIBRATION)
int zmk_battery_calibrate_full(void) {
    if (!device_is_ready(battery)) {
        return -ENODEV;
    }
    k_mutex_lock(&battery_lock, K_FOREVER);
    int rc = sensor_sample_fetch_chan(battery, SENSOR_CHAN_GAUGE_VOLTAGE);
    struct sensor_value voltage;
    if (rc == 0) {
        rc = sensor_channel_get(battery, SENSOR_CHAN_GAUGE_VOLTAGE, &voltage);
    }
    k_mutex_unlock(&battery_lock);
    if (rc != 0) {
        LOG_WRN("Battery calibration: could not read voltage (%d)", rc);
        return rc;
    }
    const int mv = voltage.val1 * 1000 + voltage.val2 / 1000;
    const int correction = CONFIG_ZMK_BATTERY_FULL_CHARGE_MV - mv;
    if (abs(correction) > CONFIG_ZMK_BATTERY_CALIBRATION_MAX_MV) {
        // Far off: more likely the charger stopped for another reason (or the
        // cable came out) than a reading that wrong. Keep what we have.
        LOG_WRN("Battery calibration: read %d mV at end of charge, %+d mV is too far; ignored",
                mv, correction);
        return -ERANGE;
    }
    LOG_INF("Battery calibration: read %d mV at end of charge, correction %+d mV (was %+d)", mv,
            correction, calibration_mv);
    // Skip the flash write when nothing meaningful changed.
    if (abs(correction - calibration_mv) >= 5) {
        calibration_mv = correction;
        const int16_t v = correction;
        rc = settings_save_one("bat/cal/mv", &v, sizeof(v));
        if (rc != 0) {
            LOG_WRN("Battery calibration: save failed (%d)", rc);
        }
    }
    return zmk_battery_update(battery);
}
#endif

static void zmk_battery_work(struct k_work *work) {
    int rc = zmk_battery_update(battery);

    if (rc != 0) {
        LOG_DBG("Failed to update battery value: %d.", rc);
    }
}

K_WORK_DEFINE(battery_work, zmk_battery_work);

static void zmk_battery_timer(struct k_timer *timer) {
    k_work_submit_to_queue(zmk_workqueue_lowprio_work_q(), &battery_work);
}

K_TIMER_DEFINE(battery_timer, zmk_battery_timer, NULL);

static void zmk_battery_start_reporting() {
    if (device_is_ready(battery)) {
        k_timer_start(&battery_timer, K_NO_WAIT, K_SECONDS(CONFIG_ZMK_BATTERY_REPORT_INTERVAL));
    }
}

static int zmk_battery_init(void) {
#if !DT_HAS_CHOSEN(zmk_battery)
    battery = device_get_binding("BATTERY");

    if (battery == NULL) {
        return -ENODEV;
    }

    LOG_WRN("Finding battery device labeled BATTERY is deprecated. Use zmk,battery chosen node.");
#endif

    if (!device_is_ready(battery)) {
        LOG_ERR("Battery device \"%s\" is not ready", battery->name);
        return -ENODEV;
    }

    zmk_battery_start_reporting();
    return 0;
}

static int battery_event_listener(const zmk_event_t *eh) {

    if (as_zmk_activity_state_changed(eh)) {
        switch (zmk_activity_get_state()) {
        case ZMK_ACTIVITY_ACTIVE:
            zmk_battery_start_reporting();
            return 0;
        case ZMK_ACTIVITY_IDLE:
            // DEBUG BRANCH ONLY: keep sampling while idle, to see the resting voltage.
            return 0;
        case ZMK_ACTIVITY_SLEEP:
            k_timer_stop(&battery_timer);
            return 0;
        default:
            break;
        }
    }
    return -ENOTSUP;
}

ZMK_LISTENER(battery, battery_event_listener);

ZMK_SUBSCRIPTION(battery, zmk_activity_state_changed);

SYS_INIT(zmk_battery_init, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);
