/*
 * Copyright (c) 2024 The ZMK Contributors
 *
 * SPDX-License-Identifier: MIT
 */

#include <zephyr/device.h>
#include <zephyr/init.h>
#include <sys/types.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/kernel.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/sys/ring_buffer.h>

#include <zmk/ble.h>
#include <zmk/event_manager.h>
#include <zmk/events/ble_active_profile_changed.h>
#include <zmk/studio/rpc.h>

#include "uuid.h"

#include <zephyr/logging/log.h>

LOG_MODULE_DECLARE(zmk_studio, CONFIG_ZMK_STUDIO_LOG_LEVEL);

static bool handling_rx = false;

static K_SEM_DEFINE(indicate_sem, 1, 1);
static atomic_t notify_size;

/* Profile index of the host that most recently wrote an RPC request. Studio
 * responses are indicated back to this host's connection rather than the
 * active HID profile's, so Studio works over BLE regardless of which profile
 * is currently selected for output. -1 falls back to the active profile. */
static atomic_t rpc_resp_profile = ATOMIC_INIT(-1);

/* Returns a ref'd connection (caller unrefs) for the host that should receive
 * RPC responses, mirroring zmk_ble_active_profile_conn() semantics. Once a host
 * has sent a request, responses are pinned to that host's profile: if it is no
 * longer connected we return NULL (drop) rather than falling back to a
 * different profile, which would misroute the response to the wrong host. */
static struct bt_conn *gatt_resp_conn(void) {
    int idx = (int)atomic_get(&rpc_resp_profile);
    if (idx < 0) {
        return zmk_ble_active_profile_conn();
    }

    bt_addr_le_t *addr = zmk_ble_profile_address((uint8_t)idx);
    if (!addr || !bt_addr_le_cmp(addr, BT_ADDR_LE_ANY)) {
        return NULL;
    }

    return bt_conn_lookup_addr_le(BT_ID_DEFAULT, addr);
}

static void rpc_ccc_cfg_changed(const struct bt_gatt_attr *attr, uint16_t value) {
    ARG_UNUSED(attr);

    bool notif_enabled = (value == BT_GATT_CCC_INDICATE);

    LOG_INF("RPC Notifications %s", notif_enabled ? "enabled" : "disabled");

#if CONFIG_ZMK_STUDIO_TRANSPORT_BLE_PREF_LATENCY < CONFIG_BT_PERIPHERAL_PREF_LATENCY
    struct bt_conn *conn = zmk_ble_active_profile_conn();
    if (conn) {
        uint8_t latency = notif_enabled ? CONFIG_ZMK_STUDIO_TRANSPORT_BLE_PREF_LATENCY
                                        : CONFIG_BT_PERIPHERAL_PREF_LATENCY;

        int ret = bt_conn_le_param_update(
            conn,
            BT_LE_CONN_PARAM(CONFIG_BT_PERIPHERAL_PREF_MIN_INT, CONFIG_BT_PERIPHERAL_PREF_MAX_INT,
                             latency, CONFIG_BT_PERIPHERAL_PREF_TIMEOUT));
        if (ret < 0) {
            LOG_WRN("Failed to request lower latency while studio is active (%d)", ret);
        }

        bt_conn_unref(conn);
    }
#endif
}

static ssize_t read_rpc_resp(struct bt_conn *conn, const struct bt_gatt_attr *attr, void *buf,
                             uint16_t len, uint16_t offset) {

    LOG_DBG("Read response for length %d at offset %d", len, offset);
    return 0;
}

static ssize_t write_rpc_req(struct bt_conn *conn, const struct bt_gatt_attr *attr, const void *buf,
                             uint16_t len, uint16_t offset, uint8_t flags) {
    if (!handling_rx) {
        return len;
    }

    int profile = zmk_ble_profile_index(bt_conn_get_dst(conn));
    if (profile >= 0) {
        atomic_set(&rpc_resp_profile, profile);
    }

    uint32_t copied = 0;
    struct ring_buf *rpc_buf = zmk_rpc_get_rx_buf();
    while (copied < len) {
        uint8_t *buffer;
        uint32_t claim_len = ring_buf_put_claim(rpc_buf, &buffer, len - copied);

        if (claim_len == 0) {
            // The RX buffer is full, which means the RPC thread has stopped
            // consuming -- it is blocked sending a response. This runs on the
            // Bluetooth RX thread, which outranks the RPC thread, so waiting
            // here for room can never succeed: the loop used to spin forever,
            // starving the system workqueue and with it the watchdog feed,
            // and the board reset ten seconds later, dropping every link.
            // Drop the rest instead. The request is lost (the decoder resyncs
            // on the next start-of-frame) and the host sees a timeout.
            ring_buf_put_finish(rpc_buf, 0);
            LOG_WRN("RPC RX buffer full, dropped %d bytes", len - copied);
            break;
        }

        memcpy(buffer, ((uint8_t *)buf) + copied, claim_len);
        copied += claim_len;

        ring_buf_put_finish(rpc_buf, claim_len);
    }

    zmk_rpc_set_rx_transport(ZMK_TRANSPORT_BLE);
    zmk_rpc_rx_notify();

    return len;
}

BT_GATT_SERVICE_DEFINE(
    rpc_interface, BT_GATT_PRIMARY_SERVICE(BT_UUID_DECLARE_128(ZMK_STUDIO_BT_SERVICE_UUID)),
    BT_GATT_CHARACTERISTIC(BT_UUID_DECLARE_128(ZMK_STUDIO_BT_RPC_CHRC_UUID),
                           BT_GATT_CHRC_WRITE | BT_GATT_CHRC_READ | BT_GATT_CHRC_INDICATE,
                           BT_GATT_PERM_READ_ENCRYPT | BT_GATT_PERM_WRITE_ENCRYPT, read_rpc_resp,
                           write_rpc_req, NULL),
    BT_GATT_CCC(rpc_ccc_cfg_changed, BT_GATT_PERM_READ_ENCRYPT | BT_GATT_PERM_WRITE_ENCRYPT));

static uint16_t get_notify_size_for_conn(struct bt_conn *conn) {
    uint16_t notify_size = 23; // Default MTU size unless negotiated higher
    struct bt_conn_info conn_info;
    if (conn && bt_conn_get_info(conn, &conn_info) >= 0) {
        notify_size = conn_info.le.data_len->tx_max_len;
    }

    return notify_size;
}

static void refresh_notify_size(void) {
    struct bt_conn *conn = zmk_ble_active_profile_conn();

    uint16_t ns = get_notify_size_for_conn(conn);
    if (conn) {
        bt_conn_unref(conn);
    }

    atomic_set(&notify_size, ns);
}

static int gatt_start_rx() {
    refresh_notify_size();
    handling_rx = true;
    return 0;
}

static int gatt_stop_rx(void) {
    handling_rx = false;
    return 0;
}

static uint8_t indicate_buffer[27];

static void indicate_cb(struct bt_conn *conn, struct bt_gatt_indicate_params *params, uint8_t err);

static struct bt_gatt_indicate_params rpc_indicate_params = {
    .attr = &rpc_interface.attrs[1],
    .data = indicate_buffer,
    .func = indicate_cb,
};

// Bytes already taken out of the TX ring buffer that the stack has not accepted
// yet. They stay in indicate_buffer and are offered again, instead of being
// dropped on the floor as they used to be when bt_gatt_indicate() failed.
static uint16_t indicate_pending_len;

static void notify_tx_retry_cb(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(notify_tx_retry_work, notify_tx_retry_cb);

#define NOTIFY_TX_RETRY_MS 20

static void notif_rpc_tx_cb(struct k_work *work) {
    struct bt_conn *conn = gatt_resp_conn();
    struct ring_buf *tx_buf = zmk_rpc_get_tx_buf();

    if (!conn) {
        LOG_WRN("No active connection for queued data, dropping");
        ring_buf_reset(tx_buf);
        indicate_pending_len = 0;
        return;
    }

    if (indicate_pending_len == 0 && ring_buf_size_get(tx_buf) == 0) {
        goto done;
    }

    // An indication is still waiting for the host's confirmation; indicate_cb
    // runs this again when it arrives. (This path used to return without
    // dropping the reference taken above, so the connection object could never
    // be freed after that host disconnected -- one slot of BT_MAX_CONN gone
    // for good each time, until nothing could connect or advertise.)
    if (k_sem_take(&indicate_sem, K_NO_WAIT) < 0) {
        goto done;
    }

    if (indicate_pending_len == 0) {
        uint16_t notify_size = MIN(get_notify_size_for_conn(conn), sizeof(indicate_buffer));
        uint16_t added = 0;
        while (added < notify_size && ring_buf_size_get(tx_buf) > 0) {
            uint8_t *buf;
            int len = ring_buf_get_claim(tx_buf, &buf, notify_size - added);

            memcpy(indicate_buffer + added, buf, len);

            added += len;
            ring_buf_get_finish(tx_buf, len);
        }
        indicate_pending_len = added;
    }

    rpc_indicate_params.len = indicate_pending_len;

    int err = bt_gatt_indicate(conn, &rpc_indicate_params);
    if (err < 0) {
        k_sem_give(&indicate_sem);
        if (err == -ENOTCONN || err == -EINVAL) {
            // Gone, or not subscribed: nobody will ever read this. Throw the
            // queue away so a sender waiting for room is released.
            LOG_WRN("Cannot indicate the response (%d), dropping queued data", err);
            ring_buf_reset(tx_buf);
            indicate_pending_len = 0;
        } else {
            // Typically -ENOMEM while HID reports are using the buffers. The
            // chunk used to be lost here and nothing rescheduled the drain, so
            // a sender waiting on a full buffer waited forever.
            LOG_WRN("Failed to indicate the response (%d), retrying", err);
            k_work_reschedule(&notify_tx_retry_work, K_MSEC(NOTIFY_TX_RETRY_MS));
        }
    } else {
        indicate_pending_len = 0;
    }

done:
    bt_conn_unref(conn);
}

static K_WORK_DEFINE(notify_tx_work, notif_rpc_tx_cb);

static void notify_tx_retry_cb(struct k_work *work) { k_work_submit(&notify_tx_work); }

struct gatt_write_state {
    size_t pending_notify;
};

static void indicate_cb(struct bt_conn *conn, struct bt_gatt_indicate_params *params, uint8_t err) {
    k_sem_give(&indicate_sem);
    k_work_submit(&notify_tx_work);
}

static void gatt_tx_notify(struct ring_buf *tx_buf, size_t added, bool msg_done, void *user_data) {
    struct gatt_write_state *state = (struct gatt_write_state *)user_data;

    state->pending_notify += added;

    atomic_t ns = atomic_get(&notify_size);

    if (msg_done || state->pending_notify > ns) {
        k_work_submit(&notify_tx_work);
        state->pending_notify = 0;
    }
}

static struct gatt_write_state tx_state = {};

static void *gatt_tx_user_data(void) {
    memset(&tx_state, 0, sizeof(tx_state));

    return &tx_state;
}

ZMK_RPC_TRANSPORT(gatt, ZMK_TRANSPORT_BLE, gatt_start_rx, gatt_stop_rx, gatt_tx_user_data,
                  gatt_tx_notify);

static int gatt_rpc_listener(const zmk_event_t *eh) {
    refresh_notify_size();

#if IS_ENABLED(CONFIG_ZMK_STUDIO_LOCK_ON_DISCONNECT)
    struct bt_conn *conn = zmk_ble_active_profile_conn();

    if (!conn) {
        zmk_studio_core_lock();
    } else {
        bt_conn_unref(conn);
    }
#endif

    return 0;
}

ZMK_LISTENER(gatt_rpc_listener, gatt_rpc_listener);
ZMK_SUBSCRIPTION(gatt_rpc_listener, zmk_ble_active_profile_changed);
