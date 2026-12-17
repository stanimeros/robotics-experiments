/*
 * SPDX-License-Identifier: MIT
 * Part of stampfly-neural-pilot, on top of StampFly Ecosystem (vehicle firmware).
 */
/**
 * @file robolink_ble.cpp
 * @brief RoboLink over Bluetooth LE (NimBLE): one service, four characteristics (docs/robolink-protocol.md)
 *
 *   INFO  6e0f0001-...  read     the manifest
 *   CMD   6e0f0002-...  write    commands from the app -> robolink::command()
 *   TELEM 6e0f0003-...  notify   telemetry, 10 Hz
 *   LOG   6e0f0004-...  notify   log lines
 *
 * Advertised as "StampFly-<last 4 hex of the WiFi MAC>", service UUID in the advertisement, name in the scan
 * response (both do not fit in 31 bytes). Compiles to a no-op where NimBLE is not enabled (the SILS host).
 */
#include "robolink.hpp"

#include "sdkconfig.h"

#if defined(CONFIG_BT_NIMBLE_ENABLED) && CONFIG_BT_NIMBLE_ENABLED

#include <cstdio>
#include <cstring>

#include "esp_log.h"
#include "esp_mac.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

namespace sf {
namespace robolink {
namespace {

const char* TAG = "robolink_ble";

// 6e0fXXXX-7a1c-4b2e-9c3d-52a1f0e4b7d1, little endian as NimBLE stores it
#define RL_UUID(lo, hi) BLE_UUID128_INIT(0xd1, 0xb7, 0xe4, 0xf0, 0xa1, 0x52, 0x3d, 0x9c, 0x2e, 0x4b, 0x1c, 0x7a, lo, hi, 0x0f, 0x6e)
const ble_uuid128_t kService = RL_UUID(0x00, 0x00);
const ble_uuid128_t kInfo    = RL_UUID(0x01, 0x00);
const ble_uuid128_t kCmd     = RL_UUID(0x02, 0x00);
const ble_uuid128_t kTelem   = RL_UUID(0x03, 0x00);
const ble_uuid128_t kLog     = RL_UUID(0x04, 0x00);

uint16_t g_telem_handle = 0;
uint16_t g_log_handle   = 0;
volatile uint16_t g_conn = BLE_HS_CONN_HANDLE_NONE;
uint8_t  g_own_addr_type = 0;
char     g_name[24]      = "StampFly";

int access(uint16_t, uint16_t, ble_gatt_access_ctxt* ctxt, void* arg)
{
    const ble_uuid_t* uuid = ctxt->chr->uuid;
    if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR && ble_uuid_cmp(uuid, &kInfo.u) == 0) {
        const char* m = manifest();
        return os_mbuf_append(ctxt->om, m, std::strlen(m)) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
    }
    if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR && ble_uuid_cmp(uuid, &kCmd.u) == 0) {
        char text[72];
        uint16_t len = 0;
        if (ble_hs_mbuf_to_flat(ctxt->om, text, sizeof(text) - 1, &len) != 0) return BLE_ATT_ERR_UNLIKELY;
        text[len] = '\0';
        command(text);
        return 0;
    }
    return 0;   // TELEM / LOG: notify only
}

const ble_gatt_chr_def kChars[] = {
    {.uuid = &kInfo.u, .access_cb = access, .flags = BLE_GATT_CHR_F_READ},
    {.uuid = &kCmd.u, .access_cb = access, .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP},
    {.uuid = &kTelem.u, .access_cb = access, .flags = BLE_GATT_CHR_F_NOTIFY, .val_handle = &g_telem_handle},
    {.uuid = &kLog.u, .access_cb = access, .flags = BLE_GATT_CHR_F_NOTIFY, .val_handle = &g_log_handle},
    {},
};

const ble_gatt_svc_def kServices[] = {
    {.type = BLE_GATT_SVC_TYPE_PRIMARY, .uuid = &kService.u, .characteristics = kChars},
    {},
};

void advertise();

int gapEvent(ble_gap_event* event, void*)
{
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            g_conn = event->connect.conn_handle;
            // 15-30 ms interval for low command latency, 2 s supervision timeout (as before 1.0)
            ble_gap_upd_params p = {};
            p.itvl_min = 12, p.itvl_max = 24, p.latency = 0, p.supervision_timeout = 200;
            ble_gap_update_params(g_conn, &p);
            setConnected(true);
        } else {
            advertise();
        }
        break;
    case BLE_GAP_EVENT_DISCONNECT:
        g_conn = BLE_HS_CONN_HANDLE_NONE;
        setConnected(false);
        advertise();
        break;
    case BLE_GAP_EVENT_ADV_COMPLETE:
        advertise();
        break;
    default:
        break;
    }
    return 0;
}

void advertise()
{
    ble_hs_adv_fields adv = {};
    adv.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    adv.uuids128 = &kService;
    adv.num_uuids128 = 1;
    adv.uuids128_is_complete = 1;
    ble_gap_adv_set_fields(&adv);

    ble_hs_adv_fields rsp = {};
    rsp.name = reinterpret_cast<const uint8_t*>(g_name);
    rsp.name_len = std::strlen(g_name);
    rsp.name_is_complete = 1;
    ble_gap_adv_rsp_set_fields(&rsp);

    ble_gap_adv_params params = {};
    params.conn_mode = BLE_GAP_CONN_MODE_UND;
    params.disc_mode = BLE_GAP_DISC_MODE_GEN;
    const int rc = ble_gap_adv_start(g_own_addr_type, nullptr, BLE_HS_FOREVER, &params, gapEvent, nullptr);
    if (rc != 0 && rc != BLE_HS_EALREADY) ESP_LOGW(TAG, "advertising did not start (%d)", rc);
}

void onSync()
{
    ble_hs_id_infer_auto(0, &g_own_addr_type);
    advertise();
    ESP_LOGI(TAG, "advertising as %s", g_name);
}

void onReset(int reason)
{
    ESP_LOGW(TAG, "Bluetooth host reset (%d)", reason);
}

void hostTask(void*)
{
    nimble_port_run();
    nimble_port_freertos_deinit();
}

void notify(uint16_t handle, const char* data, size_t len)
{
    const uint16_t conn = g_conn;
    if (conn == BLE_HS_CONN_HANDLE_NONE || handle == 0) return;
    os_mbuf* om = ble_hs_mbuf_from_flat(data, len);
    if (om != nullptr) ble_gatts_notify_custom(conn, handle, om);
}

}  // namespace

// Telemetry and the queued log lines; RoboLinkTask calls it at 10 Hz (no task of its own: RAM)
void bleTick()
{
    char line[220];
    if (g_conn != BLE_HS_CONN_HANDLE_NONE) {
        notify(g_telem_handle, line, telemetry(line, sizeof(line)));
        for (int i = 0; i < 6; i++) {
            const size_t n = takeLogLine(line, sizeof(line));
            if (n == 0) break;
            notify(g_log_handle, line, n);
        }
    } else {
        while (takeLogLine(line, sizeof(line)) > 0) {}   // nobody listening: drop
    }
}

void startBle()
{
    uint8_t mac[6] = {};
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    std::snprintf(g_name, sizeof(g_name), "StampFly-%02X%02X", mac[4], mac[5]);

    if (nimble_port_init() != ESP_OK) {
        ESP_LOGE(TAG, "Bluetooth init failed: no phone app link");
        return;
    }
    ble_hs_cfg.sync_cb  = onSync;
    ble_hs_cfg.reset_cb = onReset;
    ble_svc_gap_init();
    ble_svc_gatt_init();
    ble_gatts_count_cfg(kServices);
    ble_gatts_add_svcs(kServices);
    ble_svc_gap_device_name_set(g_name);
    ble_att_set_preferred_mtu(247);
    nimble_port_freertos_init(hostTask);
}

}  // namespace robolink
}  // namespace sf

#else

namespace sf {
namespace robolink {
void startBle() {}   // no Bluetooth in this build (the SILS host): scenarios use the `app` channel
void bleTick() {}
}  // namespace robolink
}  // namespace sf

#endif
