/*
 * SPDX-License-Identifier: MIT
 * Part of stampfly-neural-pilot, on top of StampFly Ecosystem (vehicle firmware).
 */
/**
 * @file blackbox_http.cpp
 * @brief The drone's small web server on the WiFi (port 80), hardware only:
 *
 *   GET  /bb        saved flights, JSON: {"fw":"1.0.0","flights":[{"slot":3,"n":12,"bytes":34567,"finished":true}, ...]}
 *   GET  /bb/<slot> one flight (format: blackbox.cpp)
 *   POST /ota       new firmware (the .bin of `idf.py build`): written to the other app slot, then reboot.
 *                   Refused unless parked (motors off).
 *
 * Also announces the drone as stampfly.local (mDNS). For the local network only: anyone on it can update
 * the firmware, as with the Arduino OTA of the firmware before 1.0.
 */
#include "blackbox.hpp"

#ifdef ESP_PLATFORM

#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "mdns.h"

#include "data_types.hpp"
#include "flight_state.hpp"
#include "topics.hpp"

namespace sf {
namespace blackbox {
namespace {

const char* TAG = "blackbox_http";

esp_err_t list(httpd_req_t* req)
{
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr_chunk(req, "{\"fw\":\"" SF_FORK_VERSION "\",\"flights\":[");
    bool first = true;
    for (uint32_t slot = 0; slot < slotCount(); slot++) {
        uint32_t flight = 0, bytes = 0;
        bool finished = false;
        if (!slotInfo(slot, &flight, &bytes, &finished)) continue;
        char item[96];
        std::snprintf(item, sizeof(item), "%s{\"slot\":%u,\"n\":%u,\"bytes\":%u,\"finished\":%s}", first ? "" : ",",
                      unsigned(slot), unsigned(flight), unsigned(bytes), finished ? "true" : "false");
        httpd_resp_sendstr_chunk(req, item);
        first = false;
    }
    httpd_resp_sendstr_chunk(req, "]}");
    return httpd_resp_sendstr_chunk(req, nullptr);
}

esp_err_t download(httpd_req_t* req)
{
    const uint32_t slot = uint32_t(std::strtoul(req->uri + 4, nullptr, 10));   // "/bb/<slot>"
    uint32_t flight = 0, bytes = 0;
    bool finished = false;
    if (!slotInfo(slot, &flight, &bytes, &finished)) return httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "no flight there");
    httpd_resp_set_type(req, "application/octet-stream");
    char buf[1024];
    esp_err_t err = ESP_OK;
    for (uint32_t pos = 0; err == ESP_OK && pos < bytes; pos += sizeof(buf)) {
        const size_t n = bytes - pos < sizeof(buf) ? bytes - pos : sizeof(buf);
        if (!readSlot(slot, pos, buf, n)) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "read failed");
        err = httpd_resp_send_chunk(req, buf, n);
    }
    return err == ESP_OK ? httpd_resp_send_chunk(req, nullptr, 0) : err;
}

void rebootSoon(void*)
{
    vTaskDelay(pdMS_TO_TICKS(500));
    esp_restart();
}

esp_err_t ota(httpd_req_t* req)
{
    const SystemMode mode = system_mode.latest();
    const FlightState s = static_cast<FlightState>(mode.state);
    if (mode.armed || (s != FlightState::IDLE_GROUND && s != FlightState::IDLE_HELD) || saving()) {
        return httpd_resp_send_err(req, HTTPD_403_FORBIDDEN, "only while parked");
    }
    const esp_partition_t* slot = esp_ota_get_next_update_partition(nullptr);
    esp_ota_handle_t handle = 0;
    if (slot == nullptr || esp_ota_begin(slot, OTA_SIZE_UNKNOWN, &handle) != ESP_OK) {
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no update slot");
    }
    ESP_LOGW(TAG, "firmware update: %u bytes to %s", unsigned(req->content_len), slot->label);
    static char buf[2048];   // not on the stack: the image check at the end (esp_ota_end) needs it (overflowed at 4 KB, 2026-12-17)
    size_t left = req->content_len;
    while (left > 0) {
        const int got = httpd_req_recv(req, buf, left < sizeof(buf) ? left : sizeof(buf));
        if (got == HTTPD_SOCK_ERR_TIMEOUT) continue;
        if (got <= 0 || esp_ota_write(handle, buf, size_t(got)) != ESP_OK) {
            esp_ota_abort(handle);
            return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "update failed: nothing changed");
        }
        left -= size_t(got);
    }
    if (esp_ota_end(handle) != ESP_OK || esp_ota_set_boot_partition(slot) != ESP_OK) {
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "image not valid: nothing changed");
    }
    httpd_resp_sendstr(req, "ok, rebooting\n");
    xTaskCreate(rebootSoon, "ota_reboot", 2048, nullptr, 5, nullptr);
    return ESP_OK;
}

}  // namespace

void startHttp()
{
    if (mdns_init() == ESP_OK) {
        mdns_hostname_set("stampfly");
        mdns_instance_name_set("StampFly");
        mdns_service_add(nullptr, "_http", "_tcp", 80, nullptr, 0);
    }
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.uri_match_fn = httpd_uri_match_wildcard;
    config.stack_size = 6144;   // the update's image check needs more than 4 KB
    config.core_id = 0;
    config.task_priority = 3;
    config.max_open_sockets = 2;
    httpd_handle_t server = nullptr;
    if (httpd_start(&server, &config) != ESP_OK) {
        ESP_LOGE(TAG, "web server did not start: no black box download, no update over WiFi");
        return;
    }
    const httpd_uri_t uris[] = {
        {.uri = "/bb", .method = HTTP_GET, .handler = list, .user_ctx = nullptr},
        {.uri = "/bb/*", .method = HTTP_GET, .handler = download, .user_ctx = nullptr},
        {.uri = "/ota", .method = HTTP_POST, .handler = ota, .user_ctx = nullptr},
    };
    for (const auto& u : uris) httpd_register_uri_handler(server, &u);
    ESP_LOGI(TAG, "stampfly.local: /bb (black box), /ota (firmware update)");
}

}  // namespace blackbox
}  // namespace sf

#endif
