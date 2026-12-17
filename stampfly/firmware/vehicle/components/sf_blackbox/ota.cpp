/*
 * SPDX-License-Identifier: MIT
 * Part of stampfly-neural-pilot, on top of StampFly Ecosystem (vehicle firmware).
 */
/**
 * @file ota.cpp
 * @brief Firmware update over WiFi (see ota.hpp)
 */
#include "ota.hpp"

#include <atomic>
#include <cstring>

#ifdef ESP_PLATFORM
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/sockets.h"
#endif

#include "blackbox.hpp"
#include "data_types.hpp"
#include "flight_state.hpp"
#include "topics.hpp"

namespace sf {
namespace ota {

namespace {

std::atomic<bool> g_open{false};

bool parked(const char** reason)
{
    const SystemMode mode = system_mode.latest();
    const FlightState s = static_cast<FlightState>(mode.state);
    if (mode.armed || (s != FlightState::IDLE_GROUND && s != FlightState::IDLE_HELD)) {
        *reason = "only while parked (disarmed, on the ground)";
        return false;
    }
    if (blackbox::saving()) {
        *reason = "the black box is saving, try again in a second";
        return false;
    }
    return true;
}

#ifdef ESP_PLATFORM
const char* TAG = "ota";

bool recvAll(int sock, void* out, size_t len)
{
    uint8_t* p = static_cast<uint8_t*>(out);
    while (len > 0) {
        const int got = recv(sock, p, len, 0);
        if (got <= 0) return false;
        p += got, len -= size_t(got);
    }
    return true;
}

void reply(int sock, const char* text)
{
    send(sock, text, std::strlen(text), 0);
}

// Receives one image on `client`; true if it is now the boot image
bool receive(int client)
{
    uint32_t size = 0;
    if (!recvAll(client, &size, sizeof(size)) || size < 1024 || size > 4 * 1024 * 1024) {
        reply(client, "error: bad size\n");
        return false;
    }
    const char* reason = nullptr;
    if (!parked(&reason)) {
        reply(client, "error: ");
        reply(client, reason);
        reply(client, "\n");
        return false;
    }
    const esp_partition_t* slot = esp_ota_get_next_update_partition(nullptr);
    esp_ota_handle_t handle = 0;
    if (slot == nullptr || size > slot->size || esp_ota_begin(slot, size, &handle) != ESP_OK) {
        reply(client, "error: no update slot\n");
        return false;
    }
    ESP_LOGW(TAG, "firmware update: %u bytes to %s", unsigned(size), slot->label);
    static uint8_t buf[2048];   // not on the stack
    uint32_t left = size;
    while (left > 0) {
        const int got = recv(client, buf, left < sizeof(buf) ? left : sizeof(buf), 0);
        if (got <= 0 || esp_ota_write(handle, buf, size_t(got)) != ESP_OK) {
            esp_ota_abort(handle);
            reply(client, "error: transfer failed, nothing changed\n");
            return false;
        }
        left -= uint32_t(got);
    }
    if (esp_ota_end(handle) != ESP_OK || esp_ota_set_boot_partition(slot) != ESP_OK) {
        reply(client, "error: image not valid, nothing changed\n");
        return false;
    }
    reply(client, "ok, rebooting\n");
    return true;
}

void task(void*)
{
    bool reboot = false;
    const int server = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
    if (server >= 0) {
        int yes = 1;
        setsockopt(server, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
        sockaddr_in addr = {};
        addr.sin_family = AF_INET;
        addr.sin_port = htons(kPort);
        addr.sin_addr.s_addr = htonl(INADDR_ANY);
        timeval wait = {60, 0};   // the window
        setsockopt(server, SOL_SOCKET, SO_RCVTIMEO, &wait, sizeof(wait));
        if (bind(server, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0 && listen(server, 1) == 0) {
            ESP_LOGI(TAG, "update window open: port %u, 60 s", unsigned(kPort));
            const int client = accept(server, nullptr, nullptr);
            if (client >= 0) {
                timeval idle = {10, 0};
                setsockopt(client, SOL_SOCKET, SO_RCVTIMEO, &idle, sizeof(idle));
                reboot = receive(client);
                shutdown(client, SHUT_RDWR);
                close(client);
            } else {
                ESP_LOGW(TAG, "update window closed: nothing came");
            }
        }
        close(server);
    }
    if (reboot) {
        vTaskDelay(pdMS_TO_TICKS(500));
        esp_restart();
    }
    g_open.store(false);
    vTaskDelete(nullptr);
}
#endif

}  // namespace

bool startWindow(const char** reason)
{
    if (!parked(reason)) return false;
    if (g_open.exchange(true)) {
        *reason = "an update window is open already";
        return false;
    }
#ifdef ESP_PLATFORM
    // 6 KB: the image check in esp_ota_end needs more than 4 KB (overflowed at 4 KB, 2026-12-17)
    if (xTaskCreatePinnedToCore(task, "OtaTask", 6144, nullptr, 3, nullptr, 0) != pdPASS) {
        g_open.store(false);
        *reason = "not enough memory for the update task";
        return false;
    }
    return true;
#else
    g_open.store(false);
    *reason = "not on the host";
    return false;
#endif
}

}  // namespace ota
}  // namespace sf
