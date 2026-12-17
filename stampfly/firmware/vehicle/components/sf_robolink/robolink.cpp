/*
 * SPDX-License-Identifier: MIT
 * Part of stampfly-neural-pilot, on top of StampFly Ecosystem (vehicle firmware).
 */
/**
 * @file robolink.cpp
 * @brief The phone app link: commands -> ApiTask command lines, telemetry, log lines (see robolink.hpp)
 *
 * Runs as RoboLinkTask (50 Hz). Only this task injects API lines (sf_api_inject_line is single-producer):
 * the Bluetooth callback just queues the app's text here.
 */
#include "robolink.hpp"

#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "blackbox.hpp"
#include "data_types.hpp"
#include "flight_limits.hpp"
#include "flight_state.hpp"
#include "log_sink.hpp"
#include "params.hpp"
#include "topics.hpp"
#include "comm.hpp"   // wifiHasAddress()

extern "C" void sf_api_inject_line(const char* line);   // tasks/api_task.cpp

namespace sf {
namespace robolink {
namespace {

const char* TAG = "robolink";


constexpr int      kCmdLen        = 64;
constexpr int      kCmdSlots      = 16;
constexpr int      kLogLen        = 120;
constexpr int      kLogSlots      = 12;
constexpr uint32_t kTickMs        = 20;     // 50 Hz
constexpr int      kRcEveryTicks  = 2;      // sticks to the API at 25 Hz
constexpr uint32_t kStickStaleMs  = 300;    // no "s:" for this long = sticks centred
constexpr float    kStickExpo     = 0.5f;   // half of the horizontal stick curve is cubic: small inputs stay gentle

// Front obstacle stop (the front ToF, about 10 Hz in flight): from kFrontSlowM in, forward speed is
// reduced, down to nothing at kFrontStopM; nearer than kFrontKeepM it backs off, harder the closer.
constexpr float    kFrontSlowM    = 1.2f;
constexpr float    kFrontStopM    = 0.35f;
constexpr float    kFrontKeepM    = 0.25f;
constexpr float    kBackOffPerM   = 400.0f; // rc units (-100..100) per metre inside kFrontKeepM
constexpr float    kBackOffMax    = 40.0f;
constexpr uint32_t kFrontStaleUs  = 500000;

QueueHandle_t g_cmd_queue = nullptr;
QueueHandle_t g_log_queue = nullptr;

// Written by the Bluetooth side, read by the task
volatile bool     g_connected   = false;
volatile int64_t  g_last_cmd_us = 0;

// Task state (RoboLinkTask only, except the reads in telemetry())
float    g_stick[4]       = {0, 0, 0, 0};   // x right, y forward, z up, r turn right; -1..1
int64_t  g_stick_us       = 0;
bool     g_rc_active      = false;          // the last rc line sent was not all zero
bool     g_sdk_sent       = false;
volatile bool g_takeoff_pending = false;    // asked, not armed yet: "PREP"
bool     g_hop            = false;          // this flight was a hop from the app
bool     g_manual         = false;          // the pilot used the sticks: no hop timer
bool     g_height_done    = false;
volatile int64_t g_flight_start_us = 0;
bool     g_link_was_ok    = false;
uint8_t  g_last_state     = 0;
float    g_alt            = limits::kAutoTakeoffTargetAltitudeM;
float    g_hover_s        = 15.0f;

FlightState state()
{
    return static_cast<FlightState>(system_mode.latest().state);
}

bool airborne(FlightState s)
{
    return s == FlightState::ARMED_GROUND || s == FlightState::TAKEOFF || s == FlightState::FLYING ||
           s == FlightState::FLIP;
}

int32_t linkTimeoutMs()
{
    int32_t ms = 500;
    params::get_int("robolink.link_timeout_ms", ms);
    return ms;
}

bool linkOk(int64_t now_us)
{
    const int32_t timeout_ms = linkTimeoutMs();
    if (timeout_ms <= 0) return true;   // watchdog off (SILS scenarios without heartbeats)
    return g_connected && g_last_cmd_us != 0 && (now_us - g_last_cmd_us) < int64_t(timeout_ms) * 1000;
}

void pushLog(const char* line)
{
    if (g_log_queue != nullptr) {
        char item[kLogLen];
        std::strncpy(item, line, kLogLen - 1);
        item[kLogLen - 1] = '\0';
        xQueueSend(g_log_queue, item, 0);   // full: the line is dropped, never block
    }
    blackbox::event(line);
}

void inject(const char* line)
{
    sf_api_inject_line(line);
}

// Front distance [m], or a large value when nothing is seen / the sensor is silent
float frontDistanceM(int64_t now_us)
{
    const SensorSnapshot snap = sensor_snapshot.latest();
    const bool fresh = snap.tof_front_timestamp != 0 &&
                       uint32_t(now_us) - snap.tof_front_timestamp < kFrontStaleUs;
    if (!fresh || snap.tof_front_status != 0 || snap.tof_front_distance <= 0.0f) return 9.99f;
    return snap.tof_front_distance;
}

}  // namespace

/// Forward stick (rc units, -100..100) after the front obstacle stop. Public for the host test.
float limitForward(float forward, float front_m)
{
    if (front_m < kFrontSlowM && forward > 0.0f) {
        const float room = (front_m - kFrontStopM) / (kFrontSlowM - kFrontStopM);
        forward *= room < 0.0f ? 0.0f : (room > 1.0f ? 1.0f : room);
    }
    if (front_m < kFrontKeepM) {
        float back = -kBackOffPerM * (kFrontKeepM - front_m);
        if (back < -kBackOffMax) back = -kBackOffMax;
        if (forward > back) forward = back;
    }
    return forward;
}

namespace {

void handleCommand(const char* text, int64_t now_us)
{
    if (std::strcmp(text, "hb") == 0) return;
    if (std::strncmp(text, "s:", 2) == 0) {
        float v[4] = {0, 0, 0, 0};
        if (std::sscanf(text + 2, "%f,%f,%f,%f", &v[0], &v[1], &v[2], &v[3]) < 3) return;
        for (float& x : v) x = x > 1.0f ? 1.0f : (x < -1.0f ? -1.0f : (std::isfinite(x) ? x : 0.0f));
        std::memcpy(g_stick, v, sizeof(v));
        g_stick_us = now_us;
        return;
    }
    if (std::strncmp(text, "c:", 2) == 0) {
        const char* id = text + 2;
        if (std::strcmp(id, "kill") == 0) {
            inject("emergency");
            g_takeoff_pending = false;
            log('W', "kill");
        } else if (std::strcmp(id, "land") == 0) {
            if (!g_sdk_sent) { inject("command"); g_sdk_sent = true; }
            inject("land");
            g_takeoff_pending = false;
        } else if (std::strcmp(id, "takeoff") == 0) {
            const SystemMode mode = system_mode.latest();
            const FlightState s = static_cast<FlightState>(mode.state);
            if (s != FlightState::IDLE_GROUND && s != FlightState::IDLE_HELD) {
                log('W', "takeoff refused: %s", flightStateName(s));
            } else if (blackbox::saving()) {
                log('W', "takeoff refused: saving the last flight, try again in a second");
            } else if (mode.arm_block != static_cast<uint8_t>(ArmBlock::None)) {
                log('W', "takeoff refused: %s", armBlockName(static_cast<ArmBlock>(mode.arm_block)));
            } else {
                if (!g_sdk_sent) { inject("command"); g_sdk_sent = true; }
                inject("takeoff");
                g_takeoff_pending = true;
                g_hop = true, g_manual = false, g_height_done = false;
                log('I', "takeoff: hop to %.2f m, hover %.0f s", double(g_alt), double(g_hover_s));
            }
        } else {
            log('W', "unknown control '%s'", id);
        }
        return;
    }
    if (std::strncmp(text, "p:", 2) == 0) {
        const char* eq = std::strchr(text, '=');
        if (eq == nullptr) return;
        const std::string key(text + 2, eq);
        const float v = std::strtof(eq + 1, nullptr);
        if (key == "alt") {
            g_alt = v < 0.2f ? 0.2f : (v > 1.0f ? 1.0f : v);
            log('I', "height set to %.2f m", double(g_alt));
        } else if (key == "hover") {
            g_hover_s = v < 1.0f ? 1.0f : (v > 60.0f ? 60.0f : v);
            log('I', "hover set to %.0f s", double(g_hover_s));
        } else if (key == "nn") {
            log('W', "pilot not changed: the network is not in this firmware yet");
        } else {
            log('W', "unknown param '%s'", key.c_str());
        }
        return;
    }
    log('W', "unknown command '%s'", text);
}

// The sticks as rc line values (-100..100), with the obstacle stop; returns true if any is not 0
bool sticksToRc(int64_t now_us, float rc[4])
{
    const bool fresh = g_stick_us != 0 && (now_us - g_stick_us) < int64_t(kStickStaleMs) * 1000;
    float x = fresh ? g_stick[0] : 0.0f, y = fresh ? g_stick[1] : 0.0f;
    float z = fresh ? g_stick[2] : 0.0f, r = fresh ? g_stick[3] : 0.0f;
    if (std::fabs(x) < 0.05f) x = 0;
    if (std::fabs(y) < 0.05f) y = 0;
    if (std::fabs(z) < 0.2f) z = 0;   // the up/down buttons send 0 or about 0.5 / 1
    if (std::fabs(r) < 0.05f) r = 0;
    rc[0] = 100.0f * ((1 - kStickExpo) * x + kStickExpo * x * x * x);
    rc[1] = limitForward(100.0f * ((1 - kStickExpo) * y + kStickExpo * y * y * y), frontDistanceM(now_us));
    rc[2] = 100.0f * z;
    rc[3] = 100.0f * r;
    if (x != 0 || y != 0 || z != 0 || r != 0) {
        if (g_hop && !g_manual) {
            g_manual = true;
            log('I', "manual control: hop timer off");
        }
    }
    return rc[0] != 0 || rc[1] != 0 || rc[2] != 0 || rc[3] != 0;
}

// ESP_LOG line from the log sink -> "L|text" for the app, or false to leave it out (the app shows events, not
// the whole console). Kept: every warning and error; state changes; surface changes; failed API replies.
bool appLine(const char* line, char* out, size_t capacity)
{
    const char* p = line;
    while (*p == '\033') {   // colour codes
        while (*p != '\0' && *p != 'm') ++p;
        if (*p == 'm') ++p;
    }
    const char level = p[0];
    if ((level != 'I' && level != 'W' && level != 'E') || p[1] != ' ' || p[2] != '(') return false;
    const char* close = std::strchr(p, ')');
    if (close == nullptr || close[1] != ' ') return false;
    const char* tag = close + 2;
    const char* colon = std::strstr(tag, ": ");
    if (colon == nullptr) return false;
    const size_t tag_len = size_t(colon - tag);
    const char* msg = colon + 2;
    auto tagIs = [&](const char* t) { return std::strlen(t) == tag_len && std::strncmp(tag, t, tag_len) == 0; };
    if (tagIs(TAG)) return false;   // our own lines are already queued by log()
    char shown = level;
    if (level == 'I') {
        if (tagIs("ApiTask") && std::strncmp(msg, "reply: error", 12) == 0) {
            shown = 'W';
        } else if (!(tagIs("StateManager") && std::strstr(msg, "Transition") != nullptr) &&
                   !(tagIs("ESKF_CORE") && std::strstr(msg, "Surface below") != nullptr) &&
                   !(tagIs("blackbox") && std::strstr(msg, "saved") != nullptr)) {
            return false;
        }
    }
    int n = std::snprintf(out, capacity, "%c|%.*s", shown, int(std::strcspn(msg, "\r\n")), msg);
    return n > 2;
}

void tick(int64_t now_us, uint32_t ticks)
{
    // Commands from the app
    char cmd[kCmdLen];
    while (g_cmd_queue != nullptr && xQueueReceive(g_cmd_queue, cmd, 0) == pdTRUE) {
        handleCommand(cmd, now_us);
    }

    const FlightState s = state();
    const bool up = airborne(s);
    if (s != FlightState::IDLE_GROUND && s != FlightState::IDLE_HELD) g_takeoff_pending = false;
    if (up && !airborne(static_cast<FlightState>(g_last_state))) g_flight_start_us = now_us;
    if (!up && s != FlightState::LANDING) {
        if (g_hop && airborne(static_cast<FlightState>(g_last_state))) g_hop = false;
        g_flight_start_us = 0;
    }
    g_last_state = static_cast<uint8_t>(s);

    // Link watchdog: the app's heartbeat stopped while flying -> land
    const bool link = linkOk(now_us);
    if (!link && g_link_was_ok && up) {
        log('W', "auto land: link lost");
        if (!g_sdk_sent) { inject("command"); g_sdk_sent = true; }
        inject("land");
    }
    g_link_was_ok = link;
    {
        const bool fresh = g_stick_us != 0 && (now_us - g_stick_us) < int64_t(kStickStaleMs) * 1000;
        const float none[4] = {0, 0, 0, 0};
        blackbox::noteSticks(fresh ? g_stick : none, link);
    }

    // Sticks, while flying
    if (s == FlightState::FLYING && ticks % kRcEveryTicks == 0) {
        float rc[4];
        const bool moving = link && sticksToRc(now_us, rc);
        if (moving || g_rc_active) {
            char line[kCmdLen];
            if (!moving) rc[0] = rc[1] = rc[2] = rc[3] = 0;
            std::snprintf(line, sizeof(line), "rc %.0f %.0f %.0f %.0f", double(rc[0]), double(rc[1]),
                          double(rc[2]), double(rc[3]));
            inject(line);
            g_rc_active = moving;
        }
    } else if (s != FlightState::FLYING) {
        g_rc_active = false;
    }

    // The hop: the asked height once up, then land after the hover time unless the pilot took over
    if (g_hop && s == FlightState::FLYING && !g_manual) {
        if (!g_height_done) {
            g_height_done = true;
            const int cm = int(std::lround((g_alt - limits::kAutoTakeoffTargetAltitudeM) * 100.0f));
            if (std::abs(cm) >= 20) {
                char line[kCmdLen];
                std::snprintf(line, sizeof(line), "%s %d", cm > 0 ? "up" : "down", std::abs(cm));
                inject(line);
            }
        }
        if (g_flight_start_us != 0 && (now_us - g_flight_start_us) > int64_t(g_hover_s * 1e6f)) {
            log('I', "hop complete: landing");
            inject("land");
            g_hop = false;
        }
    }

    // Log lines for the app
    char raw[log_sink::kMaxLineBytes], out[kLogLen];
    for (int i = 0; i < 8 && log_sink::takeAppLine(raw, sizeof(raw)) > 0; i++) {
        if (appLine(raw, out, sizeof(out))) pushLog(out);
    }
}

void task(void*)
{
    TickType_t wake = xTaskGetTickCount();
    bool ble_started = false;
    for (uint32_t ticks = 0;; ticks++) {
        // Bluetooth after the WiFi has joined (or 12 s): a phone connecting at once took the shared radio and the
        // WiFi never got through its login (2026-12-17)
        if (!ble_started && (wifiHasAddress() || ticks * kTickMs > 12000)) {
            ble_started = true;
            startBle();
        }
        tick(esp_timer_get_time(), ticks);
        if (ticks % 5 == 0) bleTick();
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(kTickMs));
    }
}

}  // namespace

const char* manifest()
{
    // Under 512 bytes (one BLE attribute value). Same controls as the firmware before 1.0, so the app is unchanged.
    return "{\"v\":1,\"type\":\"stampfly\",\"name\":\"StampFly\",\"fw\":\"" SF_FORK_VERSION "\","
           "\"heartbeat_ms\":50,\"failsafe_ms\":500,\"sticks\":true,"
           "\"controls\":["
           "{\"id\":\"takeoff\",\"label\":\"Hop\",\"kind\":\"tap\"},"
           "{\"id\":\"land\",\"label\":\"Land\",\"kind\":\"tap\",\"style\":\"warn\"},"
           "{\"id\":\"kill\",\"label\":\"Kill\",\"kind\":\"hold\",\"style\":\"danger\"}]}";
}

void command(const char* text)
{
    g_last_cmd_us = esp_timer_get_time();
    if (g_cmd_queue == nullptr) return;
    char item[kCmdLen];
    std::strncpy(item, text, kCmdLen - 1);
    item[kCmdLen - 1] = '\0';
    item[std::strcspn(item, "\r\n")] = '\0';
    xQueueSend(g_cmd_queue, item, 0);
}

void setConnected(bool connected)
{
    g_connected = connected;
    if (!connected) g_last_cmd_us = 0;
    log(connected ? 'I' : 'W', connected ? "phone connected" : "phone disconnected");
}

size_t telemetry(char* out, size_t capacity)
{
    const int64_t now_us = esp_timer_get_time();
    const SystemMode mode = system_mode.latest();
    const FlightState s = static_cast<FlightState>(mode.state);
    const StateEstimate est = estimate_state.latest();
    const SensorSnapshot snap = sensor_snapshot.latest();
    const ControllerStatus ctrl = controller_status.latest();

    const char* name = "INIT";
    if (s == FlightState::IDLE_GROUND || s == FlightState::IDLE_HELD) name = g_takeoff_pending ? "PREP" : "PARK";
    else if (airborne(s)) name = "FLY";
    else if (s == FlightState::LANDING) name = "LAND";

    // Attitude from the quaternion [w, x, y, z] (NED body FRD), degrees
    const float w = est.attitude[0], x = est.attitude[1], y = est.attitude[2], z = est.attitude[3];
    const float roll  = std::atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y));
    float sp = 2 * (w * y - z * x);
    sp = sp > 1 ? 1 : (sp < -1 ? -1 : sp);
    const float pitch = std::asin(sp);
    const float yaw   = std::atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
    // Speed over the floor in the body frame (forward, right)
    const float vx = std::cos(yaw) * est.velocity[0] + std::sin(yaw) * est.velocity[1];
    const float vy = -std::sin(yaw) * est.velocity[0] + std::cos(yaw) * est.velocity[1];

    const bool flying = airborne(s) || s == FlightState::LANDING;
    const float ref = flying ? ctrl.reference_altitude_m : g_alt;
    const float ft = (flying && g_flight_start_us != 0) ? float(now_us - g_flight_start_us) * 1e-6f : 0.0f;
    const float front = frontDistanceM(now_us);
    const bool flow_fresh = snap.flow_timestamp != 0 && uint32_t(now_us) - snap.flow_timestamp < 500000;
    const int n = std::snprintf(out, capacity,
        "mode=%s;alt=%.3f;ref=%.2f;bat=%.2f;roll=%.1f;pitch=%.1f;yaw=%.1f;front=%d;ft=%.1f;link=%d;nn=0;"
        "vx=%.2f;vy=%.2f;fq=%d;hold=%d;mem=%u",
        name, double(-est.position[2]), double(ref), double(sensor_power.latest().voltage), double(roll * 57.29578f),
        double(pitch * 57.29578f), double(yaw * 57.29578f), int(front * 1000.0f), double(ft),
        int(linkOk(now_us)), double(vx), double(vy), flow_fresh ? int(snap.flow_squal) : -1,
        int(s == FlightState::FLYING && !g_rc_active), unsigned(heap_caps_get_free_size(MALLOC_CAP_8BIT) / 1024));
    return n < 0 ? 0 : (size_t(n) < capacity ? size_t(n) : capacity - 1);
}

size_t takeLogLine(char* out, size_t capacity)
{
    char item[kLogLen];
    if (g_log_queue == nullptr || xQueueReceive(g_log_queue, item, 0) != pdTRUE) return 0;
    std::strncpy(out, item, capacity - 1);
    out[capacity - 1] = '\0';
    return std::strlen(out);
}

void log(char level, const char* format, ...)
{
    char line[kLogLen];
    line[0] = level;
    line[1] = '|';
    va_list args;
    va_start(args, format);
    std::vsnprintf(line + 2, sizeof(line) - 2, format, args);
    va_end(args);
    if (level == 'E') ESP_LOGE(TAG, "%s", line + 2);
    else if (level == 'W') ESP_LOGW(TAG, "%s", line + 2);
    else ESP_LOGI(TAG, "%s", line + 2);
    pushLog(line);
}

void start()
{
    g_cmd_queue = xQueueCreate(kCmdSlots, kCmdLen);
    g_log_queue = xQueueCreate(kLogSlots, kLogLen);
    xTaskCreatePinnedToCore(task, "RoboLinkTask", 4096, nullptr, 7, nullptr, 0);
}

}  // namespace robolink
}  // namespace sf

extern "C" void sf_robolink_command(const char* text)
{
    sf::robolink::g_connected = true;   // SILS: a scenario line stands for a connected phone
    sf::robolink::command(text);
}
