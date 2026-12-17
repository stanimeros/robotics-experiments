/*
 * SPDX-License-Identifier: MIT
 * Part of stampfly-neural-pilot, on top of StampFly Ecosystem (vehicle firmware).
 */
/**
 * @file blackbox.cpp
 * @brief Flight recorder (see blackbox.hpp)
 *
 * Writing flash in flight: an ERASE stalls both cores for tens of ms (37 ms measured by StampFly Ecosystem,
 * see log.blackbox.enable in params.cpp); programming one 256-byte page stalls them under a millisecond. So
 * each flight goes into its own slot of the `blackbox` partition that was erased while parked, one page at a
 * time; the events and the rest of the header follow after landing. The header's fixed part and the flight number
 * are written at arming (flash bits only go 1 -> 0, so the counts are added in the same bytes after landing): a
 * flight that loses power keeps its samples and its number (samples, events, data bytes stay 0xFFFFFFFF;
 * tools/pull_blackbox.py reads up to the first erased bytes), and the boot scan counts it, so it is not the slot
 * erased next (v11 erased such flights at the next boot, 2026-12-17).
 *
 * Slot layout (format v12, little endian), decoded by tools/pull_blackbox.py:
 *   0      Header, 64 bytes: "SFBB", u16 version = 12, u16 sample bytes, u16 Hz, u16 0, u32 flight number,
 *          u32 samples, u32 events, u32 data bytes (from 256), u32 free heap at arming [bytes], char fw[16], 16 bytes 0
 *   256    Samples (Sample, below), then the events: u32 t_ms, u8 length, text (no terminator)
 */
#include "blackbox.hpp"

#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#ifdef ESP_PLATFORM
#include "esp_partition.h"
#endif

#include "data_types.hpp"
#include "flight_state.hpp"
#include "params.hpp"
#include "topics.hpp"

namespace sf {
namespace blackbox {

namespace {

const char* TAG = "blackbox";

constexpr uint32_t kHz         = 25;
constexpr size_t   kEventSlots = 48;   // the last 48 events of a flight (RAM: 4 KB)
constexpr size_t   kEventText  = 80;
constexpr uint32_t kAfterMs    = 1500;   // keeps recording this long after the motors stop
constexpr uint32_t kSlotBytes  = 256 * 1024;   // one flight: about 3 minutes at 25 Hz
constexpr uint32_t kDataStart  = 256;          // the header's page

struct __attribute__((packed)) Sample {
    uint32_t t_ms;                       // since the record started (at arming)
    uint8_t  state;                      // FlightState
    uint8_t  flags;                      // 1 ToF valid, 2 app link alive, 4 front ToF valid
    int16_t  alt_mm, ref_mm;             // estimated height (above what is below), its target
    int16_t  below_mm, front_mm;         // raw downward / forward ToF
    int16_t  baro_mm, surface_mm;        // barometric height (floor zero), sum of furniture shifts
    int16_t  vz_mms, vx_mms, vy_mms;     // climb speed; speed forward, right (body)
    int16_t  roll_cd, pitch_cd, yaw_cd;  // 0.01 deg
    int16_t  p_dds, q_dds, r_dds;        // 0.1 deg/s
    int16_t  az_cms2;                    // specific force along body z, cm/s^2 (about -981 hovering)
    uint8_t  motor[4];                   // duty x 250: FR, RR, RL, FL (MotorOutput order M1-M4)
    int8_t   stick[4];                   // app sticks x 100: right, forward, up, turn
    int16_t  flow_dx, flow_dy;           // floor sensor counts
    uint8_t  flow_q;
    uint16_t vbat_mv;
    uint16_t ctrl_period_ds;             // ControlTask: longest wake-to-wake interval in the last 40-80 ms, 0.1 ms (2.5 normal)
    uint16_t ctrl_busy_ds;               // ControlTask: longest busy time in the last 40-80 ms, 0.1 ms
    uint16_t imu_period_ds;              // ImuTask: longest wake-to-wake interval in the last 40-80 ms, 0.1 ms
};
static_assert(sizeof(Sample) == 59, "the decoder (tools/pull_blackbox.py) expects 59 bytes");

struct __attribute__((packed)) Header {
    char     magic[4];
    uint16_t version, sample_bytes, hz, zero;
    uint32_t flight, samples, events, data_bytes, heap;
    char     fw[16];
    uint8_t  spare[16];
};
static_assert(sizeof(Header) == 64, "header must be 64 bytes");

struct Event {
    uint32_t t_ms;
    char     text[kEventText];
};

Event    g_events[kEventSlots];
std::atomic<uint32_t> g_event_count{0};
int64_t  g_start_us  = 0;
bool     g_recording = false;
uint32_t g_heap      = 0;
std::atomic<bool> g_busy{false};   // erasing or finishing a slot: a takeoff waits
std::atomic<uint32_t> g_loops{0};      // recorder loop passes (CLI `bb`: is it running?)
std::atomic<int64_t>  g_last_loop_us{0};
float    g_sticks[4] = {0, 0, 0, 0};
volatile bool g_link = false;

int16_t clamp16(float v)
{
    if (!std::isfinite(v)) return 0;
    return int16_t(v > 32767.0f ? 32767.0f : (v < -32768.0f ? -32768.0f : v));
}

Sample makeSample(int64_t now_us)
{
    const SystemMode mode = system_mode.latest();
    const StateEstimate est = estimate_state.latest();
    const SensorSnapshot snap = sensor_snapshot.latest();
    const ControllerStatus ctrl = controller_status.latest();
    const MotorOutput motor = actuator_motor.latest();
    const PowerData power = sensor_power.latest();
    const LoopTiming ctrl_loop = control_loop_timing.latest();
    const LoopTiming imu_loop = imu_loop_timing.latest();

    Sample s = {};
    s.t_ms  = uint32_t((now_us - g_start_us) / 1000);
    s.state = mode.state;
    const bool front_ok = snap.tof_front_status == 0 && snap.tof_front_distance > 0.0f;
    s.flags = uint8_t((snap.tof_valid ? 1 : 0) | (g_link ? 2 : 0) | (front_ok ? 4 : 0));
    s.alt_mm     = clamp16(-est.position[2] * 1000.0f);
    s.ref_mm     = clamp16(ctrl.reference_altitude_m * 1000.0f);
    s.below_mm   = clamp16(snap.tof_distance * 1000.0f);
    s.front_mm   = clamp16(front_ok ? snap.tof_front_distance * 1000.0f : 0.0f);
    s.baro_mm    = clamp16(snap.baro_height * 1000.0f);
    s.surface_mm = clamp16(est.surface_shift * 1000.0f);
    const float w = est.attitude[0], x = est.attitude[1], y = est.attitude[2], z = est.attitude[3];
    const float roll = std::atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y));
    float sp = 2 * (w * y - z * x);
    const float pitch = std::asin(sp > 1 ? 1 : (sp < -1 ? -1 : sp));
    const float yaw = std::atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
    s.vz_mms = clamp16(-est.velocity[2] * 1000.0f);
    s.vx_mms = clamp16((std::cos(yaw) * est.velocity[0] + std::sin(yaw) * est.velocity[1]) * 1000.0f);
    s.vy_mms = clamp16((-std::sin(yaw) * est.velocity[0] + std::cos(yaw) * est.velocity[1]) * 1000.0f);
    s.roll_cd  = clamp16(roll * 5729.578f);
    s.pitch_cd = clamp16(pitch * 5729.578f);
    s.yaw_cd   = clamp16(yaw * 5729.578f);
    s.p_dds = clamp16(est.angular_rate[0] * 572.9578f);
    s.q_dds = clamp16(est.angular_rate[1] * 572.9578f);
    s.r_dds = clamp16(est.angular_rate[2] * 572.9578f);
    s.az_cms2 = clamp16(est.specific_force[2] * 100.0f);
    for (int i = 0; i < 4; i++) {
        const float d = motor.duty[i] * 250.0f;
        s.motor[i] = uint8_t(d < 0 ? 0 : (d > 250 ? 250 : d));
        s.stick[i] = int8_t(g_sticks[i] * 100.0f);
    }
    s.flow_dx = snap.flow_dx;
    s.flow_dy = snap.flow_dy;
    s.flow_q  = snap.flow_squal;
    s.vbat_mv = uint16_t(power.voltage > 0 ? power.voltage * 1000.0f : 0);
    auto ds = [](uint32_t us) { return uint16_t(us / 100 > 65535 ? 65535 : us / 100); };
    s.ctrl_period_ds = ds(ctrl_loop.recent_period_max_us);
    s.ctrl_busy_ds   = ds(ctrl_loop.recent_busy_max_us);
    s.imu_period_ds  = ds(imu_loop.recent_period_max_us);
    return s;
}

#ifdef ESP_PLATFORM

const esp_partition_t* g_part = nullptr;
uint32_t g_slots       = 0;
uint32_t g_slot        = 0;    // the slot of the next (or current) flight
uint32_t g_flight      = 1;    // its number
bool     g_slot_ready  = false;
uint32_t g_pos         = 0;    // write position in the slot, from kDataStart
uint32_t g_samples     = 0;
bool     g_full        = false;
uint8_t  g_page[256];
size_t   g_page_fill   = 0;

uint32_t slotStart(uint32_t slot) { return slot * kSlotBytes; }

void writeData(const void* data, size_t len)
{
    const uint8_t* p = static_cast<const uint8_t*>(data);
    while (len > 0) {
        const size_t take = len < sizeof(g_page) - g_page_fill ? len : sizeof(g_page) - g_page_fill;
        std::memcpy(g_page + g_page_fill, p, take);
        g_page_fill += take, p += take, len -= take;
        if (g_page_fill == sizeof(g_page)) {   // one page program: well under a millisecond of stall
            esp_partition_write(g_part, slotStart(g_slot) + kDataStart + g_pos, g_page, sizeof(g_page));
            g_pos += sizeof(g_page);
            g_page_fill = 0;
        }
    }
}

void flushData()
{
    if (g_page_fill == 0) return;
    esp_partition_write(g_part, slotStart(g_slot) + kDataStart + g_pos, g_page, g_page_fill);
    g_pos += uint32_t(g_page_fill);
    g_page_fill = 0;
}

// Newest flight on the partition -> the next slot and flight number; erase that slot (parked: the stall is harmless)
void prepareNextSlot(bool scan)
{
    if (scan) {
        uint32_t newest = 0, newest_slot = g_slots - 1;
        for (uint32_t i = 0; i < g_slots; i++) {
            Header h;
            if (esp_partition_read(g_part, slotStart(i), &h, sizeof(h)) == ESP_OK && std::memcmp(h.magic, "SFBB", 4) == 0 &&
                h.flight != 0xFFFFFFFF && h.flight > newest) {
                newest = h.flight, newest_slot = i;
            }
        }
        g_flight = newest + 1;
        g_slot = (newest_slot + 1) % g_slots;
    }
    g_busy.store(true);
    const int64_t t0 = esp_timer_get_time();
    g_slot_ready = esp_partition_erase_range(g_part, slotStart(g_slot), kSlotBytes) == ESP_OK;
    g_busy.store(false);
    ESP_LOGI(TAG, "flight %u goes to slot %u (erased in %.1f s)", unsigned(g_flight), unsigned(g_slot),
             double(esp_timer_get_time() - t0) * 1e-6);
}

// The header's fixed part; the counts stay 0xFFFFFFFF (erased) until landing
Header fixedHeader()
{
    Header h;
    std::memset(&h, 0, sizeof(h));
    std::memcpy(h.magic, "SFBB", 4);
    h.version = 12, h.sample_bytes = sizeof(Sample), h.hz = kHz;
    h.flight = g_flight;
    h.samples = h.events = h.data_bytes = h.heap = 0xFFFFFFFF;
    std::strncpy(h.fw, SF_FORK_VERSION, sizeof(h.fw) - 1);
    return h;
}

void startFlight()
{
    g_pos = 0, g_samples = 0, g_full = false, g_page_fill = 0;
    if (!g_slot_ready) {
        ESP_LOGW(TAG, "slot not ready: this flight is not recorded");
        return;
    }
    const Header h = fixedHeader();   // one 64-byte write: well under a millisecond
    esp_partition_write(g_part, slotStart(g_slot), &h, sizeof(h));
}

void addSample(const Sample& s)
{
    if (!g_slot_ready || g_full) return;
    if (kDataStart + g_pos + g_page_fill + sizeof(Sample) > kSlotBytes - kEventSlots * (5 + kEventText)) {
        g_full = true;   // leaves room for the events
        ESP_LOGW(TAG, "slot full: the rest of this flight is not recorded");
        return;
    }
    writeData(&s, sizeof(s));
    g_samples++;
}

void finishFlight()
{
    if (!g_slot_ready) return;
    g_busy.store(true);
    const uint32_t total = g_event_count.load();
    const uint32_t first = total > kEventSlots ? total - kEventSlots : 0;
    for (uint32_t i = first; i < total; i++) {
        const Event& e = g_events[i % kEventSlots];
        const uint8_t len = uint8_t(strnlen(e.text, kEventText));
        writeData(&e.t_ms, 4);
        writeData(&len, 1);
        writeData(e.text, len);
    }
    flushData();
    Header h = fixedHeader();   // same bytes as at arming, plus the counts (bits 1 -> 0 only)
    h.samples = g_samples, h.events = total - first, h.heap = g_heap, h.data_bytes = g_pos;
    esp_partition_write(g_part, slotStart(g_slot), &h, sizeof(h));
    ESP_LOGI(TAG, "flight %u saved: %.1f s, %u events", unsigned(g_flight), double(g_samples) / kHz, unsigned(h.events));
    g_slot = (g_slot + 1) % g_slots;
    g_flight++;
    g_busy.store(false);
    prepareNextSlot(false);
}

bool initStorage()
{
    g_part = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, "blackbox");
    if (g_part == nullptr) {
        ESP_LOGE(TAG, "no blackbox partition (partitions.csv): flights are not recorded");
        return false;
    }
    g_slots = uint32_t(g_part->size / kSlotBytes);
    prepareNextSlot(true);
    return true;
}

#else   // SILS host: counted, not written (the SILS flight log records everything)

uint32_t g_samples = 0;
void startFlight() { g_samples = 0; }
void addSample(const Sample&) { g_samples++; }
void finishFlight()
{
    ESP_LOGI(TAG, "flight recorded: %.1f s, %u events (not saved on the host)", double(g_samples) / kHz,
             unsigned(g_event_count.load()));
}
bool initStorage() { return true; }

#endif

void task(void*)
{
    vTaskDelay(pdMS_TO_TICKS(2000));
    initStorage();
    ESP_LOGI(TAG, "free memory %u KB, lowest since boot %u KB", unsigned(heap_caps_get_free_size(MALLOC_CAP_8BIT) / 1024),
             unsigned(heap_caps_get_minimum_free_size(MALLOC_CAP_8BIT) / 1024));
    int64_t landed_us = 0;
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        const int64_t now_us = esp_timer_get_time();
        const bool armed = system_mode.latest().armed;
        g_loops.fetch_add(1), g_last_loop_us.store(now_us);
        if (armed && !g_recording) {
            g_recording = true, g_start_us = now_us, landed_us = 0;
            g_event_count.store(0);
            g_heap = uint32_t(heap_caps_get_free_size(MALLOC_CAP_8BIT));
            startFlight();
        }
        if (!armed && !g_recording) {   // the PID's landing persist (params::request_save): a takeoff waits for it
            g_busy.store(true);
            if (params::save_if_requested()) ESP_LOGI(TAG, "learned parameters saved (parked)");
            g_busy.store(false);
        }
        if (g_recording) {
            addSample(makeSample(now_us));
            if (armed) landed_us = 0;
            else if (landed_us == 0) landed_us = now_us;
            else if (now_us - landed_us > int64_t(kAfterMs) * 1000) {
                g_recording = false;
                finishFlight();
            }
        }
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(1000 / kHz));
    }
}

}  // namespace

void event(const char* line)
{
    if (!g_recording) return;
    const uint32_t i = g_event_count.fetch_add(1);
    Event& e = g_events[i % kEventSlots];
    e.t_ms = uint32_t((esp_timer_get_time() - g_start_us) / 1000);
    std::strncpy(e.text, line, kEventText - 1);
    e.text[kEventText - 1] = '\0';
}

void noteSticks(const float sticks[4], bool link)
{
    std::memcpy(g_sticks, sticks, sizeof(g_sticks));
    g_link = link;
}

bool saving()
{
    return g_busy.load();
}

#ifdef ESP_PLATFORM
bool slotInfo(uint32_t slot, uint32_t* flight, uint32_t* bytes, bool* finished)
{
    if (g_part == nullptr || slot >= g_slots) return false;
    Header h;
    if (esp_partition_read(g_part, slotStart(slot), &h, sizeof(h)) != ESP_OK) return false;
    const bool ours = std::memcmp(h.magic, "SFBB", 4) == 0 && h.version >= 12;
    *finished = ours && h.data_bytes != 0xFFFFFFFF;
    if (*finished) {
        *flight = h.flight, *bytes = kDataStart + h.data_bytes;
        return true;
    }
    // Not finished: a flight that lost power (samples, its number in v12) or an empty slot. Its length: up to the
    // first erased page (slot == g_slot while recording is the flight in progress: left out).
    if (slot == g_slot) return false;
    if (!ours) {   // must start like one of our flights: older firmware left other data in this flash (2026-12-17)
        Sample first;
        if (esp_partition_read(g_part, slotStart(slot) + kDataStart, &first, sizeof(first)) != ESP_OK) return false;
        if (first.t_ms > 1000 || first.state > 7 || first.flags > 7 || first.vbat_mv > 5000) return false;
    }
    uint32_t pos = kDataStart;
    uint8_t page[256];
    while (pos < kSlotBytes) {
        if (esp_partition_read(g_part, slotStart(slot) + pos, page, sizeof(page)) != ESP_OK) break;
        bool erased = true;
        for (uint8_t b : page) erased &= b == 0xFF;
        if (erased) break;
        pos += sizeof(page);
    }
    if (pos == kDataStart) return false;
    *flight = ours ? h.flight : 0, *bytes = pos;
    return true;
}

bool readSlot(uint32_t slot, uint32_t offset, void* out, size_t len)
{
    return g_part != nullptr && slot < g_slots && offset + len <= kSlotBytes &&
           esp_partition_read(g_part, slotStart(slot) + offset, out, len) == ESP_OK;
}

uint32_t slotCount()
{
    return g_slots;
}

void printStatus()
{
    const uint32_t loops = g_loops.load();
    const int64_t age_ms = loops ? (esp_timer_get_time() - g_last_loop_us.load()) / 1000 : -1;
    std::printf("recorder: %s (loop passes %lu, last %lld ms ago), slot %lu of %lu %s, next flight %lu%s%s\n",
                loops && age_ms < 500 ? "running" : "NOT RUNNING", (unsigned long)loops, (long long)age_ms,
                (unsigned long)g_slot, (unsigned long)g_slots, g_slot_ready ? "ready" : "NOT READY", (unsigned long)g_flight,
                g_recording ? ", recording" : "", g_busy.load() ? ", saving" : "");
    uint32_t n = 0;
    for (uint32_t i = 0; i < g_slots; i++) {
        uint32_t flight = 0, bytes = 0;
        bool finished = false;
        if (!slotInfo(i, &flight, &bytes, &finished)) continue;
        std::printf("  slot %2lu: flight %lu, %lu bytes, %s\n", (unsigned long)i, (unsigned long)flight,
                    (unsigned long)bytes, finished ? "finished" : "not finished (lost power?)");
        n++;
    }
    std::printf("flights : %lu saved (bb get <slot>)\n", (unsigned long)n);
}

bool printSlot(uint32_t slot)
{
    uint32_t flight = 0, bytes = 0;
    bool finished = false;
    if (!slotInfo(slot, &flight, &bytes, &finished)) return false;
    static const char kB64[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    static uint8_t in[57 * 16];      // static: the CLI task's stack is small
    static char    line[77];
    std::printf("BB %lu %lu %lu\n", (unsigned long)slot, (unsigned long)flight, (unsigned long)bytes);
    for (uint32_t pos = 0; pos < bytes;) {
        const uint32_t take = bytes - pos < sizeof(in) ? bytes - pos : sizeof(in);
        if (!readSlot(slot, pos, in, take)) break;
        for (uint32_t i = 0; i < take; i += 57) {   // 57 bytes -> one 76-character line
            const uint32_t n = take - i < 57 ? take - i : 57;
            size_t o = 0;
            for (uint32_t j = 0; j < n; j += 3) {
                const uint32_t b0 = in[i + j], b1 = j + 1 < n ? in[i + j + 1] : 0, b2 = j + 2 < n ? in[i + j + 2] : 0;
                const uint32_t v = b0 << 16 | b1 << 8 | b2;
                line[o++] = kB64[v >> 18 & 63];
                line[o++] = kB64[v >> 12 & 63];
                line[o++] = j + 1 < n ? kB64[v >> 6 & 63] : '=';
                line[o++] = j + 2 < n ? kB64[v & 63] : '=';
            }
            line[o] = '\0';
            std::printf("%s\n", line);
        }
        pos += take;
    }
    std::printf("BB END\n");
    return true;
}
#else
void printStatus()
{
    std::printf("recorder: %s (loop passes %lu), %s\n", g_loops.load() ? "running" : "NOT RUNNING",
                (unsigned long)g_loops.load(), g_recording ? "recording" : "parked");
}
bool printSlot(uint32_t) { return false; }   // SILS: not saved on the host
#endif

void start()
{
    ESP_LOGI(TAG, "free memory at start %u KB", unsigned(heap_caps_get_free_size(MALLOC_CAP_8BIT) / 1024));
    // Priority 7 (was 4). On battery boots the recorder never reached its loop in 1.0.0-1.0.2: it hung starting the
    // web server (removed); 1.0.2's CLI `bb` showed storage ready and 0 loop passes (2026-12-17)
    const BaseType_t ok = xTaskCreatePinnedToCore(task, "BlackboxTask", 4096, nullptr, 7, nullptr, 0);
    if (ok != pdPASS) ESP_LOGE(TAG, "recorder task not created: flights are not recorded");
}

}  // namespace blackbox
}  // namespace sf
