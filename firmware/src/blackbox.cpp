// Black box flight recorder.
//
// The 400 Hz loop records a 64-byte sample at 25 Hz into a RAM ring, always. Log lines go to a
// second ring. Each flight (from 5 s before takeoff to 2 s after it ends) is saved to the flash
// "spiffs" partition, which this firmware does not use otherwise. Saving happens only on the
// ground: writing flash stalls both CPU cores, which the flight loop must never see. Takeoff is
// refused while a save runs. Old flights are overwritten when the partition is full.
//
// Fast tilt burst: one per flight, 2 s at 200 Hz of rates, angles, motors and sticks, starting 0.3 s before
// the first roll/pitch/yaw stick move (after 3 s in the air). For fitting the tilt dynamics, which happen
// in 10-30 ms and fall between the 25 Hz samples. Stored after the events; the header says how many.
//
// Download over WiFi while parked (needs src/secrets.h), from the Mac:
//   python3 tools/pull_blackbox.py
//   GET http://stampfly.local/            -> {"fw":..., "flights":[{"seq":3,"samples":...,"events":...,"bytes":...}]}
//   GET http://stampfly.local/flight?seq=3 -> raw record: header, samples, events, fast burst (format below)
#include "blackbox.hpp"
#include <Arduino.h>
#include <esp_heap_caps.h>
#include <esp_partition.h>
#include "flight_control.hpp"
#include "rc.hpp"
#include "sensor.hpp"
#include "baro.hpp"
#include "nn_pilot.hpp"
#include "height_est.hpp"

#define SAMPLE_DIVIDER 16     // 400 Hz / 16 = 25 Hz: about 60 s fits in RAM (longer flights keep the last 60 s)
#define SAMPLE_HZ      (400 / SAMPLE_DIVIDER)
#define PREROLL_S      5      // keep this much from before takeoff (covers the calibration)
#define TAIL_MS        2000   // and this much after the flight ends
#define EVENT_BYTES    6144
#define RING_MAX       (192 * 1024)
#define HEAP_RESERVE   (80 * 1024)  // left for WiFi and BLE
#define SECTOR         4096
#define BB_MAGIC       0x42424653u  // "SFBB"
#define BB_VERSION     7  // 2: + below_cm, sr (34 bytes). 3: + accel, barometer, raw ToF mm (48). 4: + height NN (52).
                          // 5: pilot network (4 outputs) + slowest loop (56)
                          // 6: the second height estimate, the flying climb speed, mean upward push (64)
                          // 7: as 6, a fresh start from fw 0.9.5 on

// Keep in sync with tools/pull_blackbox.py
struct __attribute__((packed)) Sample {
    uint32_t t_ms;
    uint8_t mode;
    uint8_t flags;                  // bit0: phone link ok, bit1: under-voltage, bit2: pilot network self-test ok
    int16_t roll, pitch, yaw;       // deg * 100
    int16_t p, q, r;                // body rates, deg/s * 10
    int16_t alt_mm, ref_mm;         // altitude estimate and target
    uint16_t vbat_mv;
    uint8_t m_fr, m_fl, m_rr, m_rl; // motor duty * 255
    int8_t sx, sy, sz;              // pilot sticks * 100
    uint8_t front_cm;               // front ToF, capped at 255
    uint8_t below_cm;               // bottom ToF raw (Clearance), capped at 255: alt_mm is room height
    int8_t sr;                      // turn button * 100
    int16_t ax, ay, az;             // accelerometer, g * 1000 (body frame, filtered)
    uint16_t baro;                  // pressure: (Pa - 80000) * 2, 0 = no barometer
    int16_t baro_c;                 // barometer temperature, deg C * 100
    uint16_t below_mm, front_mm;    // raw ToF readings, mm (0 = no reading)
    int8_t nn[4];                   // pilot network (shadow) outputs * 100: thrust, roll, pitch, yaw push
    uint16_t nn_us;                 // its forward pass time, microseconds
    uint16_t loop_max_us;           // slowest loop body since the previous sample (> 2500: a lost timer tick)
    int16_t est_mm, est_mm_s;       // second height estimate and climb speed (height_est.cpp, not flown on)
    int16_t vz_mm_s;                // climb speed the PID uses (Alt_velocity)
    int16_t push_mg;                // mean upward push since the previous sample, g * 1000
};
static_assert(sizeof(Sample) == 64, "sample must stay 64 bytes");

struct __attribute__((packed)) Header {
    uint32_t magic;
    uint16_t version, sample_size, rate_hz, flags;  // flags bit0: start of flight was cut (ring too small)
    uint32_t seq, n_samples, events_len, t0_ms;
    char fw[16];
    uint16_t fast_size, fast_rate;  // fast tilt burst: sample size, Hz (0 in records without one)
    uint32_t fast_n, fast_t0_ms;    // samples, millis() of the first one
    uint32_t fast_t1_ms;            // millis() of the last one (the loop is slower than nominal: use t0..t1)
    uint8_t reserved[4];
};
static_assert(sizeof(Header) == 64, "header must stay 64 bytes");


static Sample *Ring       = nullptr;
static uint32_t Ring_cap  = 0;           // samples
static volatile uint32_t Head = 0;       // samples written since boot
static volatile bool Paused   = false;   // no recording while the ring is being saved

// Fast tilt burst (see top). Keep in sync with tools/pull_blackbox.py
#define FAST_DIV 2                    // 400 Hz / 2 = 200 Hz
#define FAST_HZ  (400 / FAST_DIV)
#define FAST_N   400                  // 2 s
#define FAST_PRE 60                   // 0.3 s before the stick move
struct __attribute__((packed)) Fast {
    int16_t p, q, r;                  // body rates, deg/s * 10
    int16_t roll, pitch;              // deg * 100
    uint8_t m_fr, m_fl, m_rr, m_rl;   // motor duty * 255
    int8_t sx, sy, sr;                // sticks * 100: roll, pitch, yaw
    uint8_t mode;
};
static_assert(sizeof(Fast) == 18, "fast sample must stay 18 bytes");
static Fast *Fast_buf = nullptr;
static volatile uint32_t Fast_head = 0;               // samples written since the flight started
static volatile uint32_t Fast_end  = UINT32_MAX;      // burst complete when Fast_head reaches this
static volatile uint32_t Fast_t0   = 0;               // millis() of the burst's first sample
static volatile uint32_t Fast_t1   = 0;               // and of its last
static volatile uint32_t Fast_trig_ms = 0;            // millis() at the stick move
static volatile bool Fast_armed    = false;

static char Events[EVENT_BYTES];
static uint32_t Ev_head = 0;             // bytes written since boot
static portMUX_TYPE Ev_mux = portMUX_INITIALIZER_UNLOCKED;

static const esp_partition_t *Part = nullptr;
static uint32_t Next_off = 0, Next_seq = 1;
static volatile bool Saving = false, Serving = false;

static inline int16_t clamp16(float v) { return (int16_t)constrain(v, -32768.0f, 32767.0f); }
static inline uint8_t duty8(float d) { return (uint8_t)constrain(d * 255.0f, 0.0f, 255.0f); }
static inline int8_t stick8(float s) { return (int8_t)constrain(s * 100.0f, -100.0f, 100.0f); }

static bool flying(void) {
    uint8_t m = Mode;
    return m == FLIGHT_MODE || m == AUTO_LANDING_MODE || m == FLIP_MODE;
}

static void fast_sample(void) {
    static uint8_t div    = 0;
    static uint16_t ticks = 0;  // fast samples since takeoff
    if (!Fast_buf || Paused || ++div < FAST_DIV) return;
    div   = 0;
    ticks = Mode == FLIGHT_MODE ? (ticks < 65535 ? ticks + 1 : ticks) : 0;
    if (!Fast_armed && Fast_end == UINT32_MAX) return;  // not armed for this flight
    if (Fast_head >= Fast_end) return;                   // burst done: keep it
    Fast &f = Fast_buf[Fast_head % FAST_N];
    f.p     = clamp16(Roll_rate * RAD_TO_DEG * 10.0f);
    f.q     = clamp16(Pitch_rate * RAD_TO_DEG * 10.0f);
    f.r     = clamp16(Yaw_rate * RAD_TO_DEG * 10.0f);
    f.roll  = clamp16(Roll_angle * RAD_TO_DEG * 100.0f);
    f.pitch = clamp16(Pitch_angle * RAD_TO_DEG * 100.0f);
    f.m_fr  = duty8(FrontRight_motor_duty);
    f.m_fl  = duty8(FrontLeft_motor_duty);
    f.m_rr  = duty8(RearRight_motor_duty);
    f.m_rl  = duty8(RearLeft_motor_duty);
    f.sx    = stick8(Stick_input[0]);
    f.sy    = stick8(Stick_input[1]);
    f.sr    = stick8(Stick[RUDDER]);
    f.mode  = Mode;
    Fast_head = Fast_head + 1;
    if (Fast_armed && Mode == FLIGHT_MODE && ticks > 3 * FAST_HZ && Fast_head >= FAST_PRE &&
        (fabsf(Stick_input[0]) >= 0.3f || fabsf(Stick_input[1]) >= 0.3f || fabsf(Stick[RUDDER]) >= 0.3f)) {
        Fast_armed   = false;
        Fast_end     = Fast_head + (FAST_N - FAST_PRE);
        Fast_trig_ms = millis();
    }
    if (Fast_head == Fast_end) {
        // Real spacing from the part after the stick move; the 0.3 s before it was recorded at the same rate
        Fast_t1 = millis();
        Fast_t0 = Fast_trig_ms - (uint32_t)((float)(Fast_t1 - Fast_trig_ms) * FAST_PRE / (FAST_N - FAST_PRE - 1));
    }
}

void blackbox_sample(void) {
    fast_sample();
    static uint8_t div = 0;
    if (++div < SAMPLE_DIVIDER) return;
    div = 0;
    if (!Ring || Paused) return;
    Sample &s = Ring[Head % Ring_cap];
    s.t_ms    = millis();
    s.mode    = Mode;
    s.flags   = (rc_isconnected() ? 1 : 0) | (Under_voltage_flag ? 2 : 0) | (Nn_ok ? 4 : 0) | (Nn_active ? 8 : 0);
    s.roll    = clamp16(Roll_angle * RAD_TO_DEG * 100.0f);
    s.pitch   = clamp16(Pitch_angle * RAD_TO_DEG * 100.0f);
    s.yaw     = clamp16(Yaw_angle * RAD_TO_DEG * 100.0f);
    s.p       = clamp16(Roll_rate * RAD_TO_DEG * 10.0f);
    s.q       = clamp16(Pitch_rate * RAD_TO_DEG * 10.0f);
    s.r       = clamp16(Yaw_rate * RAD_TO_DEG * 10.0f);
    s.alt_mm  = clamp16(Altitude2 * 1000.0f);
    s.ref_mm  = clamp16(Alt_ref * 1000.0f);
    s.vbat_mv = (uint16_t)constrain(Voltage * 1000.0f, 0.0f, 65535.0f);
    s.m_fr    = duty8(FrontRight_motor_duty);
    s.m_fl    = duty8(FrontLeft_motor_duty);
    s.m_rr    = duty8(RearRight_motor_duty);
    s.m_rl    = duty8(RearLeft_motor_duty);
    s.sx      = stick8(Stick_input[0]);
    s.sy      = stick8(Stick_input[1]);
    s.sz      = stick8(Stick_input[2]);
    s.front_cm = (uint8_t)constrain(Front_mm / 10, 0, 255);
    s.below_cm = (uint8_t)constrain(Clearance * 100.0f, 0.0f, 255.0f);
    s.sr       = stick8(Stick[RUDDER]);
    s.ax       = clamp16(Accel_x * 1000.0f);
    s.ay       = clamp16(Accel_y * 1000.0f);
    s.az       = clamp16(Accel_z * 1000.0f);
    s.baro     = Baro_pa > 0 ? (uint16_t)constrain((Baro_pa - 80000.0f) * 2.0f, 1.0f, 65535.0f) : 0;
    s.baro_c   = clamp16(Baro_c * 100.0f);
    s.below_mm = (uint16_t)constrain((int)RawRange, 0, 65535);
    s.front_mm = (uint16_t)constrain((int)RawRangeFront, 0, 65535);
    for (int k = 0; k < 4; k++) s.nn[k] = (int8_t)constrain(Nn_out[k] * 100.0f, -100.0f, 100.0f);
    s.nn_us       = Nn_us;
    s.loop_max_us = Loop_max_us;
    Loop_max_us   = 0;
    s.est_mm   = clamp16(Est_height * 1000.0f);
    s.est_mm_s = clamp16(Est_climb * 1000.0f);
    s.vz_mm_s  = clamp16(Alt_velocity * 1000.0f);
    s.push_mg  = clamp16(height_est_push_g() * 1000.0f);
    Head = Head + 1;
}

void blackbox_event(const char *line) {
    char buf[140];
    int n = snprintf(buf, sizeof(buf), "%lu %s\n", (unsigned long)millis(), line);
    if (n <= 0) return;
    if (n >= (int)sizeof(buf)) n = sizeof(buf) - 1;
    portENTER_CRITICAL(&Ev_mux);
    for (int i = 0; i < n; i++) Events[(Ev_head + i) % EVENT_BYTES] = buf[i];
    Ev_head += n;
    portEXIT_CRITICAL(&Ev_mux);
}

bool blackbox_busy(void) { return Saving || Serving; }

// ---------------------------------------------------------------------------
// Flash

static uint32_t round_up(uint32_t n) { return (n + SECTOR - 1) / SECTOR * SECTOR; }

static bool read_header(uint32_t off, Header &h) {
    if (esp_partition_read(Part, off, &h, sizeof(h)) != ESP_OK) return false;
    return h.magic == BB_MAGIC && h.version == BB_VERSION && h.sample_size == sizeof(Sample);
}

static uint32_t record_bytes(const Header &h) {
    return sizeof(Header) + h.n_samples * sizeof(Sample) + h.events_len + h.fast_n * h.fast_size;
}

// Calls fn(offset, header) for every saved flight
template <typename F>
static void for_each_flight(F fn) {
    Header h;
    for (uint32_t off = 0; off + SECTOR <= Part->size;) {
        if (read_header(off, h) && off + record_bytes(h) <= Part->size) {
            fn(off, h);
            off += round_up(record_bytes(h));
        } else {
            off += SECTOR;
        }
    }
}

// Write `len` bytes of a ring that starts at `base` (size `cap`) from logical position `from`
static bool write_ring(uint32_t &off, const uint8_t *base, uint32_t cap, uint32_t from, uint32_t len) {
    while (len > 0) {
        uint32_t i = from % cap, n = min(len, cap - i);
        if (esp_partition_write(Part, off, base + i, n) != ESP_OK) return false;
        off += n;
        from += n;
        len -= n;
    }
    return true;
}

static void save_flight(uint32_t start, uint32_t end, uint32_t ev_start, uint32_t ev_end, bool cut) {
    Header h  = {};
    h.magic   = BB_MAGIC;
    h.version = BB_VERSION;
    h.sample_size = sizeof(Sample);
    h.rate_hz = SAMPLE_HZ;
    h.flags   = cut ? 1 : 0;
    h.seq     = Next_seq;
    h.n_samples  = end - start;
    h.events_len = ev_end - ev_start;
    h.t0_ms   = Ring[start % Ring_cap].t_ms;
    strncpy(h.fw, FW_VERSION, sizeof(h.fw) - 1);
    const bool fast = Fast_buf && Fast_end != UINT32_MAX && Fast_head >= Fast_end;
    if (fast) {
        h.fast_size  = sizeof(Fast);
        h.fast_rate  = FAST_HZ;
        h.fast_n     = FAST_N;
        h.fast_t0_ms = Fast_t0;
        h.fast_t1_ms = Fast_t1;
    }

    uint32_t len = round_up(record_bytes(h));
    if (len > Part->size) return;
    uint32_t off = (Next_off + len <= Part->size) ? Next_off : 0;
    uint32_t t   = millis();

    // Samples and events first, header last: a save cut by a power loss leaves no valid header
    uint32_t w = off + sizeof(Header);
    bool ok = esp_partition_erase_range(Part, off, len) == ESP_OK &&
              write_ring(w, (const uint8_t *)Ring, Ring_cap * sizeof(Sample), start * sizeof(Sample),
                         h.n_samples * sizeof(Sample)) &&
              write_ring(w, (const uint8_t *)Events, EVENT_BYTES, ev_start, h.events_len) &&
              (!fast || write_ring(w, (const uint8_t *)Fast_buf, FAST_N * sizeof(Fast),
                                   (Fast_end - FAST_N) * sizeof(Fast), FAST_N * sizeof(Fast))) &&
              esp_partition_write(Part, off, &h, sizeof(h)) == ESP_OK;
    if (!ok) {
        link_log('E', "black box: flash write failed");
        return;
    }
    Next_off = off + len;
    Next_seq++;
    link_log('I', "black box: flight %lu saved (%.0f s, %lu KB, %lu ms%s)", (unsigned long)h.seq,
             h.n_samples / (float)SAMPLE_HZ, (unsigned long)(len / 1024), (unsigned long)(millis() - t),
             fast ? ", with fast tilt burst" : "");
}

// ---------------------------------------------------------------------------
// WiFi download

#if __has_include("secrets.h")
#include <WebServer.h>
#include <WiFi.h>

static WebServer Server(80);

static bool ground_only(void) {
    if (Mode == PARKING_MODE && !Saving) return true;
    Server.send(503, "text/plain", "busy: only while parked\n");
    return false;
}

static void handle_list(void) {
    if (!ground_only()) return;
    String out = String("{\"fw\":\"") + FW_VERSION + "\",\"flights\":[";
    bool first = true;
    for_each_flight([&](uint32_t, const Header &h) {
        out += first ? "" : ",";
        first = false;
        out += "{\"seq\":" + String(h.seq) + ",\"samples\":" + String(h.n_samples) +
               ",\"events\":" + String(h.events_len) + ",\"bytes\":" + String(record_bytes(h)) + "}";
    });
    out += "]}\n";
    Server.send(200, "application/json", out);
}

static void handle_flight(void) {
    if (!ground_only()) return;
    uint32_t seq = Server.arg("seq").toInt(), found = UINT32_MAX;
    Header hit;
    for_each_flight([&](uint32_t off, const Header &h) {
        if (h.seq == seq) found = off, hit = h;
    });
    if (found == UINT32_MAX) {
        Server.send(404, "text/plain", "no such flight\n");
        return;
    }
    uint32_t total = record_bytes(hit);
    Server.setContentLength(total);
    Server.send(200, "application/octet-stream", "");
    static uint8_t buf[2048];
    Serving = true;  // takeoff is refused meanwhile
    for (uint32_t done = 0; done < total && Mode == PARKING_MODE;) {
        uint32_t n = min((uint32_t)sizeof(buf), total - done);
        if (esp_partition_read(Part, found + done, buf, n) != ESP_OK) break;
        if (Server.client().write(buf, n) != n) break;
        done += n;
    }
    Serving = false;
}

static void server_poll(void) {
    static bool started = false;
    if (!started && WiFi.status() == WL_CONNECTED) {
        Server.on("/", handle_list);
        Server.on("/flight", handle_flight);
        Server.begin();
        started = true;
    }
    if (started) Server.handleClient();
}
#else
static void server_poll(void) {}
#endif

// ---------------------------------------------------------------------------

static void task_blackbox(void *) {
    enum { IDLE, FLYING, TAIL } state = IDLE;
    uint32_t start = 0, ev_start = 0, tail_until = 0;
    bool cut = false;
    for (;;) {
        bool f = flying();
        if (state == IDLE && f) {
            uint32_t pre = PREROLL_S * SAMPLE_HZ;
            start    = Head > pre ? Head - pre : 0;
            ev_start = Ev_head > EVENT_BYTES ? Ev_head - EVENT_BYTES : 0;
            cut      = false;
            state    = FLYING;
            Fast_end   = UINT32_MAX;  // new flight: new burst
            Fast_head  = 0;
            Fast_armed = true;
        } else if (state == FLYING && !f) {
            tail_until = millis() + TAIL_MS;
            state      = TAIL;
        } else if (state == TAIL && f) {
            state = FLYING;  // took off again within the tail: same flight
        } else if (state == TAIL && (int32_t)(millis() - tail_until) >= 0 && Mode == PARKING_MODE) {
            Saving = true;
            Paused = true;
            uint32_t end = Head, ev_end;
            if (end - start > Ring_cap) start = end - Ring_cap, cut = true;
            portENTER_CRITICAL(&Ev_mux);
            ev_end = Ev_head;
            portEXIT_CRITICAL(&Ev_mux);
            // Keep only the flight's own lines, and only what the ring still holds
            if (ev_end - ev_start > EVENT_BYTES) ev_start = ev_end - EVENT_BYTES;
            if (Part) save_flight(start, end, ev_start, ev_end, cut);
            Paused = false;
            Saving = false;
            state  = IDLE;
        }
        // A flight longer than the ring: the oldest samples are being overwritten
        if (state == FLYING && Head - start > Ring_cap) start = Head - Ring_cap, cut = true;

        if (state == IDLE) server_poll();  // only on the ground: WiFi traffic must not starve the BLE link
        vTaskDelay(20 / portTICK_PERIOD_MS);
    }
}

void blackbox_init(void) {
    Part = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_SPIFFS, NULL);
    if (!Part) link_log('W', "black box: no spiffs partition, flights are not saved");

    size_t avail = heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);
    size_t bytes = avail > HEAP_RESERVE ? min((size_t)RING_MAX, avail - HEAP_RESERVE) : 0;
    // The fast burst only if the flight ring keeps at least 30 s without it
    const size_t fast_bytes = FAST_N * sizeof(Fast);
    if (bytes >= fast_bytes + SAMPLE_HZ * 30 * sizeof(Sample)) {
        Fast_buf = (Fast *)heap_caps_malloc(fast_bytes, MALLOC_CAP_8BIT);
        if (Fast_buf) bytes -= fast_bytes;
    }
    Ring_cap     = bytes / sizeof(Sample);
    Ring         = Ring_cap >= SAMPLE_HZ * 20 ? (Sample *)heap_caps_malloc(Ring_cap * sizeof(Sample), MALLOC_CAP_8BIT)
                                              : nullptr;
    if (!Ring) {
        link_log('E', "black box: not enough RAM (%u bytes free), recorder off", (unsigned)avail);
        return;
    }

    uint32_t newest = 0, n = 0;
    if (Part) {
        for_each_flight([&](uint32_t off, const Header &h) {
            n++;
            if (h.seq >= newest) {
                newest   = h.seq;
                Next_off = off + round_up(record_bytes(h));
            }
        });
    }
    Next_seq = newest + 1;
    link_log('I', "black box: %lu s of flight at %d Hz in RAM, %lu flights stored, barometer %s, fast tilt burst %s",
             (unsigned long)(Ring_cap / SAMPLE_HZ), SAMPLE_HZ, (unsigned long)n, baro_ok() ? "ok" : "missing",
             Fast_buf ? "on" : "off (not enough RAM)");
    xTaskCreatePinnedToCore(task_blackbox, "TaskBlackbox", 1024 * 6, NULL, 1, NULL, 0);
}
