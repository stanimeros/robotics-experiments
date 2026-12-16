// See flow.hpp. Register sequence from the Bitcraze PMW3901 driver (MIT), by way of the TinyGo driver; axes and scale from
// TinyFlight (Apache 2.0, https://github.com/hybridgroup/tinyflight), which measured the scale on a StampFly.
#include "flow.hpp"
#include <Arduino.h>
#include <driver/spi_master.h>
#include <string.h>
#include "flight_control.hpp"
#include "rc.hpp"
#include "sensor.hpp"

#define FLOW_CS        12
#define FLOW_HZ        2000000     // the fastest it allows
#define FLOW_PERIOD_US 18000       // ~55 readings a second, each stops the loop for ~0.15 ms
#define FLOW_SCALE     0.0020f     // rad of image motion per count: TinyFlight measured 0.0016, the front laser says 1.23x that
                                   // (v9 flight 2, 66 windows of 1 s, forward only)
#define FLOW_MIN_Q     25          // less texture than this: not trusted
#define FLOW_BLIND_Q   32          // below this, and no movement at all for FLOW_BLIND_N readings: it sees nothing
#define FLOW_BLIND_N   6           // (v9 flight 2: 10% of the flight, texture ~23)
#define FLOW_MIN_M     0.08f       // it cannot focus closer
#define FLOW_MAX_M     2.0f
#define FLOW_SMOOTH_S  0.1f

volatile bool Flow_ok = false, Flow_good = false;
volatile float Flow_vx = 0.0f, Flow_vy = 0.0f, Flow_x = 0.0f, Flow_y = 0.0f;
volatile float Flow_raw_vx = 0.0f, Flow_raw_vy = 0.0f;
volatile uint32_t Flow_seq = 0;
volatile uint8_t Flow_quality = 0;

static spi_device_handle_t Dev = nullptr;
static FlowSums Sums           = {};
static float Sum_roll = 0.0f, Sum_pitch = 0.0f;

static const uint8_t INIT1[] = {
    0x7F, 0x00, 0x61, 0xAD, 0x7F, 0x03, 0x40, 0x00, 0x7F, 0x05, 0x41, 0xB3,
    0x43, 0xF1, 0x45, 0x14, 0x5B, 0x32, 0x5F, 0x34, 0x7B, 0x08, 0x7F, 0x06,
    0x44, 0x1B, 0x40, 0xBF, 0x4E, 0x3F, 0x7F, 0x08, 0x65, 0x20, 0x6A, 0x18,
    0x7F, 0x09, 0x4F, 0xAF, 0x5F, 0x40, 0x48, 0x80, 0x49, 0x80, 0x57, 0x77,
    0x60, 0x78, 0x61, 0x78, 0x62, 0x08, 0x63, 0x50, 0x7F, 0x0A, 0x45, 0x60,
    0x7F, 0x00, 0x4D, 0x11, 0x55, 0x80, 0x74, 0x1F, 0x75, 0x1F, 0x4A, 0x78,
    0x4B, 0x78, 0x44, 0x08, 0x45, 0x50, 0x64, 0xFF, 0x65, 0x1F, 0x7F, 0x14,
    0x65, 0x60, 0x66, 0x08, 0x63, 0x78, 0x7F, 0x15, 0x48, 0x58, 0x7F, 0x07,
    0x41, 0x0D, 0x43, 0x14, 0x4B, 0x0E, 0x45, 0x0F, 0x44, 0x42, 0x4C, 0x80,
    0x7F, 0x10, 0x5B, 0x02, 0x7F, 0x07, 0x40, 0x41, 0x70, 0x00};
static const uint8_t INIT2[] = {
    0x32, 0x44, 0x7F, 0x07, 0x40, 0x40, 0x7F, 0x06, 0x62, 0xF0, 0x63, 0x00,
    0x7F, 0x0D, 0x48, 0xC0, 0x6F, 0xD5, 0x7F, 0x00, 0x5B, 0xA0, 0x4E, 0xA8,
    0x5A, 0x50, 0x40, 0x80};

static void transfer(const uint8_t *tx, uint8_t *rx, size_t n) {
    static WORD_ALIGNED_ATTR DMA_ATTR uint8_t out[16], in[16];
    memset(out, 0, sizeof(out));
    if (tx) memcpy(out, tx, n);
    spi_transaction_t t = {};
    t.length            = n * 8;
    t.tx_buffer         = out;
    t.rx_buffer         = in;
    if (spi_device_polling_transmit(Dev, &t) != ESP_OK) memset(in, 0, sizeof(in));
    if (rx) memcpy(rx, in, n);
}

// The motion sensor on the same wires idles with the clock low, this one with the clock high. One byte sent to nobody
// moves the clock to high before this sensor is selected, or it would count that as a bit.
static void select_sensor(void) {
    transfer(nullptr, nullptr, 1);
    digitalWrite(FLOW_CS, LOW);
    delayMicroseconds(2);
}

static uint8_t read_reg(uint8_t reg) {
    uint8_t v = reg & 0x7F;
    select_sensor();
    transfer(&v, nullptr, 1);
    delayMicroseconds(50);
    transfer(nullptr, &v, 1);
    delayMicroseconds(100);
    digitalWrite(FLOW_CS, HIGH);
    delayMicroseconds(50);
    return v;
}

static void write_reg(uint8_t reg, uint8_t val) {
    const uint8_t b[2] = {(uint8_t)(reg | 0x80), val};
    select_sensor();
    transfer(b, nullptr, 2);
    delayMicroseconds(50);
    digitalWrite(FLOW_CS, HIGH);
    delayMicroseconds(200);
}

bool flow_init(void) {
    spi_device_interface_config_t cfg = {};
    cfg.mode                          = 3;
    cfg.clock_speed_hz                = FLOW_HZ;
    cfg.spics_io_num                  = -1;  // by hand: it must stay selected between the address and the data
    cfg.queue_size                    = 1;
    pinMode(FLOW_CS, OUTPUT);
    digitalWrite(FLOW_CS, HIGH);
    if (spi_bus_add_device(SPI2_HOST, &cfg, &Dev) != ESP_OK) {
        link_log('E', "floor sensor: no SPI slot");
        return false;
    }
    delay(1);
    digitalWrite(FLOW_CS, LOW);
    delay(1);
    digitalWrite(FLOW_CS, HIGH);
    delay(1);
    write_reg(0x3A, 0x5A);  // reset
    delay(5);
    const uint8_t id = read_reg(0x00), inv = read_reg(0x5F);
    Flow_ok = id == 0x49 && inv == 0xB6;
    if (!Flow_ok) {
        link_log('W', "floor sensor: not found (answered %02X %02X, not 49 B6)", id, inv);
        return false;
    }
    for (uint8_t r = 0x02; r <= 0x06; r++) read_reg(r);
    delay(1);
    for (size_t i = 0; i < sizeof(INIT1); i += 2) write_reg(INIT1[i], INIT1[i + 1]);
    delay(100);
    for (size_t i = 0; i < sizeof(INIT2); i += 2) write_reg(INIT2[i], INIT2[i + 1]);
    link_log('I', "floor sensor: found (PMW3901)");
    return true;
}

void flow_reset(void) { Flow_x = Flow_y = 0.0f; }

void flow_update(float roll_rate, float pitch_rate, float dt) {
    static uint32_t last = 0;
    static float turn_r = 0.0f, turn_p = 0.0f;  // turned since the last reading, rad
    if (!Flow_ok) return;
    turn_r += roll_rate * dt;
    turn_p += pitch_rate * dt;
    const uint32_t now = micros(), gap = now - last;
    if (gap < FLOW_PERIOD_US) return;
    last = now;

    uint8_t b[12];
    const uint8_t burst = 0x16;
    select_sensor();
    transfer(&burst, nullptr, 1);
    delayMicroseconds(40);
    transfer(nullptr, b, 12);
    digitalWrite(FLOW_CS, HIGH);
    const int16_t dx = (int16_t)(b[2] | b[3] << 8), dy = (int16_t)(b[4] | b[5] << 8);
    Flow_quality = b[6];

    Sums.dx += dx;
    Sums.dy += dy;
    Sums.readings++;
    Sum_roll += turn_r;
    Sum_pitch += turn_p;

    // Turning slides the picture too: take that out, what is left times the height is the speed
    const float s = gap * 1.0e-6f, h = RawRange * 0.001f;
    const float mx = h * (-dy * FLOW_SCALE - turn_p), my = h * (dx * FLOW_SCALE + turn_r);  // m since the last reading
    turn_r = turn_p = 0.0f;
    static uint8_t still = 0;
    still           = dx == 0 && dy == 0 ? (still < 255 ? still + 1 : 255) : 0;
    const bool sees = Flow_quality >= FLOW_MIN_Q && !(still >= FLOW_BLIND_N && Flow_quality < FLOW_BLIND_Q);
    Flow_good       = sees && h > FLOW_MIN_M && h < FLOW_MAX_M && s < 0.1f;
    const float k   = s < 0.1f ? s / (FLOW_SMOOTH_S + s) : 1.0f;
    Flow_vx         = Flow_vx + k * ((Flow_good ? mx / s : 0.0f) - Flow_vx);
    Flow_vy         = Flow_vy + k * ((Flow_good ? my / s : 0.0f) - Flow_vy);
    Flow_raw_vx = Flow_good ? mx / s : 0.0f;
    Flow_raw_vy = Flow_good ? my / s : 0.0f;
    Flow_seq    = Flow_seq + 1;
    if (Flow_good) {
        Flow_x = Flow_x + mx;
        Flow_y = Flow_y + my;
    }
}

FlowSums flow_take(void) {
    FlowSums s = Sums;
    s.roll     = (int16_t)constrain(Sum_roll * 10000.0f, -32768.0f, 32767.0f);
    s.pitch    = (int16_t)constrain(Sum_pitch * 10000.0f, -32768.0f, 32767.0f);
    Sums       = {};
    Sum_roll = Sum_pitch = 0.0f;
    return s;
}
