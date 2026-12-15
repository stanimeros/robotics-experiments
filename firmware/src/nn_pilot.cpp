// See nn_pilot.hpp. Every input must match Pilot.obs() in nn/rl_pilot.py (order, scaling, clipping).
#include "nn_pilot.hpp"
#include <Arduino.h>
#include <math.h>
#include "flight_control.hpp"
#include "mission.hpp"
#include "rc.hpp"
#include "sensor.hpp"
#include "nn_pilot_weights.h"

#define NN_PERIOD   2       // every 2nd loop, as trained (rl_pilot.PERIOD)
#define DT_MAX      0.05f   // s: longest step used (after a stall)
#define I_TAU       2.0f    // s, height integral (rl_pilot.I_TAU)
#define TILT_I_TAU  1.0f    // s, tilt error integrals (rl_pilot.TILT_I_TAU)
#define YAW_I_TAU   1.0f    // s, heading error integral (rl_pilot.YAW_I_TAU)
#define PILOT_VZ    0.4f    // m/s at full up/down (PILOT_VZ_MPS)
#define LIMIT_SINK  0.15f   // the floor rule's climb speed (LIMIT_SINK_MPS)
#define BRAKE_LOOPS 400     // the PID's braking window after an up/down release, in loops

volatile float Nn_out[4] = {0, 0, 0, 0};
volatile uint16_t Nn_us  = 0;
volatile uint8_t Nn_ok   = 0;

#define HIST (NN_P_IN - 18) / 4  // past outputs the network sees (rl_pilot.HIST); [0] = the last one
static float A_hist[4][4] = {};
static float Integ = 0, Ir = 0, Ip = 0, Iy = 0, Yaw_hold = 0;
static bool Was_press = false, Braking = false;
static uint16_t Brake_loops = 0;

static inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

static void forward(const float *x, float *y) {
    static float h1[NN_P_HID], h2[NN_P_HID];
    for (int i = 0; i < NN_P_HID; i++) {
        float s = NN_P_B0[i];
        for (int j = 0; j < NN_P_IN; j++) s += NN_P_W0[i * NN_P_IN + j] * x[j];
        h1[i] = tanhf(s);
    }
    for (int i = 0; i < NN_P_HID; i++) {
        float s = NN_P_B1[i];
        for (int j = 0; j < NN_P_HID; j++) s += NN_P_W1[i * NN_P_HID + j] * h1[j];
        h2[i] = tanhf(s);
    }
    for (int k = 0; k < NN_P_OUT; k++) {
        float s = NN_P_B2[k];
        for (int j = 0; j < NN_P_HID; j++) s += NN_P_W2[k * NN_P_HID + j] * h2[j];
        y[k] = s;
    }
}

void nn_pilot_init(void) {
    float y[NN_P_OUT];
    forward(NN_P_TEST_IN, y);
    float err = 0;
    for (int k = 0; k < NN_P_OUT; k++) err = fmaxf(err, fabsf(y[k] - NN_P_TEST_OUT[k]));
    Nn_ok = err < 1e-4f;
    link_log(Nn_ok ? 'I' : 'E', "NN pilot (shadow, %s): self-test %s (max err %.6f)", NN_P_NAME,
             Nn_ok ? "ok" : "FAILED", err);
}

void nn_pilot_update(void) {
    static uint8_t div      = 0;
    static uint32_t last_us = 0;
    const bool airborne     = Mode == FLIGHT_MODE || Mode == AUTO_LANDING_MODE;
    if (!airborne) {
        for (int h = 0; h < 4; h++)
            for (int k = 0; k < 4; k++) A_hist[h][k] = 0;
        for (int k = 0; k < 4; k++) Nn_out[k] = 0;
        Integ = Ir = Ip = Iy = 0;
        Was_press = Braking = false;
        div       = 0;
        last_us   = 0;
        return;
    }
    // the PID's braking window counts loops, so count every loop here
    if (Brake_loops < 65535) Brake_loops++;
    if (++div < NN_PERIOD) return;
    div = 0;

    const uint32_t t0 = micros();
    const float dt    = last_us ? fminf((t0 - last_us) * 1e-6f, DT_MAX) : NN_PERIOD / 400.0f;
    // First step in the air: take the heading now. start_flight() resets the AHRS, which jumps the yaw to -180 deg;
    // a hold taken while parked made the network see up to 52 deg of error all flight (fw <= 0.6.3, yaw pinned 0.85).
    if (!last_us) Yaw_hold = Yaw_angle;
    last_us           = t0;

    // tilt: the PID chain's own targets (sticks, expo, obstacle guard), errors as in angle_control()
    const float roll_ref = Roll_angle_reference, pitch_ref = Pitch_angle_reference;
    const float er = roll_ref - (Roll_angle - Roll_angle_offset);
    const float ep = pitch_ref - (Pitch_angle - Pitch_angle_offset);
    Ir += (clampf(er, -0.2f, 0.2f) - Ir) * dt / TILT_I_TAU;
    Ip += (clampf(ep, -0.2f, 0.2f) - Ip) * dt / TILT_I_TAU;

    // heading: hold where it points when the turn button is released
    const float turn = Stick[RUDDER];
    if (turn != 0.0f) Yaw_hold = Yaw_angle;
    float eh = Yaw_hold - Yaw_angle;
    while (eh > PI) eh -= 2 * PI;
    while (eh < -PI) eh += 2 * PI;
    Iy = turn != 0.0f ? 0.0f : Iy + (clampf(eh, -0.2f, 0.2f) - Iy) * dt / YAW_I_TAU;

    // height: same target as the PID (Alt_ref follows while the button is held and while braking after it)
    const float z       = Mode == FLIGHT_MODE ? Stick_input[2] : 0.0f;
    const bool pressing = fabsf(z) >= 0.2f;
    if (Was_press && !pressing) {
        Braking     = true;
        Brake_loops = 0;
    }
    if (pressing || fabsf(Alt_velocity) < 0.05f || Brake_loops > BRAKE_LOOPS) Braking = false;
    Was_press            = pressing;
    const bool low       = Clearance < CLEARANCE_MIN_M && z > -0.2f;
    const bool following = pressing || Braking || low;
    float vz_cmd         = pressing ? PILOT_VZ * z : 0.0f;
    if (vz_cmd > 0 && Altitude2 >= ALT_REF_CAP) vz_cmd = 0.0f;
    if (low && vz_cmd < LIMIT_SINK) vz_cmd = LIMIT_SINK;
    const float e   = Alt_ref - Altitude2;
    const float err = clampf(e, -0.3f, 0.3f) + (following ? 0.5f * clampf(vz_cmd - Alt_velocity, -0.5f, 0.5f) : 0.0f);
    Integ += (err - Integ) * dt / I_TAU;

    float x[NN_P_IN] = {
        roll_ref / 0.2f,
        pitch_ref / 0.2f,
        clampf(er / 0.2f, -3, 3),
        clampf(ep / 0.2f, -3, 3),
        clampf(Roll_rate / 3, -3, 3),
        clampf(Pitch_rate / 3, -3, 3),
        clampf(Yaw_rate / 3, -3, 3),
        turn,
        clampf(eh / 0.5f, -3, 3),
        clampf(e / 0.3f, -3, 3),
        clampf(Alt_velocity / 0.5f, -3, 3),
        vz_cmd / PILOT_VZ,
        following ? 1.0f : 0.0f,
        Integ / 0.1f,
        (Voltage - 3.8f) / 0.3f,
        Ir / 0.05f,
        Ip / 0.05f,
        Iy / 0.05f,
    };
    static_assert(NN_P_IN >= 18 && (NN_P_IN - 18) % 4 == 0 && (NN_P_IN - 18) / 4 <= 4, "18 inputs + up to 4 past outputs");
    for (int h = 0; h < HIST; h++)
        for (int k = 0; k < 4; k++) x[18 + 4 * h + k] = A_hist[h][k];
    float y[NN_P_OUT];
    forward(x, y);
    for (int h = 3; h > 0; h--)
        for (int k = 0; k < 4; k++) A_hist[h][k] = A_hist[h - 1][k];
    for (int k = 0; k < 4; k++) A_hist[0][k] = Nn_out[k] = clampf(y[k], -1, 1);
    Nn_us = (uint16_t)min<uint32_t>(micros() - t0, 65535);
}
