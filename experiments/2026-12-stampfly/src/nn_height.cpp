// See nn_height.hpp. The inputs must match features() in nn/rl_height.py exactly.
#include "nn_height.hpp"
#include <Arduino.h>
#include <math.h>
#include "flight_control.hpp"
#include "rc.hpp"
#include "sensor.hpp"
#include "mission.hpp"
#include "nn_height_weights.h"

#define NN_PERIOD   4        // 400 Hz / 4 = 100 Hz, the rate it was trained at
#define NN_DT       0.01f
#define NN_I_TAU    2.0f     // s, leaky integral of the height error
#define NN_PILOT_VZ 0.4f     // = PILOT_VZ_MPS in flight_control.cpp
#define NN_LIMIT_SINK 0.15f  // = LIMIT_SINK_MPS: the floor rule's climb speed

volatile float Nn_action = 0.0f;
volatile uint16_t Nn_us  = 0;
volatile uint8_t Nn_ok   = 0;

static float Integ = 0.0f, A_prev = 0.0f;
static bool Was_pressing = false, Braking = false;
static float Brake_t = 0.0f;

static float forward(const float *x) {
    static float h1[NN_H_HID], h2[NN_H_HID];
    for (int i = 0; i < NN_H_HID; i++) {
        float s = NN_H_B0[i];
        for (int j = 0; j < NN_H_IN; j++) s += NN_H_W0[i * NN_H_IN + j] * x[j];
        h1[i] = tanhf(s);
    }
    for (int i = 0; i < NN_H_HID; i++) {
        float s = NN_H_B1[i];
        for (int j = 0; j < NN_H_HID; j++) s += NN_H_W1[i * NN_H_HID + j] * h1[j];
        h2[i] = tanhf(s);
    }
    float out = NN_H_B2[0];
    for (int j = 0; j < NN_H_HID; j++) out += NN_H_W2[j] * h2[j];
    return out;
}

static inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

void nn_height_init(void) {
    const float y = forward(NN_H_TEST_IN);
    Nn_ok         = fabsf(y - NN_H_TEST_OUT) < 1e-4f;
    link_log(Nn_ok ? 'I' : 'E', "NN height (shadow): self-test %s (%.5f vs %.5f)", Nn_ok ? "ok" : "FAILED", y,
             NN_H_TEST_OUT);
}

void nn_height_update(void) {
    static uint8_t div = 0;
    if (Mode != FLIGHT_MODE) {
        Integ = A_prev = Nn_action = 0.0f;
        Was_pressing = Braking = false;
        div                        = 0;
        return;
    }
    if (++div < NN_PERIOD) return;
    div = 0;

    const uint32_t t0   = micros();
    const float z       = Stick_input[2];
    const bool pressing = fabsf(z) >= 0.2f;
    float vz_cmd        = pressing ? NN_PILOT_VZ * z : 0.0f;
    if (vz_cmd > 0 && Altitude2 >= ALT_REF_CAP) vz_cmd = 0.0f;
    // Floor rule, as for the PID: closer than CLEARANCE_MIN_M and not held down -> climb back
    const bool low = Clearance < CLEARANCE_MIN_M && z > -0.2f;
    if (low && vz_cmd < NN_LIMIT_SINK) vz_cmd = NN_LIMIT_SINK;
    // Braking after a release, like the PID's button logic (rl_height.Brake): the target follows until stopped or 1 s
    Brake_t += NN_DT;
    if (Was_pressing && !pressing) {
        Braking = true;
        Brake_t = 0.0f;
    }
    if (pressing || fabsf(Alt_velocity) < 0.05f || Brake_t > 1.0f) Braking = false;
    Was_pressing         = pressing;
    const bool following = pressing || Braking || low;
    // Same target as the PID: Alt_ref follows the drone while the button is held and covers the takeoff hop and limits
    const float e = Alt_ref - Altitude2;
    // While following, e is ~0, so the integral also collects the climb-speed error
    const float err = clampf(e, -0.3f, 0.3f) + (following ? 0.5f * clampf(vz_cmd - Alt_velocity, -0.5f, 0.5f) : 0.0f);
    Integ += (err - Integ) * NN_DT / NN_I_TAU;

    const float x[NN_H_IN] = {
        clampf(e / 0.3f, -3.0f, 3.0f),
        clampf(Alt_velocity / 0.5f, -3.0f, 3.0f),
        vz_cmd / NN_PILOT_VZ,
        (Voltage - 3.8f) / 0.3f,
        A_prev,
        Integ / 0.1f,
        following ? 1.0f : 0.0f,
    };
    const float a = clampf(forward(x), -1.0f, 1.0f);
    A_prev = Nn_action = a;
    Nn_us              = (uint16_t)min<uint32_t>(micros() - t0, 65535);
}
