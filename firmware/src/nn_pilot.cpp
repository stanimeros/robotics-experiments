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

// End to end (fw 0.9.0): the network flies the whole flight -- take-off, the app's sticks, landing -- as trained in
// nn/rl_pilot.py with PILOT_E2E=1. Take-off = up held until the take-off height, landing = down held at 0.3 m/s;
// the firmware's auto_landing() still cuts the motors below 0.1 m. The PID is only the safety net: on trouble (tilt,
// too high, height off target, stale height sensor, pinned output, a failsafe landing) it lands it (supervise()).
#define NN_REAL_CONTROL 1  // 0 = shadow only
#define LAND_STICK  (-0.75f)  // rl_pilot.LAND_STICK: 0.3 m/s down
enum { PH_TAKEOFF, PH_FLYING, PH_LANDING };
static uint8_t Phase = PH_TAKEOFF;
static float Take_alt = 0.6f, Z_hold = 0.0f;
static uint8_t Last_mode = 0;
#define NN_TILT_MAX    25.0f  // deg: more -> the PID lands it
#define NN_TOO_HIGH    1.5f   // m (CEILING_M): higher -> the PID lands it
#define NN_ALT_ERR_MAX 0.30f  // m from its height target (not while taking off) -> the PID lands it
#define NN_SAT_MS      500    // a roll/pitch/yaw output pinned at its limit this long -> the PID lands it
#define LIM_T  0.15f          // output scaling, as trained (rl_pilot.LIM_*)
#define LIM_RP 0.20f
#define LIM_Y  0.15f

volatile float Nn_out[4] = {0, 0, 0, 0};
volatile uint16_t Nn_us  = 0;
volatile uint8_t Nn_ok   = 0;
volatile uint8_t Nn_selected = 0;
volatile uint8_t Nn_active = 0;
static bool Nn_used = false;  // it starts once per flight
static uint32_t Active_since = 0, Sat_since = 0;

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
    link_log(Nn_ok ? 'I' : 'E', "NN pilot (%s): self-test %s (max err %.6f)", NN_P_NAME,
             Nn_ok ? "ok" : "FAILED", err);
}

static float tilt_now_deg(void) { return fmaxf(fabsf(Roll_angle), fabsf(Pitch_angle)) * (float)RAD_TO_DEG; }

// On trouble the PID takes over to land (it never takes over to keep flying)
static void stop(char level, const char *why) {
    Nn_active = 0;
    reset_attitude_pids();  // wound up while the network was flying
    link_log(level, "NN pilot stopped: %s (after %.1f s) -> PID landing", why, (millis() - Active_since) / 1000.0f);
    if (Mode == FLIGHT_MODE) mission_request("land");
}

// Every loop: start at take-off, stop on the first sign of trouble
static void supervise(void) {
    const uint32_t now = millis();
    if (Nn_active) {
        bool pinned = false;
        for (int k = 1; k < 4; k++) pinned |= fabsf(Nn_out[k]) >= 0.99f;  // thrust may sit at +1 while taking off
        Sat_since = pinned ? (Sat_since ? Sat_since : now) : 0;
        if (Mode == AUTO_LANDING_MODE && !Land_routine)
            stop('W', "a failsafe landing");
        else if (tilt_now_deg() > NN_TILT_MAX)
            stop('W', "tilt over 25 deg");
        else if (Altitude2 > NN_TOO_HIGH)
            stop('W', "too high (over 1.5 m)");
        else if (Phase == PH_FLYING && fabsf(Z_hold - Altitude2) > NN_ALT_ERR_MAX)
            stop('W', "height 0.3 m off target");
        else if (!tof_fresh(300))
            stop('W', "height sensor silent");
        else if (Sat_since && now - Sat_since > NN_SAT_MS)
            stop('W', "an output pinned at its limit");
        return;
    }
    if (NN_REAL_CONTROL && Nn_selected && Nn_ok && !Nn_used && Mode == FLIGHT_MODE && tof_fresh(300)) {
        Nn_active = 1;
        Nn_used   = true;
        Phase     = PH_TAKEOFF;
        Take_alt  = Alt_ref;  // mission.cpp's take-off height
        Z_hold    = Altitude2;
        Integ = Ir = Ip = Iy = 0;
        Yaw_hold     = Yaw_angle;
        Active_since = now;
        Sat_since    = 0;
        link_log('I', "NN pilot flying (%s): take-off to %.2f m", NN_P_NAME, Take_alt);
    }
}

void nn_pilot_duty(float duty[4]) {
    const float T = hover_duty(Voltage) * (1.0f + LIM_T * Nn_out[0]);
    const float R = LIM_RP * Nn_out[1], P = LIM_RP * Nn_out[2], Y = LIM_Y * Nn_out[3];
    duty[0] = T - R + P + Y;  // FR  (rl_pilot.mixer, same signs as the firmware mixer)
    duty[1] = T + R + P - Y;  // FL
    duty[2] = T - R - P - Y;  // RR
    duty[3] = T + R - P + Y;  // RL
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
        Nn_active = 0;
        Nn_used   = false;
        Phase     = PH_TAKEOFF;
        return;
    }
    supervise();
    // the PID's braking window counts loops, so count every loop here
    if (Brake_loops < 65535) Brake_loops++;
    if (++div < NN_PERIOD) return;
    div = 0;

    const uint32_t t0 = micros();
    const float dt    = last_us ? fminf((t0 - last_us) * 1e-6f, DT_MAX) : NN_PERIOD / 400.0f;
    // Take the heading again whenever the mode changes: start_flight() and the switch to landing reset the AHRS, which
    // jumps the yaw (to -180 deg); a hold from before made the network see up to 52 deg of error (fw <= 0.6.3)
    if (!last_us || Mode != Last_mode) Yaw_hold = Yaw_angle;
    Last_mode = Mode;
    last_us           = t0;
    // phases, as rl_pilot.e2e_sticks
    if (Phase == PH_TAKEOFF && Altitude2 >= Take_alt) Phase = PH_FLYING;
    if (Mode == AUTO_LANDING_MODE) Phase = PH_LANDING;

    // tilt: the PID chain's own targets (sticks, expo, obstacle guard), errors as in angle_control()
    const bool taking_off = Phase == PH_TAKEOFF;
    const float roll_ref = taking_off ? 0.0f : Roll_angle_reference, pitch_ref = taking_off ? 0.0f : Pitch_angle_reference;
    const float er = roll_ref - (Roll_angle - Roll_angle_offset);
    const float ep = pitch_ref - (Pitch_angle - Pitch_angle_offset);
    Ir += (clampf(er, -0.2f, 0.2f) - Ir) * dt / TILT_I_TAU;
    Ip += (clampf(ep, -0.2f, 0.2f) - Ip) * dt / TILT_I_TAU;

    // heading: hold where it points when the turn button is released
    const float turn = Phase == PH_FLYING ? Stick[RUDDER] : 0.0f;
    if (turn != 0.0f) Yaw_hold = Yaw_angle;
    float eh = Yaw_hold - Yaw_angle;
    while (eh > PI) eh -= 2 * PI;
    while (eh < -PI) eh += 2 * PI;
    Iy = turn != 0.0f ? 0.0f : Iy + (clampf(eh, -0.2f, 0.2f) - Iy) * dt / YAW_I_TAU;

    // height: its own target, as Pilot.obs (follows while up/down is held and while braking after it).
    // Take-off = up held, landing = down held at 0.3 m/s.
    const float z = Phase == PH_TAKEOFF ? 1.0f : Phase == PH_LANDING ? LAND_STICK : Stick_input[2];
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
    if (following) Z_hold = Altitude2;
    const float e   = Z_hold - Altitude2;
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
    for (int k = 0; k < 4; k++) Nn_out[k] = clampf(y[k], -1, 1);
    if (Nn_active) {
        for (int k = 0; k < 4; k++) A_hist[0][k] = Nn_out[k];
    } else {
        // Standing by: it sees what was really sent to the motors (the PID's), as it would if it had chosen that.
        // Its own unused outputs latched it (flight 6: thrust stuck at -0.33 in hover from the climb).
        const float fr = FrontRight_motor_duty, fl = FrontLeft_motor_duty, rr = RearRight_motor_duty,
                    rl = RearLeft_motor_duty;
        const float h = hover_duty(Voltage);
        A_hist[0][0] = clampf(((fr + fl + rr + rl) / 4 / h - 1) / LIM_T, -1, 1);
        A_hist[0][1] = clampf((fl + rl - fr - rr) / 4 / LIM_RP, -1, 1);
        A_hist[0][2] = clampf((fr + fl - rr - rl) / 4 / LIM_RP, -1, 1);
        A_hist[0][3] = clampf((fr + rl - fl - rr) / 4 / LIM_Y, -1, 1);
    }
    Nn_us = (uint16_t)min<uint32_t>(micros() - t0, 65535);
}
