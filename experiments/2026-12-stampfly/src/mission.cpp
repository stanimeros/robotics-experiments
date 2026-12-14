// Autonomous hop mission and failsafes. See mission.hpp.
//
// Hop: take off to P_alt, hold altitude, land by itself after CLIMB_MS + P_hover.
// Manual: once the app sends a non-zero stick, the hop timer is off and MANUAL_MAX_MS caps the flight.
// Obstacle stop: forward stick is ignored when the front ToF sees something within FRONT_STOP_MM,
// and the drone tilts back gently within FRONT_BACKOFF_MM. Front only: no sensors on the sides or back.
// Failsafes, checked every loop (400 Hz):
//   kill command or tilt > TILT_KILL_DEG     -> motors off immediately
//   land command, link lost, hop finished,
//   above CEILING_M, or battery low          -> automatic landing
#include "mission.hpp"
#include <Arduino.h>
#include <math.h>
#include "flight_control.hpp"
#include "sensor.hpp"
#include "rc.hpp"

#define REQ_NONE    0
#define REQ_TAKEOFF 1
#define REQ_LAND    2
#define REQ_KILL    3

#define CLIMB_MS           3000
#define TILT_KILL_DEG      60.0f
#define TILT_TAKEOFF_DEG   10.0f
#define CEILING_M          1.2f
#define MIN_TAKEOFF_VOLT   3.7f
#define ALT_REF_CAP        1.0f
#define MANUAL_MAX_MS      60000
#define FRONT_STOP_MM      400
#define FRONT_BACKOFF_MM   250
#define FRONT_CLEAR_MM     500   // hysteresis: "clear" only beyond this
#define BACKOFF_STICK      0.08f  // Stick units, flight code tilts 36 deg per unit: about 3 deg back

void motor_stop(void);

static volatile uint8_t Request  = REQ_NONE;
static volatile float P_alt      = 0.30f;
static volatile float P_hover    = 5.0f;
static uint32_t Flight_start_ms  = 0;
static uint8_t Last_mode         = 255;
static volatile bool Manual      = false;

static const char *mode_name(uint8_t m) {
    switch (m) {
        case INIT_MODE: return "INIT";
        case AVERAGE_MODE: return "CAL";
        case FLIGHT_MODE: return "FLY";
        case PARKING_MODE: return "PARK";
        case LOG_MODE: return "LOG";
        case AUTO_LANDING_MODE: return "LAND";
        case FLIP_MODE: return "FLIP";
        default: return "?";
    }
}

static float tilt_deg(void) {
    return fmaxf(fabsf(Roll_angle), fabsf(Pitch_angle)) * (float)RAD_TO_DEG;
}

static void kill(const char *reason) {
    motor_stop();
    Mode = PARKING_MODE;
    link_log('E', "KILL: %s", reason);
}

static void land(const char *reason) {
    Mode = AUTO_LANDING_MODE;
    link_log('W', "auto land: %s", reason);
}

void mission_request(const char *id) {
    if (strcmp(id, "kill") == 0)
        Request = REQ_KILL;  // kill always wins
    else if (strcmp(id, "land") == 0) {
        if (Request != REQ_KILL) Request = REQ_LAND;
    } else if (strcmp(id, "takeoff") == 0) {
        if (Request == REQ_NONE) Request = REQ_TAKEOFF;
    } else
        link_log('W', "unknown control '%s'", id);
}

void mission_set_param(const char *key, float v) {
    if (strcmp(key, "alt") == 0) {
        P_alt = constrain(v, 0.15f, 1.0f);
        link_log('I', "height set to %.2f m", (float)P_alt);
    } else if (strcmp(key, "hover") == 0) {
        P_hover = constrain(v, 1.0f, 15.0f);
        link_log('I', "hover set to %.0f s", (float)P_hover);
    } else
        link_log('W', "unknown param '%s'", key);
}

void mission_manual_input(void) {
    if (!Manual && Mode == FLIGHT_MODE) {
        Manual = true;
        link_log('I', "manual control: hop timer off, %d s limit", MANUAL_MAX_MS / 1000);
    }
}

static void center_sticks(void) {
    Stick[AILERON]  = 0;
    Stick[ELEVATOR] = 0;
    Stick[THROTTLE] = 0;
    Stick[RUDDER]   = 0;
}

void mission_update(void) {
    uint8_t req = __atomic_exchange_n(&Request, (uint8_t)REQ_NONE, __ATOMIC_SEQ_CST);
    bool airborne = (Mode == FLIGHT_MODE) || (Mode == AUTO_LANDING_MODE) || (Mode == FLIP_MODE);

    if (req == REQ_KILL) {
        kill("kill command");
    } else if (airborne && tilt_deg() > TILT_KILL_DEG) {
        kill("tilt over 60 deg");
    } else if (Mode == FLIGHT_MODE) {
        if (req == REQ_LAND)
            land("land command");
        else if (!rc_isconnected())
            land("link lost");
        else if (!Manual && millis() - Flight_start_ms > CLIMB_MS + (uint32_t)(P_hover * 1000.0f))
            land("hop complete");
        else if (Manual && millis() - Flight_start_ms > MANUAL_MAX_MS)
            land("flight time limit");
        else if (Altitude2 > CEILING_M)
            land("above ceiling");
        else if (Under_voltage_flag >= UNDER_VOLTAGE_COUNT)
            land("battery low");
    } else if (req == REQ_TAKEOFF) {
        if (Mode != PARKING_MODE)
            link_log('W', "takeoff refused: mode %s", mode_name(Mode));
        else if (!rc_isconnected())
            link_log('W', "takeoff refused: no heartbeat");
        else if (Voltage < MIN_TAKEOFF_VOLT)
            link_log('W', "takeoff refused: battery %.2f V", (float)Voltage);
        else if (tilt_deg() > TILT_TAKEOFF_DEG)
            link_log('W', "takeoff refused: not level (%.0f deg)", tilt_deg());
        else {
            for (int i = 0; i < 20; i++) ahrs_reset();
            center_sticks();
            Manual          = false;
            Mode            = FLIGHT_MODE;
            Alt_ref         = P_alt;
            Flight_start_ms = millis();
            link_log('I', "takeoff: hop to %.2f m, hover %.0f s", (float)P_alt, (float)P_hover);
        }
    } else if (req == REQ_LAND) {
        link_log('I', "land ignored: mode %s", mode_name(Mode));
    }

    // Sticks only steer while flying with a live link; landing and parking always see them centred
    if (Mode != FLIGHT_MODE || !rc_isconnected()) center_sticks();
    if (Mode == FLIGHT_MODE && Alt_ref > ALT_REF_CAP) Alt_ref = ALT_REF_CAP;

    // Obstacle stop (front only)
    static bool blocked = false;
    int16_t front       = Front_mm;
    bool near           = Mode == FLIGHT_MODE && front < (blocked ? FRONT_CLEAR_MM : FRONT_STOP_MM);
    if (near) {
        if (STICK_PITCH_SIGN * Stick[ELEVATOR] > 0) Stick[ELEVATOR] = 0;  // no forward
        if (front < FRONT_BACKOFF_MM) Stick[ELEVATOR] = -STICK_PITCH_SIGN * BACKOFF_STICK;
    }
    if (near != blocked) {
        blocked = near;
        if (near)
            link_log('W', "obstacle ahead %.2f m: forward blocked", front / 1000.0f);
        else if (Mode == FLIGHT_MODE)
            link_log('I', "path ahead clear");
    }

    if (Mode != Last_mode) {
        link_log('I', "mode %s -> %s", Last_mode == 255 ? "-" : mode_name(Last_mode), mode_name(Mode));
        Last_mode = Mode;
    }
}

int mission_telemetry(char *buf, size_t len) {
    bool flying = (Mode == FLIGHT_MODE) || (Mode == AUTO_LANDING_MODE);
    float ft    = flying ? (millis() - Flight_start_ms) / 1000.0f : 0.0f;
    int n = snprintf(buf, len, "mode=%s;alt=%.3f;ref=%.2f;bat=%.2f;roll=%.1f;pitch=%.1f;yaw=%.1f;front=%d;ft=%.1f;link=%d",
                     mode_name(Mode), (float)Altitude2, flying ? (float)Alt_ref : (float)P_alt, (float)Voltage,
                     Roll_angle * (float)RAD_TO_DEG, Pitch_angle * (float)RAD_TO_DEG, Yaw_angle * (float)RAD_TO_DEG,
                     (int)Front_mm, ft, (int)rc_isconnected());
    return n < (int)len ? n : (int)len - 1;
}
