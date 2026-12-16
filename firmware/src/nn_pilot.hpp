// The pilot network flies the whole flight when the app's switch says Network (fw 0.11.0): from the first loop of the
// take-off it drives the motors -- up to the take-off height, the app's sticks, landing -- and the motors are cut at 5 cm.
// The network and what it sees are in nn_core.hpp (checked against training by nn/nn_core_check.py); weights in
// nn_pilot_weights.h (nn/rl_pilot.py export). The PID is the safety net: on tilt > 25 deg, over 1.5 m, height 0.3 m off,
// a stale height sensor, an output pinned at its limit or a failsafe landing (link, battery, barometer) it lands it.
#pragma once
#include <stdint.h>

void nn_pilot_init(void);    // checks the forward pass against the exported test vector, times it, logs both
void nn_pilot_update(void);  // every loop, before the motors are written (rate_control)

extern volatile float Nn_out[4];      // last outputs: thrust, roll, pitch, yaw push (-1..1)
extern volatile uint16_t Nn_us;       // time of the last step, microseconds
extern volatile uint8_t Nn_ok;        // 1 = self-test passed
extern volatile uint8_t Nn_selected;  // 1 = the network flies the next take-off, 0 = the PID (app switch, PID at power-on)
extern volatile uint8_t Nn_active;    // 1 = the network is driving the motors
void nn_pilot_duty(float duty[4]);    // its motor duties FR, FL, RR, RL (before the duty filter and 0..0.95 clamp)
