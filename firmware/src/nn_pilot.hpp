// The pilot network flies the whole flight (fw 0.9.0, end to end): from the take-off command it drives the motors --
// take-off (up held to the take-off height), the app's sticks, landing (down held at 0.3 m/s) -- and the firmware's
// auto_landing() cuts the motors below 0.1 m. On tilt > 25 deg, over 1.5 m, height 0.3 m off, a stale height sensor or a
// roll/pitch/yaw output pinned at its limit, or a failsafe landing (link, battery, barometer) the PID lands it (nn_pilot.cpp, supervise()). NN_REAL_CONTROL 0 = shadow.
// Inputs are built exactly like Pilot.obs() in nn/rl_pilot.py; weights in nn_pilot_weights.h (rl_pilot.py export).
#pragma once
#include <stdint.h>

void nn_pilot_init(void);    // checks the forward pass against the exported test vector, logs the result
void nn_pilot_update(void);  // call once per loop, after the PID chain has set its references

extern volatile float Nn_out[4];  // last outputs: thrust, roll, pitch, yaw push (-1..1)
extern volatile uint16_t Nn_us;   // time of the last forward pass, microseconds
extern volatile uint8_t Nn_ok;    // 1 = self-test passed
extern volatile uint8_t Nn_selected;  // 1 = the network flies the next take-off, 0 = the PID (app switch, PID at power-on)
extern volatile uint8_t Nn_active;  // 1 = the network is driving the motors (rate_control uses nn_pilot_duty)
void nn_pilot_duty(float duty[4]);  // its motor duties FR, FL, RR, RL (before the duty filter and 0..0.95 clamp)
