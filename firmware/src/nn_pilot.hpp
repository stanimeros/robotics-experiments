// The pilot network. It runs next to the PID chain every 2nd loop while flying or landing (shadow), and once per
// flight it flies for real: right after the PID's climb (>= 0.3 m, within 0.1 m of the
// height target) it drives the motors, following the app's
// sticks, until landing. The PID only takes off and lands: on tilt > 25 deg, height 0.3 m off, a stale height
// sensor or an output pinned at its limit the drone lands (nn_pilot.cpp, supervise()). NN_REAL_CONTROL 0 = shadow. Outputs: thrust, roll, pitch, yaw push, each -1..1.
// Inputs are built exactly like Pilot.obs() in nn/rl_pilot.py; weights in nn_pilot_weights.h (rl_pilot.py export).
#pragma once
#include <stdint.h>

void nn_pilot_init(void);    // checks the forward pass against the exported test vector, logs the result
void nn_pilot_update(void);  // call once per loop, after the PID chain has set its references

extern volatile float Nn_out[4];  // last outputs: thrust, roll, pitch, yaw push (-1..1)
extern volatile uint16_t Nn_us;   // time of the last forward pass, microseconds
extern volatile uint8_t Nn_ok;    // 1 = self-test passed
extern volatile uint8_t Nn_active;  // 1 = the network is driving the motors (rate_control uses nn_pilot_duty)
void nn_pilot_duty(float duty[4]);  // its motor duties FR, FL, RR, RL (before the duty filter and 0..0.95 clamp)
