// The pilot network, SHADOW MODE: it runs next to the PID chain every 2nd loop while flying or landing and its four
// outputs (thrust, roll, pitch, yaw push, each -1..1) are only recorded in the black box. It never drives the motors.
// Inputs are built exactly like Pilot.obs() in nn/rl_pilot.py; weights in nn_pilot_weights.h (rl_pilot.py export).
#pragma once
#include <stdint.h>

void nn_pilot_init(void);    // checks the forward pass against the exported test vector, logs the result
void nn_pilot_update(void);  // call once per loop, after the PID chain has set its references

extern volatile float Nn_out[4];  // last outputs: thrust, roll, pitch, yaw push (-1..1)
extern volatile uint16_t Nn_us;   // time of the last forward pass, microseconds
extern volatile uint8_t Nn_ok;    // 1 = self-test passed
