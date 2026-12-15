// Neural-network height controller, SHADOW MODE: it runs next to the PID every 4th loop (100 Hz) while flying,
// and its output is only recorded in the black box. It never touches the motors.
// Trained in simulation by nn/rl_height.py; weights in nn_height_weights.h (generated, `rl_height.py export`).
#pragma once
#include <stdint.h>

void nn_height_init(void);    // checks the forward pass against the exported test vector
void nn_height_update(void);  // call once per 400 Hz loop

extern volatile float Nn_action;    // last output, -1..1: duty would be hover_duty * (1 + 0.15 * a)
extern volatile uint16_t Nn_us;     // time of the last forward pass, microseconds
extern volatile uint8_t Nn_ok;      // 1 = self-test passed (the network is the one that was exported)
