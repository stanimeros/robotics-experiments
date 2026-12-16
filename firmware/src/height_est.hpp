// A second height / climb speed estimate, for the black box only: nothing flies on it yet (fw 0.9.3).
// The flying estimate (alt_kalman) gets the accelerometer in g where it needs m/s^2, so about 10x too weak, and after two
// 0.1 s filters; the ToF height itself comes 0.2-0.5 s late (default PID flights, 2026-12-16). Here the accelerometer
// gives the motion, and the ToF corrects it against what was estimated HE_LATE_S ago.
#pragma once
void height_est_reset(void);  // forget the last flight: start again from the next ToF height
void height_est_update(float tof_m, float up_g, float dt);  // every loop; up_g: upward push, 1 = hovering or at rest
float height_est_push_g(void);    // mean up_g since the last call, for the black box
extern volatile float Est_height;  // m
extern volatile float Est_climb;   // m/s
