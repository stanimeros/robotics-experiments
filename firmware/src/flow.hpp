#pragma once
#include <stdint.h>

// Floor sensor (PMW3901, like the one in a computer mouse): how fast the floor slides by, so how fast the drone moves.
// Position hold (poshold.hpp) steers with it.
// Body axes: x forward, y right. Works from ~8 cm up, over a floor with some texture.
extern volatile bool Flow_ok;              // the sensor answered with its ID at boot
extern volatile float Flow_vx, Flow_vy;    // speed over the floor, m/s
extern volatile float Flow_x, Flow_y;      // distance moved since boot or the last takeoff, m (forward/right, turns ignored)
extern volatile uint8_t Flow_quality;      // how much texture it sees
extern volatile float Flow_raw_vx, Flow_raw_vy;  // the last reading alone, not smoothed
extern volatile uint32_t Flow_seq;  // counts readings
extern volatile bool Flow_good;            // the last reading could be used

// Raw sums since the last flow_take(), for the black box
struct FlowSums {
    int16_t dx, dy;      // counts, sensor axes
    int16_t roll, pitch; // turn over the same time, rad * 10000
    uint8_t readings;
};

bool flow_init(void);                                             // after imu_init (same SPI bus)
void flow_update(float roll_rate, float pitch_rate, float dt);    // every loop; rad/s, s
void flow_reset(void);                                            // distance moved = 0
FlowSums flow_take(void);
