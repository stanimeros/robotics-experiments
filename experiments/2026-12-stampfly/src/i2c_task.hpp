// The slow I2C sensors (bottom and front ToF, barometer, battery monitor) on their own task on core 0.
//
// Reading them inside the 400 Hz loop stalled it: the loop waits on the bus, and every cycle with a ToF or
// barometer read ran past its 2.5 ms slot and lost a timer tick. About 61 such cycles a second (ToF 30, front 10,
// barometer 21) = 18%, so the loop really ran at 338 Hz with 5 ms gaps (black box, all flights up to fw 0.5.1).
// Now the loop only takes the latest values. The IMU is on SPI and stays in the loop.
#pragma once
#include <stdint.h>

void i2c_task_start(void);         // after the sensors are initialised; nothing else may use Wire1 after this

extern volatile uint32_t Tof_seq;  // +1 with every new bottom ToF reading
extern volatile int16_t Tof_bottom_mm, Tof_front_mm;
extern volatile uint32_t Tof_t_us;  // micros() of the bottom reading
extern volatile float Vbat_raw;     // battery monitor, V (50 Hz)
