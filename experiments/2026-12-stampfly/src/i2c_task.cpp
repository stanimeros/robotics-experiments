// See i2c_task.hpp.
#include "i2c_task.hpp"
#include <Arduino.h>
#include <INA3221.h>
#include "baro.hpp"
#include "flight_control.hpp"
#include "sensor.hpp"
#include "tof.hpp"

extern INA3221 ina3221;  // sensor.cpp

volatile uint32_t Tof_seq = 0;
volatile int16_t Tof_bottom_mm = 0, Tof_front_mm = 0;
volatile uint32_t Tof_t_us = 0;
volatile float Vbat_raw = 0.0f;

static void task_i2c(void *) {
    uint32_t last_v = 0, last_b = 0;
    uint8_t front_cnt = 0;
    for (;;) {
        const uint32_t now = millis();
        if (ToF_bottom_data_ready_flag) {  // set by the ToF's interrupt, ~30 Hz
            ToF_bottom_data_ready_flag = 0;
            const int16_t r = tof_bottom_get_range();
            // Front: every reading while parked (stock), about 10 Hz in flight (obstacle stop)
            if (Mode == PARKING_MODE || ++front_cnt >= 3) {
                front_cnt    = 0;
                Tof_front_mm = tof_front_get_range();
            }
            Tof_bottom_mm = r;
            Tof_t_us      = micros();
            Tof_seq       = Tof_seq + 1;  // last: the loop reads the values after it sees this change
        }
        if (now - last_v >= 20) {
            last_v   = now;
            Vbat_raw = ina3221.getVoltage(INA3221_CH2);
        }
        if (now - last_b >= 40) {
            last_b = now;
            baro_update();
        }
        vTaskDelay(1);
    }
}

void i2c_task_start(void) {
    Vbat_raw = ina3221.getVoltage(INA3221_CH2);
    xTaskCreatePinnedToCore(task_i2c, "TaskI2C", 1024 * 4, NULL, 3, NULL, 0);
}
