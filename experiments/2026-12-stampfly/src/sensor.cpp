/*
 * MIT License
 *
 * Copyright (c) 2024 Kouhei Ito
 * Copyright (c) 2024 M5Stack
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

#include "sensor.hpp"
#include "imu.hpp"
#include "tof.hpp"
#include "flight_control.hpp"
#include "rc.hpp"

Madgwick Drone_ahrs;
Alt_kalman EstimatedAltitude;

INA3221 ina3221(INA3221_ADDR40_GND);  // Set I2C address to 0x40 (A0 pin -> GND)
Filter acc_filter;
Filter az_filter;
Filter voltage_filter;
Filter raw_ax_filter;
Filter raw_ay_filter;
Filter raw_az_filter;
Filter raw_az_d_filter;
Filter raw_gx_filter;
Filter raw_gy_filter;
Filter raw_gz_filter;
Filter alt_filter;

// Sensor data
volatile float Roll_angle = 0.0f, Pitch_angle = 0.0f, Yaw_angle = 0.0f;
volatile float Roll_rate, Pitch_rate, Yaw_rate;
volatile float Roll_rate_offset = 0.0f, Pitch_rate_offset = 0.0f, Yaw_rate_offset = 0.0f;
volatile float Accel_z_d;
volatile float Accel_z_offset = 0.0f;
volatile float Accel_x_raw, Accel_y_raw, Accel_z_raw;
volatile float Accel_x, Accel_y, Accel_z;
volatile float Roll_rate_raw, Pitch_rate_raw, Yaw_rate_raw;
volatile float Mx, My, Mz, Mx0, My0, Mz0, Mx_ave, My_ave, Mz_ave;
volatile int16_t RawRange      = 0;
volatile int16_t Range         = 0;
volatile int16_t RawRangeFront = 0;
volatile int16_t RangeFront    = 0;
volatile int16_t Front_mm      = 9999;
volatile float Trim_roll = 0.0f, Trim_pitch = 0.0f;  // level trim in rad, set by mission.cpp calibration  // front distance for obstacle stop, 9999 = nothing seen
volatile float Altitude        = 0.0f;
volatile float Altitude2       = 0.0f;
volatile float Clearance       = 0.0f;  // real distance to whatever is below (m), furniture included

// Room height, not distance to whatever is below. The bottom ToF only measures the distance straight down, so
// over a bed the drone held 1 m above the mattress and climbed on its own (black box flight 14).
// A bed edge is not one jump: the laser footprint slides onto it, so the reading slides 0.4 m in ~0.4 s, a few
// cm per sample (flight 19: 0.96 -> 0.54 m). So look at the change over TERRAIN_WINDOW samples (~0.17 s) and
// subtract how far the drone really moved by the accelerometer (Inertial_mm: the height estimate itself follows the
// laser and cannot tell). A real climb or sink shows in both; more than TERRAIN_STEP_MM left over is an object
// below: it goes into Terrain_offset_mm and the height stays continuous. (Not the commanded climb: in flight 12 it
// really sank 0.5 m while asking to climb.) Off during takeoff and near the ground. Landing and touchdown use
// Clearance, so it still lands on top of the bed.
#define TERRAIN_STEP_MM        80
#define TERRAIN_WINDOW         5     // samples (30 Hz)
#define TERRAIN_SETTLE_SAMPLES 105   // ~3.5 s after the motors start: takeoff climb done
#define TERRAIN_MIN_MM         150   // below this: ground effect, landing, touchdown
#define TERRAIN_TRUST_MM       1150  // above this the ToF is near its ~1.25 m limit and is not trusted
#define TERRAIN_OFFSET_MAX     1000
#define TERRAIN_VEL_TAU        1.0f  // s: the accelerometer speed is pulled to the estimate this slowly
static int16_t Terrain_offset_mm = 0;
static float Inertial_vel = 0.0f;    // m/s, accelerometer-driven climb speed
static float Inertial_mm  = 0.0f;    // integrated climb, only differences over a window are used
volatile float Alt_velocity    = 0.0f;
volatile float Az              = 0.0;
volatile float Az_bias         = 0.0;
int16_t deltaX, deltaY;

volatile uint16_t Offset_counter = 0;

volatile float Voltage;
float Acc_norm = 0.0f;
// quat_t Quat;
float Over_g = 0.0f, Over_rate = 0.0f;
uint8_t OverG_flag                  = 0;
uint8_t Range0flag                  = 0;
volatile uint8_t Under_voltage_flag = 0;
// volatile uint8_t ToF_bottom_data_ready_flag;
// volatile uint16_t Range=1000;

uint8_t scan_i2c() {
    USBSerial.println("I2C scanner. Scanning ...");
    delay(50);
    byte count = 0;
    for (uint8_t i = 1; i < 127; i++) {
        Wire1.beginTransmission(i);        // Begin I2C transmission Address (i)
        if (Wire1.endTransmission() == 0)  // Receive 0 = success (ACK response)
        {
            USBSerial.print("Found address: ");
            USBSerial.print(i, DEC);
            USBSerial.print(" (0x");
            USBSerial.print(i, HEX);
            USBSerial.println(")");
            count++;
        }
    }
    USBSerial.print("Found ");
    USBSerial.print(count, DEC);  // numbers of devices
    USBSerial.println(" device(s).");
    return count;
}

void sensor_reset_offset(void) {
    Roll_rate_offset  = 0.0f;
    Pitch_rate_offset = 0.0f;
    Yaw_rate_offset   = 0.0f;
    Accel_z_offset    = 0.0f;
    Offset_counter    = 0;
}

void sensor_calc_offset_avarage(void) {
    Roll_rate_offset  = (Offset_counter * Roll_rate_offset + Roll_rate_raw) / (Offset_counter + 1);
    Pitch_rate_offset = (Offset_counter * Pitch_rate_offset + Pitch_rate_raw) / (Offset_counter + 1);
    Yaw_rate_offset   = (Offset_counter * Yaw_rate_offset + Yaw_rate_raw) / (Offset_counter + 1);
    Accel_z_offset    = (Offset_counter * Accel_z_offset + Accel_z_raw) / (Offset_counter + 1);

    Offset_counter++;
}

void test_voltage(void) {
    for (uint16_t i = 0; i < 1000; i++) {
        USBSerial.printf("Voltage[%03d]:%f\n\r", i, ina3221.getVoltage(INA3221_CH2));
    }
}

void ahrs_reset(void) {
    Drone_ahrs.reset();
}

void ahrs_set_gain(float beta) {
    Drone_ahrs.set_gain(beta);
}

void sensor_init() {
    // beep_init();

    Wire1.begin(SDA_PIN, SCL_PIN, 400000UL);
    if (scan_i2c() == 0) {
        USBSerial.printf("No I2C device!\r\n");
        USBSerial.printf("Can not boot AtomFly2.\r\n");
        while (1);
    }

    tof_init();
    imu_init();
    Drone_ahrs.begin(400.0);
    ina3221.begin(&Wire1);
    ina3221.reset();
    voltage_filter.set_parameter(0.005, 0.0025);

    uint16_t cnt = 0;
    while (cnt < 10) {
        if (ToF_bottom_data_ready_flag) {
            ToF_bottom_data_ready_flag = 0;
            cnt++;
            USBSerial.printf("%d %d\n\r", cnt, tof_bottom_get_range());
        }
    }
    delay(10);

    // Acceleration filter
    acc_filter.set_parameter(0.005, 0.0025);

    raw_ax_filter.set_parameter(0.003, 0.0025);
    raw_ay_filter.set_parameter(0.003, 0.0025);
    raw_az_filter.set_parameter(0.003, 0.0025);

    raw_gx_filter.set_parameter(0.003, 0.0025);
    raw_gy_filter.set_parameter(0.003, 0.0025);
    raw_gz_filter.set_parameter(0.003, 0.0025);

    raw_az_d_filter.set_parameter(0.1, 0.0025);  // alt158
    az_filter.set_parameter(0.1, 0.0025);        // alt158
    alt_filter.set_parameter(0.005, 0.0025);
}

float sensor_read(void) {
    float acc_x, acc_y, acc_z, gyro_x, gyro_y, gyro_z;
    float ax, ay, az, gx, gy, gz, acc_norm, rate_norm;
    float filterd_v;
    static float dp, dq, dr;
    static uint16_t dcnt = 0u;
    int16_t deff;
    static int16_t old_range[4]    = {0};
    static float alt_time          = 0.0f;
    static float sensor_time       = 0.0f;
    static float old_alt_time      = 0.0f;
    static uint8_t first_flag      = 0;
    static uint8_t preMode         = 0;
    static uint8_t outlier_counter = 0;
    const uint8_t interval         = 400 / 30 + 1;
    float old_sensor_time          = 0.0;
    uint32_t st;
    float sens_interval;
    float h;
    static float opt_interval = 0.0;

    st              = micros();
    old_sensor_time = sensor_time;
    sensor_time     = (float)st * 1.0e-6;
    sens_interval   = sensor_time - old_sensor_time;
    opt_interval    = opt_interval + sens_interval;

    // 以下では航空工学の座標軸の取り方に従って
    // X軸：前後（前が正）左肩上がりが回転の正
    // Y軸：右左（右が正）頭上げが回転の正
    // Z軸：下上（下が正）右回りが回転の正
    // となる様に軸の変換を施しています
    // BMI270の座標軸の撮り方は
    // X軸：右左（右が正）頭上げが回転の正
    // Y軸：前後（前が正）左肩上がりが回転の正
    // Z軸：上下（上が正）左回りが回転の正

    // Get IMU raw data
    imu_update();  // IMUの値を読む前に必ず実行
    acc_x  = imu_get_acc_x();
    acc_y  = imu_get_acc_y();
    acc_z  = imu_get_acc_z();
    gyro_x = imu_get_gyro_x();
    gyro_y = imu_get_gyro_y();
    gyro_z = imu_get_gyro_z();

    // USBSerial.printf("%9.6f %9.6f %9.6f\n\r", Elapsed_time, sens_interval, acc_z);

    // Axis Transform
    Accel_x_raw    = acc_y;
    Accel_y_raw    = acc_x;
    Accel_z_raw    = -acc_z;
    Roll_rate_raw  = gyro_y;
    Pitch_rate_raw = gyro_x;
    Yaw_rate_raw   = -gyro_z;

    if ((Mode == PARKING_MODE) && (Mode != preMode))  // モードが遷移した時Static変数を初期化する。外れ値除去のバグ対策
    {
        first_flag   = 0;
        old_range[0] = 0;
        old_range[1] = 0;
        old_range[2] = 0;
        old_range[3] = 0;

        raw_ax_filter.reset();
        raw_ay_filter.reset();
        raw_az_filter.reset();
        raw_az_d_filter.reset();

        raw_gx_filter.reset();
        raw_gy_filter.reset();
        raw_gz_filter.reset();

        az_filter.reset();
        alt_filter.reset();

        acc_filter.reset();
    }

    if (Mode > AVERAGE_MODE) {
        Accel_x   = raw_ax_filter.update(Accel_x_raw, Interval_time);
        Accel_y   = raw_ay_filter.update(Accel_y_raw, Interval_time);
        Accel_z   = raw_az_filter.update(Accel_z_raw, Interval_time);
        Accel_z_d = raw_az_d_filter.update(Accel_z_raw - Accel_z_offset, Interval_time);

        Roll_rate  = raw_gx_filter.update(Roll_rate_raw - Roll_rate_offset, Interval_time);
        Pitch_rate = raw_gy_filter.update(Pitch_rate_raw - Pitch_rate_offset, Interval_time);
        Yaw_rate   = raw_gz_filter.update(Yaw_rate_raw - Yaw_rate_offset, Interval_time);

        Drone_ahrs.updateIMU((Pitch_rate) * (float)RAD_TO_DEG, (Roll_rate) * (float)RAD_TO_DEG,
                             -(Yaw_rate) * (float)RAD_TO_DEG, Accel_y, Accel_x, -Accel_z);
        Roll_angle  = Drone_ahrs.getPitch() * (float)DEG_TO_RAD - Trim_roll;
        Pitch_angle = Drone_ahrs.getRoll() * (float)DEG_TO_RAD - Trim_pitch;
        Yaw_angle   = -Drone_ahrs.getYaw() * (float)DEG_TO_RAD;

        // for debug
        // USBSerial.printf("%6.3f %7.4f %6.3f %6.3f %6.3f %6.3f %6.3f %6.3f\n\r",
        //   Elapsed_time, Interval_time, acc_x, acc_y, acc_z, gyro_x, gyro_y, gyro_z);

        // Get Altitude (30Hz)
        Az = az_filter.update(-Accel_z_d, sens_interval);

        if (dcnt > interval) {
            if (ToF_bottom_data_ready_flag) {
                dcnt                       = 0u;
                old_alt_time               = alt_time;
                alt_time                   = micros() * 1.0e-6;
                h                          = alt_time - old_alt_time;
                ToF_bottom_data_ready_flag = 0;

                // 距離の値の更新
                // old_range[0] = dist;
                RawRange = tof_bottom_get_range();
                // Front ToF: every cycle while parked (stock), about 10 Hz in flight (obstacle stop)
                static uint8_t front_cnt = 0;
                if (Mode == PARKING_MODE || ++front_cnt >= 3) {
                    front_cnt     = 0;
                    RawRangeFront = tof_front_get_range();
                    Front_mm      = RawRangeFront > 0 ? RawRangeFront : 9999;
                }
                // USBSerial.printf("%9.6f %d\n\r", Elapsed_time, RawRange);
                if (RawRange > 20) {
                    Range = RawRange;
                }
                if (RawRangeFront > 0.01) {
                    RangeFront = RawRangeFront;
                }

                // 外れ値処理
                deff = Range - old_range[1];
                if (deff > 500 && outlier_counter < 2) {
                    Range = old_range[1] + (old_range[1] - old_range[3]) / 2;
                    outlier_counter++;
                } else if (deff < -500 && outlier_counter < 2) {
                    Range = old_range[1] + (old_range[1] - old_range[3]) / 2;
                    outlier_counter++;
                }
                // old_range[3] = old_range[2];
                // old_range[2] = old_range[1];
                // old_range[1] = Range;
                else {
                    outlier_counter = 0;
                    old_range[3]    = old_range[2];
                    old_range[2]    = old_range[1];
                    old_range[1]    = Range;
                }

                // Terrain steps (see TERRAIN_STEP_MM)
                static int16_t hist[TERRAIN_WINDOW + 1];  // hist[0] newest
                static float moved[TERRAIN_WINDOW + 1];   // Inertial_mm at each sample
                static uint8_t hist_n           = 0;
                static uint16_t airborne_samples = 0;
                const bool airborne = Mode == FLIGHT_MODE || Mode == AUTO_LANDING_MODE;
                if (!airborne) {
                    Terrain_offset_mm = 0;
                    hist_n            = 0;
                    airborne_samples  = 0;
                } else {
                    if (airborne_samples < 0xFFFF) airborne_samples++;
                    for (int i = TERRAIN_WINDOW; i > 0; i--) {
                        hist[i]  = hist[i - 1];
                        moved[i] = moved[i - 1];
                    }
                    hist[0]  = Range;
                    moved[0] = Inertial_mm;
                    if (hist_n < TERRAIN_WINDOW + 1) hist_n++;
                    const bool trusted = Range > TERRAIN_MIN_MM && Range < TERRAIN_TRUST_MM &&
                                         hist[TERRAIN_WINDOW] > TERRAIN_MIN_MM && hist[TERRAIN_WINDOW] < TERRAIN_TRUST_MM;
                    if (airborne_samples > TERRAIN_SETTLE_SAMPLES && hist_n > TERRAIN_WINDOW && trusted) {
                        const float real_mm = moved[0] - moved[TERRAIN_WINDOW];
                        const int16_t step  = (int16_t)((Range - hist[TERRAIN_WINDOW]) - real_mm);
                        if (abs(step) > TERRAIN_STEP_MM) {
                            Terrain_offset_mm =
                                constrain(Terrain_offset_mm - step, -TERRAIN_OFFSET_MAX, TERRAIN_OFFSET_MAX);
                            hist_n = 1;  // measure the rest of the edge from here
                            link_log('I', "%s below: %+.2f m, height kept", step < 0 ? "object" : "edge",
                                     -step / 1000.0f);
                        }
                    }
                }

                // USBSerial.printf("%9.6f, %9.6f, %9.6f, %9.6f, %9.6f\r\n",Elapsed_time,Altitude/1000.0,  Altitude2,
                // Alt_velocity,-(Accel_z_raw - Accel_z_offset)*9.81/(-Accel_z_offset));
            }
        } else
            dcnt++;

        Clearance = (float)Range / 1000.0f;
        Altitude  = alt_filter.update((float)(Range + Terrain_offset_mm) / 1000.0f, Interval_time);
        if (first_flag == 1)
            EstimatedAltitude.update(Altitude, Az, Interval_time);
        else
            first_flag = 1;
        Altitude2 = EstimatedAltitude.Altitude;
        // MAX_ALTを超えたら高度下げる（自動着陸）
        if ((Altitude2 > ALT_LIMIT && Alt_flag >= 1 && Flip_flag == 0) || RawRange == 0)
            Range0flag++;
        else
            Range0flag = 0;
        if (Range0flag > RNAGE0FLAG_MAX) Range0flag = RNAGE0FLAG_MAX;
        Alt_velocity = EstimatedAltitude.Velocity;
        Az_bias      = EstimatedAltitude.Bias;
        // Accelerometer climb speed for the terrain check, pulled slowly (TERRAIN_VEL_TAU) to the estimate so the
        // accelerometer bias cannot run away, but too slowly to follow a bed edge (~0.3 s)
        if (Mode == FLIGHT_MODE || Mode == AUTO_LANDING_MODE) {
            Inertial_vel += ((Az - Az_bias) + (Alt_velocity - Inertial_vel) / TERRAIN_VEL_TAU) * Interval_time;
            Inertial_mm += Inertial_vel * Interval_time * 1000.0f;
        } else {
            Inertial_vel = 0.0f;
            Inertial_mm  = 0.0f;
        }
        // USBSerial.printf("Sens=%f Az=%f Altitude=%f Velocity=%f Bias=%f\n\r",Altitude, Az, Altitude2, Alt_velocity,
        // Az_bias);
    }

    // Accel fail safe
    acc_norm = sqrt(Accel_x * Accel_x + Accel_y * Accel_y + Accel_z_d * Accel_z_d);
    Acc_norm = acc_filter.update(acc_norm, Control_period);
    if (Acc_norm > 2.0) {
        OverG_flag = 1;
        if (Over_g == 0.0) Over_g = acc_norm;
    }

    // Battery voltage check
    Voltage   = ina3221.getVoltage(INA3221_CH2);
    filterd_v = voltage_filter.update(Voltage, Control_period);

    if (Under_voltage_flag != UNDER_VOLTAGE_COUNT) {
        if (filterd_v < POWER_LIMIT)
            Under_voltage_flag++;
        else
            Under_voltage_flag = 0;
        if (Under_voltage_flag > UNDER_VOLTAGE_COUNT) Under_voltage_flag = UNDER_VOLTAGE_COUNT;
    }

    preMode = Mode;  // 今のモードを記憶

    uint32_t et = micros();
    // USBSerial.printf("Sensor read %f %f %f\n\r", (mt-st)*1.0e-6, (et-mt)*1e-6, (et-st)*1.0e-6);
    return (et - st) * 1.0e-6;
}