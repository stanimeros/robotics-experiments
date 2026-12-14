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

// Radio link: RoboLink over BLE (see docs/robolink-protocol.md at the repo root).
// Replaces the stock ESP-NOW joystick link. The flight code still reads Stick[],
// which this file holds fixed at "auto altitude, sticks centred"; flying is driven
// by the mission requests in mission.cpp instead of sticks.

#include "rc.hpp"
#include <Arduino.h>
#include <NimBLEDevice.h>
#include <esp_mac.h>
#include "flight_control.hpp"
#include "mission.hpp"

#define RL_SERVICE_UUID "6e0f0000-7a1c-4b2e-9c3d-52a1f0e4b7d1"
#define RL_INFO_UUID    "6e0f0001-7a1c-4b2e-9c3d-52a1f0e4b7d1"
#define RL_CMD_UUID     "6e0f0002-7a1c-4b2e-9c3d-52a1f0e4b7d1"
#define RL_TELEM_UUID   "6e0f0003-7a1c-4b2e-9c3d-52a1f0e4b7d1"
#define RL_LOG_UUID     "6e0f0004-7a1c-4b2e-9c3d-52a1f0e4b7d1"

#define LINK_TIMEOUT_MS 500  // no heartbeat for this long = link lost = auto land

// Manual sticks "s:x,y,z", each -1..1 (x right, y forward, z up).
// The flight code tilts 36 deg at Stick = 1, so 0.28 caps the tilt at about 10 deg.
#define STICK_TILT_SCALE 0.28f
#define STICK_CLIMB_SCALE 0.6f  // auto altitude: target moves 0.24 m/s at full stick
// Flip a sign if the drone moves the wrong way on the first tethered test
#define STICK_ROLL_SIGN  1.0f
#define STICK_PITCH_SIGN 1.0f
#define LOG_LINE_LEN    120
#define LOG_QUEUE_LEN   24

// Kept for the stock code that still references them
volatile uint16_t Connect_flag = 0;
volatile uint8_t MyMacAddr[6];
volatile uint8_t Rc_err_flag = 0;
volatile float Stick[16];
volatile uint8_t Recv_MAC[3];

static volatile uint32_t Last_heartbeat_ms = 0;
static volatile bool Ble_connected         = false;
static NimBLECharacteristic *Telem_char    = nullptr;
static NimBLECharacteristic *Log_char      = nullptr;
static QueueHandle_t Log_queue             = nullptr;

static const char *MANIFEST =
    "{\"v\":1,\"type\":\"stampfly\",\"name\":\"StampFly\",\"fw\":\"0.1.0\","
    "\"heartbeat_ms\":50,\"failsafe_ms\":500,"
    "\"telemetry\":["
    "{\"k\":\"mode\",\"label\":\"Mode\"},"
    "{\"k\":\"alt\",\"label\":\"Altitude\",\"unit\":\"m\",\"min\":0,\"max\":1.5},"
    "{\"k\":\"ref\",\"label\":\"Target\",\"unit\":\"m\"},"
    "{\"k\":\"bat\",\"label\":\"Battery\",\"unit\":\"V\",\"min\":3.3,\"max\":4.2},"
    "{\"k\":\"roll\",\"label\":\"Roll\",\"unit\":\"deg\"},"
    "{\"k\":\"pitch\",\"label\":\"Pitch\",\"unit\":\"deg\"},"
    "{\"k\":\"yaw\",\"label\":\"Yaw\",\"unit\":\"deg\"},"
    "{\"k\":\"front\",\"label\":\"Front\",\"unit\":\"mm\"},"
    "{\"k\":\"ft\",\"label\":\"Flight time\",\"unit\":\"s\"}],"
    "\"controls\":["
    "{\"id\":\"takeoff\",\"label\":\"Hop\",\"kind\":\"tap\",\"style\":\"primary\"},"
    "{\"id\":\"land\",\"label\":\"Land\",\"kind\":\"tap\",\"style\":\"warn\"},"
    "{\"id\":\"kill\",\"label\":\"Kill\",\"kind\":\"hold\",\"style\":\"danger\"}],"
    "\"sticks\":true,"
    "\"params\":["
    "{\"k\":\"alt\",\"label\":\"Height\",\"unit\":\"m\",\"min\":0.15,\"max\":1.0,\"step\":0.05,\"val\":0.3},"
    "{\"k\":\"hover\",\"label\":\"Hover\",\"unit\":\"s\",\"min\":1,\"max\":15,\"step\":1,\"val\":5}]}";

void link_log(char level, const char *fmt, ...) {
    char line[LOG_LINE_LEN];
    line[0] = level;
    line[1] = '|';
    va_list args;
    va_start(args, fmt);
    vsnprintf(line + 2, sizeof(line) - 2, fmt, args);
    va_end(args);
    USBSerial.printf("%s\r\n", line);
    if (Log_queue) xQueueSend(Log_queue, line, 0);  // never block the flight loop
}

static void handle_command(const std::string &cmd) {
    Last_heartbeat_ms = millis();
    if (cmd == "hb") return;
    if (cmd.rfind("s:", 0) == 0) {
        float x = 0, y = 0, z = 0;
        if (sscanf(cmd.c_str() + 2, "%f,%f,%f", &x, &y, &z) != 3) return;
        x = constrain(x, -1.0f, 1.0f);
        y = constrain(y, -1.0f, 1.0f);
        z = constrain(z, -1.0f, 1.0f);
        if (Mode != FLIGHT_MODE) x = y = z = 0;  // sticks only act while flying
        Stick[AILERON]  = STICK_ROLL_SIGN * STICK_TILT_SCALE * x;
        Stick[ELEVATOR] = STICK_PITCH_SIGN * STICK_TILT_SCALE * y;
        Stick[THROTTLE] = STICK_CLIMB_SCALE * z;
        if (x != 0 || y != 0 || z != 0) mission_manual_input();
        return;
    }
    if (cmd.rfind("c:", 0) == 0) {
        mission_request(cmd.substr(2).c_str());
    } else if (cmd.rfind("p:", 0) == 0) {
        size_t eq = cmd.find('=');
        if (eq == std::string::npos) return;
        mission_set_param(cmd.substr(2, eq - 2).c_str(), atof(cmd.substr(eq + 1).c_str()));
    } else {
        link_log('W', "unknown command '%s'", cmd.c_str());
    }
}

class ServerCallbacks : public NimBLEServerCallbacks {
    void onConnect(NimBLEServer *server, ble_gap_conn_desc *desc) override {
        Ble_connected = true;
        // 15-30 ms interval for low command latency, 2 s supervision timeout
        server->updateConnParams(desc->conn_handle, 12, 24, 0, 200);
        link_log('I', "phone connected");
    }
    void onDisconnect(NimBLEServer *server) override {
        Ble_connected     = false;
        Last_heartbeat_ms = 0;
        link_log('W', "phone disconnected");
    }
};

class CommandCallbacks : public NimBLECharacteristicCallbacks {
    void onWrite(NimBLECharacteristic *c) override {
        std::string v = c->getValue();
        handle_command(v);
    }
};

static void task_link(void *) {
    char line[LOG_LINE_LEN];
    char telem[200];
    for (;;) {
        // Telemetry at 10 Hz
        if (Ble_connected && Telem_char) {
            int n = mission_telemetry(telem, sizeof(telem));
            Telem_char->setValue((uint8_t *)telem, n);
            Telem_char->notify();
        }
        // Drain queued log lines
        while (Log_queue && xQueueReceive(Log_queue, line, 0) == pdTRUE) {
            if (Ble_connected && Log_char) {
                Log_char->setValue((uint8_t *)line, strlen(line));
                Log_char->notify();
            }
        }
        vTaskDelay(100 / portTICK_PERIOD_MS);
    }
}

void rc_init(void) {
    for (uint8_t i = 0; i < 16; i++) Stick[i] = 0.0;
    Stick[CONTROLMODE]    = ANGLECONTROL;
    Stick[ALTCONTROLMODE] = AUTO_ALT;

    Log_queue = xQueueCreate(LOG_QUEUE_LEN, LOG_LINE_LEN);

    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    memcpy((void *)MyMacAddr, mac, 6);
    char name[24];
    snprintf(name, sizeof(name), "StampFly-%02X%02X", mac[4], mac[5]);

    NimBLEDevice::init(name);
    NimBLEDevice::setPower(ESP_PWR_LVL_P9);
    NimBLEDevice::setMTU(247);

    NimBLEServer *server = NimBLEDevice::createServer();
    server->setCallbacks(new ServerCallbacks());
    NimBLEService *svc = server->createService(RL_SERVICE_UUID);

    NimBLECharacteristic *info = svc->createCharacteristic(RL_INFO_UUID, NIMBLE_PROPERTY::READ);
    info->setValue(std::string(MANIFEST));

    NimBLECharacteristic *cmd =
        svc->createCharacteristic(RL_CMD_UUID, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
    cmd->setCallbacks(new CommandCallbacks());

    Telem_char = svc->createCharacteristic(RL_TELEM_UUID, NIMBLE_PROPERTY::NOTIFY);
    Log_char   = svc->createCharacteristic(RL_LOG_UUID, NIMBLE_PROPERTY::NOTIFY);
    svc->start();

    NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
    adv->addServiceUUID(RL_SERVICE_UUID);
    adv->setScanResponse(true);
    adv->start();

    xTaskCreatePinnedToCore(task_link, "TaskLink", 1024 * 6, NULL, 1, NULL, 0);
    USBSerial.printf("RoboLink BLE advertising as %s\r\n", name);
}

// Called from the 400 Hz loop while flying
uint8_t rc_isconnected(void) {
    uint32_t last = Last_heartbeat_ms;
    return Ble_connected && last != 0 && (millis() - last) < LINK_TIMEOUT_MS;
}

// ESP-NOW telemetry from the stock code is not used any more
uint8_t telemetry_send(uint8_t *data, uint16_t datalen) {
    return 0;
}

void send_peer_info(void) {
}

void rc_end(void) {
}

void rc_demo() {
}
