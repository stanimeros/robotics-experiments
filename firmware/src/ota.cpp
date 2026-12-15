// Firmware updates over WiFi (ArduinoOTA), so flashing needs no USB cable.
// Needs src/secrets.h (gitignored, copy secrets.example.h). Without it OTA is off.
// Updates are only accepted while parked: the OTA handler is not run in any other mode.
//   pio run -e ota -t upload      (Mac on the same WiFi, drone powered on battery)
#include "ota.hpp"
#include <Arduino.h>
#include "flight_control.hpp"
#include "rc.hpp"

#if __has_include("secrets.h")
#include "secrets.h"
#include <ArduinoOTA.h>
#include <NimBLEDevice.h>
#include <WiFi.h>

#define OTA_HOSTNAME "stampfly"  // reachable as stampfly.local

void motor_stop(void);

static void task_ota(void *) {
    bool started = false;
    for (;;) {
        if (!started && WiFi.status() == WL_CONNECTED) {
            ArduinoOTA.begin();
            started = true;
            link_log('I', "WiFi %s: OTA ready at %s.local", WiFi.localIP().toString().c_str(), OTA_HOSTNAME);
        }
        if (started && Mode == PARKING_MODE) ArduinoOTA.handle();
        vTaskDelay(50 / portTICK_PERIOD_MS);
    }
}

void ota_init(void) {
    WiFi.mode(WIFI_STA);  // modem sleep stays on: required when WiFi and BLE run together
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

    ArduinoOTA.setHostname(OTA_HOSTNAME);
    // WiFi shares the radio with BLE, so data can pause for more than the default 1 s
    ArduinoOTA.setTimeout(10000);
    ArduinoOTA.onStart([]() {
        motor_stop();
        NimBLEDevice::getAdvertising()->stop();  // give WiFi the radio during the update
        link_log('I', "firmware update over WiFi started");
    });
    ArduinoOTA.onEnd([]() { link_log('I', "firmware update done, restarting"); });
    ArduinoOTA.onError([](ota_error_t e) {
        link_log('E', "firmware update failed (error %d)", (int)e);
        NimBLEDevice::getAdvertising()->start();
    });

    xTaskCreatePinnedToCore(task_ota, "TaskOTA", 1024 * 6, NULL, 1, NULL, 0);
}

#else

void ota_init(void) {
    USBSerial.printf("OTA off: no src/secrets.h\r\n");
}

#endif
