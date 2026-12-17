// WiFi CLI on TCP port 23: black box download and firmware updates, no web server.
// Needs src/secrets.h (gitignored, copy secrets.example.h). Without it WiFi is off.
// Served by the black box task while it is idle on the ground (WiFi traffic must not starve the BLE link in flight),
// and every command but `help` and `version` only while parked.
//
// One line per command; a text answer ends with a line "end", a refusal is one line "error: ...".
//   help, version
//   bb             -> "flight <seq> <samples> <events bytes> <bytes>" per saved flight
//   bb get <seq>   -> "BB <bytes>", then that many raw bytes (format: blackbox.cpp)
//   bb erase       -> every saved flight gone, numbering from 1 again
//   mem            -> RAM and flash, one JSON line
//   flow [reset]   -> floor sensor live, one JSON line (reset zeroes the distance moved)
//   motors [duty]  -> PROPS OFF: each motor alone at duty (0.3) for 2 s: battery sag, current, vibration
//   motors rr [duty] -> PROPS OFF: only that motor, 5 times 2 s on, 2 s off (fr, fl, rr, rl)
//   ota <bytes>    -> "OTA READY", then send the image; "ok, rebooting" or "error: ..." (old firmware stays)
// From the Mac: tools/pull_blackbox.py, tools/flash_wifi.py (pio run -e ota -t upload), or by hand: nc stampfly.local 23
#include "wifi_cli.hpp"
#include <Arduino.h>
#include "blackbox.hpp"
#include "flight_control.hpp"
#include "rc.hpp"
#include "sensor.hpp"

#if __has_include("secrets.h")
#include "secrets.h"
#include <ESPmDNS.h>
#include <NimBLEDevice.h>
#include <Update.h>
#include <WiFi.h>

#define HOSTNAME "stampfly"  // reachable as stampfly.local
#define PORT     23
#define IDLE_MS  10000       // an update that stops sending this long is dropped

void motor_stop(void);

static WiFiServer Server(PORT, 1);
static WiFiClient Client;
static char Line[64];
static uint8_t Len;
static volatile bool Updating = false;

bool wifi_cli_busy(void) { return Updating; }

void wifi_cli_init(void) {
    WiFi.mode(WIFI_STA);  // modem sleep stays on: required when WiFi and BLE run together
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
}

// Receives `size` bytes of firmware from the client; restarts into it if it checks out
static void ota(uint32_t size) {
    if (size < 1024 || !Update.begin(size)) {
        Client.printf("error: %s\n", size < 1024 ? "bad size" : Update.errorString());
        return;
    }
    Updating = true;
    motor_stop();
    NimBLEDevice::getAdvertising()->stop();  // give WiFi the radio during the update
    link_log('I', "firmware update over WiFi started: %lu bytes", (unsigned long)size);
    Client.print("OTA READY\n");
    static uint8_t buf[2048];  // not on the task's stack
    uint32_t left = size, last = millis();
    while (left > 0 && Client.connected() && millis() - last < IDLE_MS) {
        int n = Client.read(buf, min(left, (uint32_t)sizeof(buf)));
        if (n <= 0) {
            vTaskDelay(2 / portTICK_PERIOD_MS);
            continue;
        }
        if (Update.write(buf, n) != (size_t)n) break;
        left -= n;
        last = millis();
    }
    if (left > 0 || !Update.end()) {
        if (left > 0) Update.abort();
        Client.printf("error: %s, nothing changed\n", left > 0 ? "transfer failed" : Update.errorString());
        link_log('E', "firmware update failed, old firmware kept");
        NimBLEDevice::getAdvertising()->start();
        Updating = false;
        return;
    }
    Client.print("ok, rebooting\n");
    link_log('I', "firmware update done, restarting");
    Client.flush();
    delay(500);
    ESP.restart();
}

// Bench test, props off: each motor alone at `duty` for 2 s. A dragging motor draws more (current, battery sag);
// a bent shaft or damaged bell shakes more (accel and gyro spread while it spins).
static void motors(float duty, int only) {  // only: one motor, 5 times 2 s on / 2 s off, to look at it; -1 all four once
    const char *name[4] = {"FR", "FL", "RR", "RL"};
    duty = constrain(duty, 0.05f, 0.5f);
    link_log('W', "bench motor test at %.0f%%: props must be off", duty * 100);
    Client.printf("motor  vbat_sag_V  I_ch1_A  I_ch2_A  I_ch3_A  accel_sd_g  gyro_sd_dps\n");
    for (int k = 0; k < (only < 0 ? 4 : 5) && Mode == PARKING_MODE && Client.connected(); k++) {
        const int m = only < 0 ? k : only;
        delay(only < 0 ? 300 : 2000);
        const float v0 = Voltage;
        Motor_test_duty = duty;
        Motor_test      = m;
        delay(700);  // spin up
        double n = 0, sv = 0, si[3] = {0, 0, 0}, sa = 0, saa = 0, sg = 0, sgg = 0;
        for (uint32_t t0 = millis(); millis() - t0 < 1500 && Mode == PARKING_MODE;) {
            const float a = sqrtf(Accel_x * Accel_x + Accel_y * Accel_y + Accel_z * Accel_z);
            const float g = sqrtf(Roll_rate * Roll_rate + Pitch_rate * Pitch_rate + Yaw_rate * Yaw_rate) * 57.3f;
            n++, sv += Voltage, sa += a, saa += a * a, sg += g, sgg += g * g;
            for (int c = 0; c < 3; c++) si[c] += Current_a[c];
            delay(5);
        }
        Motor_test = -1;
        if (n < 2) break;
        Client.printf("%-5s  %10.3f  %7.3f  %7.3f  %7.3f  %10.4f  %11.2f\n", name[m], v0 - sv / n, si[0] / n, si[1] / n,
                      si[2] / n, sqrt(fmax(0, saa / n - sa * sa / n / n)), sqrt(fmax(0, sgg / n - sg * sg / n / n)));
    }
    Motor_test = -1;
    Client.print("end\n");
}

static void run(char *line) {
    char whole[sizeof(Line)];
    strcpy(whole, line);
    char *cmd = strtok(line, " \t"), *arg = strtok(NULL, " \t");
    if (!cmd) return;
    if (!strcmp(cmd, "help")) {
        Client.print("version | bb | bb get <seq> | bb erase | mem | flow [reset] | motors [fr|fl|rr|rl] [duty] (props off!) | ota <bytes>\nend\n");
    } else if (!strcmp(cmd, "version")) {
        Client.printf("StampFly %s\nend\n", FW_VERSION);
    } else if (Mode != PARKING_MODE) {
        Client.print("error: only while parked\n");
    } else if (!strcmp(cmd, "motors")) {
        const char *duty = strtok(NULL, " \t");
        int only = -1;
        const char *name[4] = {"fr", "fl", "rr", "rl"};
        for (int i = 0; arg && i < 4; i++)
            if (!strcasecmp(arg, name[i])) only = i;
        motors(only >= 0 ? (duty ? atof(duty) : 0.3f) : arg ? atof(arg) : 0.3f, only);
    } else if (!strcmp(cmd, "ota") && arg) {
        ota(strtoul(arg, NULL, 10));
    } else {
        if (!blackbox_command(whole, Client)) Client.print("error: unknown command, try help\n");
    }
}

void wifi_cli_poll(void) {
    static bool started = false;
    if (!started) {
        if (WiFi.status() != WL_CONNECTED) return;
        MDNS.begin(HOSTNAME);
        Server.begin();
        Server.setNoDelay(true);
        started = true;
        link_log('I', "WiFi %s: CLI at %s.local port %d", WiFi.localIP().toString().c_str(), HOSTNAME, PORT);
    }
    if (!Client.connected()) {
        Client = Server.available();
        Len    = 0;
        if (!Client) return;
    }
    while (Client.available()) {
        char c = Client.read();
        if (c == '\n') {
            Line[Len] = 0;
            Len       = 0;
            run(Line);
        } else if (c != '\r' && Len < sizeof(Line) - 1) {
            Line[Len++] = c;
        }
    }
}

#else

void wifi_cli_init(void) { USBSerial.printf("WiFi off: no src/secrets.h\r\n"); }
void wifi_cli_poll(void) {}
bool wifi_cli_busy(void) { return false; }

#endif
