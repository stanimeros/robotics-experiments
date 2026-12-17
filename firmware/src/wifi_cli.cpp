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
//   ota <bytes>    -> "OTA READY", then send the image; "ok, rebooting" or "error: ..." (old firmware stays)
// From the Mac: tools/pull_blackbox.py, tools/flash_wifi.py (pio run -e ota -t upload), or by hand: nc stampfly.local 23
#include "wifi_cli.hpp"
#include <Arduino.h>
#include "blackbox.hpp"
#include "flight_control.hpp"
#include "rc.hpp"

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

static void run(char *line) {
    char whole[sizeof(Line)];
    strcpy(whole, line);
    char *cmd = strtok(line, " \t"), *arg = strtok(NULL, " \t");
    if (!cmd) return;
    if (!strcmp(cmd, "help")) {
        Client.print("version | bb | bb get <seq> | bb erase | mem | flow [reset] | ota <bytes>\nend\n");
    } else if (!strcmp(cmd, "version")) {
        Client.printf("StampFly %s\nend\n", FW_VERSION);
    } else if (Mode != PARKING_MODE) {
        Client.print("error: only while parked\n");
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
