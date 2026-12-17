/*
 * SPDX-License-Identifier: MIT
 * Part of stampfly-neural-pilot, on top of StampFly Ecosystem (vehicle firmware).
 */
/**
 * @file robolink.hpp
 * @brief The phone app link (RoboLink, docs/robolink-protocol.md at the repo root)
 *
 * The app sends short text commands (hb, c:takeoff, s:x,y,z,r, p:alt=0.6 ...) and shows telemetry
 * (key=value;...) and log lines. This module turns the commands into the firmware's own API command
 * lines (ApiTask: command, takeoff, land, emergency, rc), so every flight goes through the same tested
 * state machine and safety checks as a WiFi API flight, and adds what the app expects on top:
 *   - the hop: take off, hold, land by itself after a while unless the pilot touches a control
 *   - auto land when the app's heartbeat stops (link_timeout_ms)
 *   - the front obstacle stop: forward speed reduced near something ahead, backed off when too close
 * The Bluetooth side (robolink_ble.cpp) only moves bytes. In the SILS, scenarios send app commands
 * with the `app "<text>"` channel.
 */
#pragma once

#include <cstddef>

namespace sf {
namespace robolink {

/// Manifest the app reads first (JSON, under 512 bytes)
const char* manifest();

/// One command from the app (any command also counts as a heartbeat)
void command(const char* text);

/// Bluetooth connected / disconnected
void setConnected(bool connected);

/// Telemetry line for the app, "key=value;...". Returns its length.
size_t telemetry(char* out, size_t capacity);

/// Next log line for the app, "L|text" (L = I, W, E). Returns 0 when there is none.
size_t takeLogLine(char* out, size_t capacity);

/// Log to the console and to the app
void log(char level, const char* format, ...) __attribute__((format(printf, 2, 3)));

/// Start the RoboLink task (tasks.cpp) and, on hardware, the Bluetooth side
void start();

/// Bluetooth side (robolink_ble.cpp): no-op where Bluetooth is not built in
void startBle();

/// Bluetooth side: send telemetry and log lines (RoboLinkTask, 10 Hz); no-op without Bluetooth
void bleTick();

}  // namespace robolink
}  // namespace sf

/// C entry for the SILS scenario channel `app`
extern "C" void sf_robolink_command(const char* text);
