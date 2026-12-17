/*
 * SPDX-License-Identifier: MIT
 * Part of stampfly-neural-pilot, on top of StampFly Ecosystem (vehicle firmware).
 */
/**
 * @file ota.hpp
 * @brief Firmware update over WiFi, started from the CLI (`ota`), parked only
 *
 * `ota` starts a short-lived task that listens on TCP port 3232 for 60 s for one image: a u32 size (little endian),
 * then the bytes (the .bin of `idf.py build`). It is written to the other app slot, checked, made the boot slot,
 * and the drone reboots; anything wrong leaves the running firmware as it was. The task and its memory exist only
 * during an update, and nothing of it runs at boot (a web server started at boot hung the recorder, 2026-12-17).
 * Client: tools/flash_wifi.py at the repo root.
 */
#pragma once

#include <cstdint>

namespace sf {
namespace ota {

constexpr uint16_t kPort = 3232;

/// Open the update window. False (with the reason) when armed, not parked, saving, or one is open already.
bool startWindow(const char** reason);

}  // namespace ota
}  // namespace sf
