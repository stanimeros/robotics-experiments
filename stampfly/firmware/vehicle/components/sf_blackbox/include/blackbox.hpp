/*
 * SPDX-License-Identifier: MIT
 * Part of stampfly-neural-pilot, on top of StampFly Ecosystem (vehicle firmware).
 */
/**
 * @file blackbox.hpp
 * @brief Flight recorder: every flight in RAM at 25 Hz, saved to flash after landing, pulled over WiFi
 *
 * Each flight goes to its own 256 KB slot of the `blackbox` partition (12 slots, about 3 minutes each, the
 * oldest reused), erased while parked so that only short page writes happen in flight (blackbox.cpp).
 * Over WiFi (hardware only): GET /bb (list, JSON), GET /bb/<slot> (one flight), POST /ota (firmware update,
 * parked only). Format and decoder: tools/pull_blackbox.py at the repo root.
 */
#pragma once

#include <cstddef>
#include <cstdint>

#define SF_FORK_VERSION "1.0.0"   // shown in the app manifest and stored with each flight

namespace sf {
namespace blackbox {

/// Start the recorder task and, on hardware, the WiFi server
void start();

/// One event line ("L|text", as sent to the app), stored with the flight in progress
void event(const char* line);

/// The pilot's sticks from the app (-1..1: right, forward, up, turn right) and whether its link is alive
void noteSticks(const float sticks[4], bool link);

/// True while a flight is being finished or the next slot erased (a takeoff waits for it)
bool saving();

/// Saved flights, for the web server: slot -> flight number (0 = it lost power before its header), its bytes,
/// whether it was finished. False for an empty slot or the flight in progress.
bool slotInfo(uint32_t slot, uint32_t* flight, uint32_t* bytes, bool* finished);
bool readSlot(uint32_t slot, uint32_t offset, void* out, size_t len);
uint32_t slotCount();

}  // namespace blackbox
}  // namespace sf
