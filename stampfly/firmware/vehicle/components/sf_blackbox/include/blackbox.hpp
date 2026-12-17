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
 * Read over the WiFi CLI (TCP port 23, hardware only): `bb` (state, saved flights), `bb get <slot>` (one flight,
 * base64). Format and decoder: tools/pull_blackbox.py at the repo root. (1.0.0-1.0.1 served them over HTTP; that
 * server hung on battery boots and the recorder never started.)
 */
#pragma once

#include <cstddef>
#include <cstdint>

#define SF_FORK_VERSION "1.0.3"   // shown in the app manifest and stored with each flight

namespace sf {
namespace blackbox {

/// Start the recorder task
void start();

/// One event line ("L|text", as sent to the app), stored with the flight in progress
void event(const char* line);

/// The pilot's sticks from the app (-1..1: right, forward, up, turn right) and whether its link is alive
void noteSticks(const float sticks[4], bool link);

/// True while a flight is being finished or the next slot erased (a takeoff waits for it)
bool saving();

/// Saved flights: slot -> flight number (0 = it lost power before its header), its bytes,
/// whether it was finished. False for an empty slot or the flight in progress.
bool slotInfo(uint32_t slot, uint32_t* flight, uint32_t* bytes, bool* finished);
bool readSlot(uint32_t slot, uint32_t offset, void* out, size_t len);
uint32_t slotCount();

/// CLI `bb`: whether the recorder runs, its slot, the saved flights (printf)
void printStatus();

/// CLI `bb get <slot>`: "BB <slot> <flight> <bytes>", the slot's bytes in base64 (76 characters a line), "BB END".
/// False if the slot holds no flight.
bool printSlot(uint32_t slot);

}  // namespace blackbox
}  // namespace sf
