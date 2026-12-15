// Autonomous hop mission and failsafes.
// Requests arrive from the BLE task; mission_update() applies them inside the 400 Hz loop.
#ifndef MISSION_HPP
#define MISSION_HPP

#include <stdint.h>
#include <stddef.h>

#define ALT_REF_CAP 1.2f  // highest the pilot can climb to (m above whatever is below)
extern volatile bool Hop_climbing;              // see mission.cpp
void mission_update(void);                        // call once per control loop, before the mode switch
void mission_request(const char *id);             // "takeoff" | "land" | "kill" (thread-safe)
void mission_set_param(const char *key, float v);  // "alt" | "hover"
void mission_manual_input(void);                  // a non-zero stick arrived: no hop timer
int mission_telemetry(char *buf, size_t len);     // one telemetry line, returns length

#endif
