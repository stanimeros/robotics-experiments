// Autonomous hop mission and failsafes.
// Requests arrive from the BLE task; mission_update() applies them inside the 400 Hz loop.
#ifndef MISSION_HPP
#define MISSION_HPP

#include <stdint.h>
#include <stddef.h>

void mission_update(void);                        // call once per control loop, before the mode switch
void mission_request(const char *id);             // "takeoff" | "land" | "kill" (thread-safe)
void mission_set_param(const char *key, float v);  // "alt" | "hover"
int mission_telemetry(char *buf, size_t len);     // one telemetry line, returns length

#endif
