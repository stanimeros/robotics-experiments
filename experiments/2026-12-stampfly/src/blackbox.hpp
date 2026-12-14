// Black box flight recorder. See blackbox.cpp.
#ifndef BLACKBOX_HPP
#define BLACKBOX_HPP

#include <stdbool.h>

void blackbox_init(void);
void blackbox_sample(void);               // call from the 400 Hz loop; records every 16th call (25 Hz)
void blackbox_event(const char *line);    // log line ("W|text"), kept with the flight
bool blackbox_busy(void);                 // true while a flight is being written to flash

#endif
