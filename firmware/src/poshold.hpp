#pragma once

// Position hold: with the sticks centred the drone stops and stays over its spot, using the floor sensor (flow.hpp).
// Pushing a stick tilts the drone as before. Without a view of the floor it flies level, as it did without this.
extern volatile bool Holding;  // it is steering right now

void poshold_start(void);               // at takeoff
void poshold_update(float dt);          // every loop, after the sticks and before the obstacle brake
void poshold_blocked(void);             // the obstacle brake took over: forget the spot ahead
