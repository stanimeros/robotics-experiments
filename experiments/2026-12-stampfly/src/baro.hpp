// BMP280 barometer on the shared I2C bus (Wire1). Logged only, not used for flying yet.
#pragma once
#include <stdint.h>

bool baro_init(void);   // true if a BMP280 answered (0x76 or 0x77)
void baro_update(void); // call from the 400 Hz loop; reads at 25 Hz
extern volatile float Baro_pa;  // pressure, Pa (0 = no barometer)
extern volatile float Baro_c;   // its temperature, deg C
