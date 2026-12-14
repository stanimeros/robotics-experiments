# Matrix guard

**Goal:** a motion "guard": the PIR sees movement, the servo turns to look, the LED matrix flashes red. When nothing moves, the matrix shows the temperature from the DHT11. Built one part at a time.

**Hardware:** Waveshare ESP32-S3 Matrix, FS90 servo (GPIO 3), DHT11 (GPIO 4), breadboard, M/M jumpers. Later: HC-SR501 PIR.

## Steps
1. **Board only (done):** a blue dot runs over the 64 LEDs, then a green smiley. Serial prints `hello from the matrix`.
2. **Servo (done):** the FS90 on GPIO 3 sweeps 0° to 180° and back.
3. **Thermometer with a needle (now):** DHT11 (`+` 3V3, `−` GND, `S` GPIO 4, through the breadboard). The servo points at the temperature (15 °C = 0°, 30 °C = 180°); the matrix shows it in digits, blue when cold, red when warm. A red X means the DHT11 could not be read.
4. PIR: later, once there are M/F jumpers.

## Setup
Connect the board with a USB-C data cable, then in this folder:
- `pio run -t upload` to flash
- `pio device monitor` to see the serial output

If the upload cannot find the board: hold **BOOT**, press and release **RESET**, release **BOOT**, then upload again.

## Notes
- LED brightness stays low (10 of 255): the Waveshare wiki warns the matrix gets hot at high brightness.
- Pins in use on the board: 14 (LEDs), 11/12 (IMU). Do not wire anything to them.
