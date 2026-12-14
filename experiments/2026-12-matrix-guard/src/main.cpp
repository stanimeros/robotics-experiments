// Step 3: thermometer with a needle.
// DHT11 on GPIO 4 reads the temperature every 2 s.
// The servo on GPIO 3 is the needle: 15 °C = 0°, 30 °C = 180°.
// The matrix shows the temperature in digits, blue when cold, red when warm.
#include <Arduino.h>
#include <Adafruit_NeoPixel.h>
#include <DHT.h>

const int LED_PIN = 14;
const int LED_COUNT = 64;
// Keep it low: at full brightness the LEDs get hot and can damage the board
const int BRIGHTNESS = 10;

const int SERVO_PIN = 3;
const int SERVO_CHANNEL = 0;
// Servo signal: a pulse every 20 ms (50 Hz); its width sets the angle
const int SERVO_FREQ = 50;
const int SERVO_BITS = 14;
const int PULSE_MIN_US = 600;   // 0°
const int PULSE_MAX_US = 2400;  // 180°

const int DHT_PIN = 4;
const float TEMP_MIN = 15.0;  // needle fully at 0°
const float TEMP_MAX = 30.0;  // needle fully at 180°
const unsigned long READ_EVERY_MS = 2000;  // the DHT11 cannot read faster than once a second

Adafruit_NeoPixel matrix(LED_COUNT, LED_PIN, NEO_GRB + NEO_KHZ800);
DHT dht(DHT_PIN, DHT11);

// 3x5 digits, each row is 3 bits (left to right)
const uint8_t DIGITS[10][5] = {
  {7, 5, 5, 5, 7}, {2, 6, 2, 2, 7}, {7, 1, 7, 4, 7}, {7, 1, 7, 1, 7}, {5, 5, 7, 1, 1},
  {7, 4, 7, 1, 7}, {7, 4, 7, 5, 7}, {7, 1, 1, 1, 1}, {7, 5, 7, 5, 7}, {7, 5, 7, 1, 7},
};

void servoWrite(int angle) {
  int pulseUs = map(angle, 0, 180, PULSE_MIN_US, PULSE_MAX_US);
  uint32_t duty = (uint32_t)pulseUs * ((1 << SERVO_BITS) - 1) / 20000;
  ledcWrite(SERVO_CHANNEL, duty);
}

void drawDigit(int digit, int left, uint32_t color) {
  for (int row = 0; row < 5; row++) {
    for (int col = 0; col < 3; col++) {
      if (DIGITS[digit][row] & (4 >> col)) {
        matrix.setPixelColor((row + 1) * 8 + left + col, color);
      }
    }
  }
}

void showTemperature(float temp) {
  int t = constrain((int)round(temp), 0, 99);
  // 0 = cold (blue) ... 255 = warm (red)
  int warm = constrain(map(t, (int)TEMP_MIN, (int)TEMP_MAX, 0, 255), 0, 255);
  uint32_t color = matrix.Color(warm, 0, 255 - warm);
  matrix.clear();
  drawDigit(t / 10, 0, color);
  drawDigit(t % 10, 4, color);
  matrix.show();
}

void showError() {
  matrix.clear();
  for (int i = 0; i < 8; i++) {
    matrix.setPixelColor(i * 8 + i, matrix.Color(255, 0, 0));
    matrix.setPixelColor(i * 8 + (7 - i), matrix.Color(255, 0, 0));
  }
  matrix.show();
}

void setup() {
  Serial.begin(115200);
  matrix.begin();
  matrix.setBrightness(BRIGHTNESS);
  matrix.clear();
  matrix.show();

  ledcSetup(SERVO_CHANNEL, SERVO_FREQ, SERVO_BITS);
  ledcAttachPin(SERVO_PIN, SERVO_CHANNEL);
  servoWrite(90);

  dht.begin();
  delay(1500);  // the DHT11 needs a moment after power-up
}

void loop() {
  float temp = dht.readTemperature();
  float humidity = dht.readHumidity();

  if (isnan(temp) || isnan(humidity)) {
    Serial.println("DHT11 read failed: check the wiring (+ to 3V3, - to GND, S to GPIO 4)");
    showError();
  } else {
    float clamped = constrain(temp, TEMP_MIN, TEMP_MAX);
    int angle = (int)((clamped - TEMP_MIN) / (TEMP_MAX - TEMP_MIN) * 180);
    servoWrite(angle);
    showTemperature(temp);
    Serial.printf("temp %.1f C  humidity %.0f %%  needle %d deg\n", temp, humidity, angle);
  }

  delay(READ_EVERY_MS);
}
