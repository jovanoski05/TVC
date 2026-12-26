/*
  Calibration for 2 FeeTech FS90 (180 degree) servos on an ESP32-C3 Super Mini. No libraries needed.

  Wiring:  Servo 1 (roll)  signal -> GPIO3
           Servo 2 (pitch) signal -> GPIO4
           Servo V+ -> external 5 V supply
           Supply GND -> servo GND AND ESP32 GND

  Serial Monitor: 115200 baud, line ending "New Line".

  Commands:
    1 / 2      select servo
    + / -      move by 10 us
    . / ,      move by 2 us
    1500       go to a pulse width (500 to 2500 us)
    l          save current position as LOW limit
    c          save current position as CENTER
    h          save current position as HIGH limit
    p          print the saved values
    s          sweep selected servo: LOW -> HIGH -> CENTER
               (save l, c and h first)

  For 180 degrees: l = 0 deg, c = 90 deg, h = 180 deg.
*/

#include <Arduino.h>

const int SERVO_PIN[2] = {3, 4};
const int SERVO_HZ = 50;
const int SERVO_BITS = 14;
const int PULSE_MIN = 500;
const int PULSE_MAX = 2500;

int pulse[2] = {1500, 1500};
int lowUs[2] = {1000, 1000};
int centerUs[2] = {1500, 1500};
int highUs[2] = {2000, 2000};
int sel = 0;
uint8_t saved[2] = {0, 0};  // bits: 1 = low, 2 = center, 4 = high

void writeServo(int i, int us) {
  uint32_t duty = (uint32_t)us * (1UL << SERVO_BITS) / (1000000UL / SERVO_HZ);
  #if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWrite(SERVO_PIN[i], duty);
  #else
    ledcWrite(i, duty);
  #endif
}

// Move gradually so the servo does not slam into an end stop
void moveTo(int i, int target) {
  target = constrain(target, PULSE_MIN, PULSE_MAX);
  while (pulse[i] != target) {
    pulse[i] += constrain(target - pulse[i], -10, 10);
    writeServo(i, pulse[i]);
    delay(20);
  }
  Serial.printf("Servo %d: %d us\n", i + 1, pulse[i]);
}

void printValues() {
  Serial.println("\n// Copy these lines:");
  Serial.printf("const int LOW_US[2]    = {%d, %d};\n", lowUs[0], lowUs[1]);
  Serial.printf("const int CENTER_US[2] = {%d, %d};\n", centerUs[0], centerUs[1]);
  Serial.printf("const int HIGH_US[2]   = {%d, %d};\n\n", highUs[0], highUs[1]);
}

void setup() {
  Serial.begin(115200);
  delay(2000);

  for (int i = 0; i < 2; i++) {
    #if ESP_ARDUINO_VERSION_MAJOR >= 3
        ledcAttach(SERVO_PIN[i], SERVO_HZ, SERVO_BITS);
    #else
        ledcSetup(i, SERVO_HZ, SERVO_BITS);
        ledcAttachPin(SERVO_PIN[i], i);
    #endif
        writeServo(i, pulse[i]);
      }
      Serial.println("Both servos at 1500 us. Servo 1 selected.");
      Serial.println("1/2 select, +/- 10us, ./, 2us, number, l/c/h save, p print, s sweep");
}

void loop() {
  if (!Serial.available()) return;

  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  if (cmd.length() == 0) return;

  if (cmd == "1" || cmd == "2") {
    sel = cmd.toInt() - 1;
    Serial.printf("Servo %d selected (%d us)\n", sel + 1, pulse[sel]);
  }
  else if (cmd == "+") moveTo(sel, pulse[sel] + 10);
  else if (cmd == "-") moveTo(sel, pulse[sel] - 10);
  else if (cmd == ".") moveTo(sel, pulse[sel] + 2);
  else if (cmd == ",") moveTo(sel, pulse[sel] - 2);
  else if (cmd == "l") { lowUs[sel] = pulse[sel];    saved[sel] |= 1; printValues(); }
  else if (cmd == "c") { centerUs[sel] = pulse[sel]; saved[sel] |= 2; printValues(); }
  else if (cmd == "h") { highUs[sel] = pulse[sel];   saved[sel] |= 4; printValues(); }
  else if (cmd == "p") printValues();
  else if (cmd == "s") {
    if (saved[sel] != 7) Serial.println("Save l, c and h first");
    else {
      moveTo(sel, lowUs[sel]);    delay(500);
      moveTo(sel, highUs[sel]);   delay(500);
      moveTo(sel, centerUs[sel]);
    }
  }
  else if (cmd.toInt() >= PULSE_MIN && cmd.toInt() <= PULSE_MAX) moveTo(sel, cmd.toInt());
  else Serial.println("Unknown command");
}