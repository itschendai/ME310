#include <Arduino.h>
#include <AccelStepper.h>

// Set to 1 to only test serial (no motor movement). Set to 0 to enable keyboard motor control.
#define SERIAL_TEST 0

// Arduino Uno R4 WiFi (ABX00087). See ABX00087-datasheet.pdf in project root.
// Digital (sec 12.2): D0/D1 = Serial; D2–D13 = 5V GPIO. Do not use D0/D1 for motors.
// PWM: D3, D5, D6, D9, D10, D11. SPI: D10–D13. GPIO max 8 mA (sec 11.3); use external supply for motor power.
//
// Motor 1: STEP D5, DIR D6, ENA D7.  Motor 2: STEP D2, DIR D3, ENA D4.  Motor 3: STEP D10, DIR D11, ENA D12 (D13 = LED, avoid).
#define STEP1  5
#define DIR1   6
#define ENA1   7
#define STEP2  2
#define DIR2   3
#define ENA2   4
#define STEP3  10
#define DIR3   11
#define ENA3   12

// Limit switches: A1, A2 with internal pull-up. Switch connects pin to GND when activated.
#define LIMIT_SWITCH_2  A1
#define LIMIT_SWITCH_1  A2
#define LIMIT_DEBOUNCE_MS  50

#define STEPS  400
#define SPEED  800.0
#define ACCEL  1000.0

#define SERIAL_BAUD 115200
#define MOVE_STEPS_DEFAULT  50
#define MOVE_STEPS_MIN      1
#define MOVE_STEPS_MAX      10000
#define LINE_BUF    32
// No serial data for this long (ms) -> treat buffer as complete (e.g. P200)
#define LINE_TIMEOUT_MS     60

AccelStepper m1(AccelStepper::DRIVER, STEP1, DIR1);
AccelStepper m2(AccelStepper::DRIVER, STEP2, DIR2);
AccelStepper m3(AccelStepper::DRIVER, STEP3, DIR3);

static char lineBuf[LINE_BUF];
static uint8_t lineLen = 0;
static int32_t moveSteps = MOVE_STEPS_DEFAULT;
static uint32_t lastSerialMs = 0;

static uint32_t limit1PressStart = 0;
static uint32_t limit2PressStart = 0;
static bool limit1Printed = false;
static bool limit2Printed = false;

void handleKey(char cmd) {
  switch (cmd) {
    case 'A': case 'a':
      Serial.println(F("M1: LEFT (A)"));
#if !SERIAL_TEST
      m1.move(moveSteps);
#endif
      break;
    case 'D': case 'd':
      Serial.println(F("M1: RIGHT (D)"));
#if !SERIAL_TEST
      m1.move(-moveSteps);
#endif
      break;
    case 'W': case 'w':
      Serial.println(F("M2: UP (W)"));
#if !SERIAL_TEST
      m2.move(-moveSteps);
#endif
      break;
    case 'S': case 's':
      Serial.println(F("M2: DOWN (S)"));
#if !SERIAL_TEST
      m2.move(moveSteps);
#endif
      break;
    case 'Q': case 'q':
      Serial.println(F("M3: Q"));
#if !SERIAL_TEST
      m3.move(moveSteps);
#endif
      break;
    case 'E': case 'e':
      Serial.println(F("M3: E"));
#if !SERIAL_TEST
      m3.move(-moveSteps);
#endif
      break;
    default:
      break;
  }
}

static bool isCommandChar(char c) {
  return c == 'A' || c == 'a' || c == 'D' || c == 'd' || c == 'W' || c == 'w' || c == 'S' || c == 's' ||
         c == 'Q' || c == 'q' || c == 'E' || c == 'e';
}

// Parse one line: skip leading space/tab, use first W/A/S/D.
static void parseLine() {
  if (lineLen == 0) return;
  lineBuf[lineLen] = '\0';
  Serial.print(F("RX: "));
  Serial.println(lineBuf);

  uint8_t i = 0;
  while (i < lineLen && (lineBuf[i] == ' ' || lineBuf[i] == '\t'))
    i++;
  if (i >= lineLen) return;
  char c = lineBuf[i];

  if (c == 'P' || c == 'p') {
    int32_t val = 0;
    uint8_t j = i + 1;
    while (j < lineLen && lineBuf[j] >= '0' && lineBuf[j] <= '9') {
      val = val * 10 + (lineBuf[j] - '0');
      j++;
    }
    if (j > i + 1) {
      if (val < MOVE_STEPS_MIN) val = MOVE_STEPS_MIN;
      if (val > MOVE_STEPS_MAX) val = MOVE_STEPS_MAX;
      moveSteps = val;
      Serial.print(F("steps/key = "));
      Serial.println(moveSteps);
    }
    return;
  }
  if (isCommandChar(c))
    handleKey(c);
}

static bool isPWithDigitsOnly() {
  if (lineLen < 2 || (lineBuf[0] != 'P' && lineBuf[0] != 'p')) return false;
  for (uint8_t i = 1; i < lineLen; i++)
    if (lineBuf[i] < '0' || lineBuf[i] > '9') return false;
  return true;
}

void processSerial() {
  while (Serial.available()) {
    lastSerialMs = millis();
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (lineLen > 0) {
        parseLine();
        lineLen = 0;
      }
      continue;
    }
    if (lineLen < LINE_BUF - 1) {
      lineBuf[lineLen++] = c;
      if (lineLen == 1 && isCommandChar(c)) {
        parseLine();
        lineLen = 0;
      } else if (lineLen >= 3 && (lineBuf[0] == 'P' || lineBuf[0] == 'p') &&
                 lineBuf[1] >= '0' && lineBuf[1] <= '9' && (c < '0' || c > '9')) {
        // P + digits then non-digit: "P1000" complete; next char (e.g. W) starts new line
        uint8_t k = 2;
        while (k < lineLen - 1 && lineBuf[k] >= '0' && lineBuf[k] <= '9') k++;
        if (k == lineLen - 1) {
          lineBuf[lineLen - 1] = '\0';
          lineLen--;
          parseLine();
          lineBuf[0] = c;
          lineLen = 1;
          parseLine();
          lineLen = 0;
        }
      }
    } else
      lineLen = 0; // overflow: discard line
  }
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  while (!Serial && millis() < 3000) { }

  Serial.println(F("XZ Stage - WASD (one string = one move)"));
  Serial.println(F("M1: A/D  M2: W/S  M3: Q/E  |  P200 = steps/key"));
  Serial.println(F("SERIAL_TEST=1: echo only. Set to 0 for motor movement."));

  pinMode(LIMIT_SWITCH_1, INPUT_PULLUP);
  pinMode(LIMIT_SWITCH_2, INPUT_PULLUP);

  pinMode(ENA1, OUTPUT);
  pinMode(ENA2, OUTPUT);
  pinMode(ENA3, OUTPUT);
  digitalWrite(ENA1, LOW);
  digitalWrite(ENA2, LOW);
  digitalWrite(ENA3, LOW);

  m1.setPinsInverted(true, false, false);
  m1.setMaxSpeed(SPEED);
  m1.setAcceleration(ACCEL);

  m2.setPinsInverted(true, false, false);
  m2.setMaxSpeed(SPEED);
  m2.setAcceleration(ACCEL);

  m3.setPinsInverted(true, false, false);
  m3.setMaxSpeed(SPEED);
  m3.setAcceleration(ACCEL);

}

void loop() {
  processSerial();

  // Limit switch detection (LOW = activated) with debounce
  uint32_t now = millis();
  bool limit1 = digitalRead(LIMIT_SWITCH_1);
  bool limit2 = digitalRead(LIMIT_SWITCH_2);

  if (limit1 == LOW) {
    if (limit1PressStart == 0)
      limit1PressStart = now;
    else if (!limit1Printed && (now - limit1PressStart) >= (uint32_t)LIMIT_DEBOUNCE_MS) {
      Serial.println(F("Limit switch 1 activated"));
      limit1Printed = true;
    }
  } else {
    limit1PressStart = 0;
    limit1Printed = false;
  }

  if (limit2 == LOW) {
    if (limit2PressStart == 0)
      limit2PressStart = now;
    else if (!limit2Printed && (now - limit2PressStart) >= (uint32_t)LIMIT_DEBOUNCE_MS) {
      Serial.println(F("Limit switch 2 activated"));
      limit2Printed = true;
    }
  } else {
    limit2PressStart = 0;
    limit2Printed = false;
  }

  if (lineLen > 0 && isPWithDigitsOnly() && (millis() - lastSerialMs) >= (uint32_t)LINE_TIMEOUT_MS) {
    parseLine();
    lineLen = 0;
  }

  m1.run();
  m2.run();
  m3.run();
}
