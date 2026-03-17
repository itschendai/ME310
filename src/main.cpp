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
#define LIMIT_DEBOUNCE_MS  30
// Min time (ms) switch must be released before accepting backoff complete
#define HOMING_RELEASE_DEBOUNCE_MS  30

// Ultrasonic blade relay: D9. HIGH = blade on (5V), LOW = blade off (GND).
#define BLADE_RELAY  9

#define STEPS  400
#define SPEED  800.0
#define ACCEL  1000.0

// NEMA17 (M1, M2): 8 mm/rev, 200 full steps/rev
#define STEPS_PER_REV_NEMA17  200
#define MM_PER_REV             8.0
#define STEPS_PER_MM           (STEPS_PER_REV_NEMA17 / MM_PER_REV)   // 25
#define MM_PER_STEP            (MM_PER_REV / STEPS_PER_REV_NEMA17)   // 0.04

#define HOMING_SPEED  200.0   // Lower = gentler contact with limit switch
#define HOMING_ACCEL  10000.0   // Lower acceleration = slower ramp-up, less impact force

#define SERIAL_BAUD 115200
#define MOVE_STEPS_DEFAULT  50
#define MOVE_STEPS_MIN      1
#define MOVE_STEPS_MAX      10000
#define LINE_BUF    32
// No serial data for this long (ms) -> treat buffer as complete (e.g. P200)
#define LINE_TIMEOUT_MS     60

#define ZCutQRPosition    123 //mm
#define ZReleasePosition    50 //mm

#define XCutReadyPosition    156 //mm
#define XCutEngagePosition   167 //mm
#define XCutDeepPosition    170 //mm
#define XCutDonePosition    50 //mm

// Cut automation: M3 = 1200 steps/rev. 1/8 rev = 150 steps over 5 sec = 40 steps/sec.
#define STEPS_PER_REV_M3      1200
#define CUT_M3_STEPS_EIGHTH   150
#define CUT_M3_SPEED          15.0   // steps/sec for 200 steps in 5 sec
#define CUT_M3_ACCEL          10000.0   // ramp to speed quickly

#define CUT_X_SPEED           25.0   // slow X engage (5mm in ~5 sec)
#define CUT_X_ACCEL           50.0
#define CUT_BLADE_PRE_MS        2000
#define CUT_BLADE_POST_MS       1000
#define CUT_BLADE_OFF_BETWEEN_MS 2000   // blade off between 1/8 rev sections (cooling)
#define CUT_WAIT_ENGAGE_MS       3000   // wait after engage before Rev 1
#define CUT_WAIT_AFTER_DEEP_MS   3000   // wait after move to deep before Rev 2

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

// Stage position in mm (M1=X, M2=Z). Updated from currentPosition() * MM_PER_STEP.
float stageX_mm = 0.0;
float stageZ_mm = 0.0;

enum HomingState { HOMING_IDLE, HOMING_M1, HOMING_M1_BACKOFF, HOMING_M2, HOMING_M2_BACKOFF };
static HomingState homingState = HOMING_IDLE;
static uint32_t releaseHighSinceMs = 0;  // when switch first went HIGH during backoff (0 = not released)

enum CutState {
  //Homing of the X and Z stages
  HOMING_IDLE,
  //Moving to the injectable receiving position
  CUT_IDLE,
  CUT_MOVE_TO_READY,
  CUT_WAIT_POSITIONS,
  //Performing shallow cut for 1 revolution
  CUT_BLADE_ON_ENGAGE,
  CUT_MOVE_ENGAGE,
  CUT_WAIT_ENGAGE_3SEC,
  CUT_REV_BLADE_PRE,
  CUT_REV_ROTATE,
  CUT_REV_BLADE_POST,
  CUT_REV_BLADE_OFF_WAIT,
  CUT_REV_NEXT,
  //Performing deep cut for 1 revolution
  CUT_BLADE_ON_DEEP,
  CUT_MOVE_DEEP,
  CUT_WAIT_AFTER_DEEP,
  CUT_REV2_BLADE_PRE,
  CUT_REV2_ROTATE,
  CUT_REV2_BLADE_POST,
  CUT_REV2_BLADE_OFF_WAIT,
  CUT_REV2_NEXT,
  //Reseting for robot arm manipulation and the next injectable
  CUT_MOVE_DONE,
  CUT_MOVE_Z_RELEASE,
  CUT_COMPLETE
};
static CutState cutState = CUT_IDLE;
static uint8_t cutRevSection = 0;  // 0..7 for each 1/8 rev
static uint32_t cutPhaseStartMs = 0;

static bool m1WasMoving = false;
static bool m2WasMoving = false;
static bool bladeOn = false;

static void setBlade(bool on) {
  bladeOn = on;
  digitalWrite(BLADE_RELAY, on ? HIGH : LOW);
}

// Cut automation state machine. Call from loop() when cutState != CUT_IDLE.
static void runCutAutomation(uint32_t now) {
  if (cutState == CUT_IDLE) return;

#if SERIAL_TEST
  if (cutState != CUT_IDLE) {
    cutState = CUT_IDLE;
    Serial.println(F("Cut: (SERIAL_TEST - skipped)"));
  }
  return;
#endif

  switch (cutState) {
    case CUT_MOVE_TO_READY: {
      Serial.println(F("Cut: Moving X to ready, Z to cut position..."));
      m1.setMaxSpeed(SPEED);
      m1.setAcceleration(ACCEL);
      m2.setMaxSpeed(SPEED);
      m2.setAcceleration(ACCEL);
      m1.moveTo((long)(XCutReadyPosition * STEPS_PER_MM));
      m2.moveTo((long)(ZCutQRPosition * STEPS_PER_MM));
      cutState = CUT_WAIT_POSITIONS;
      break;
    }
    case CUT_WAIT_POSITIONS:
      if (m1.distanceToGo() == 0 && m2.distanceToGo() == 0) {
        Serial.println(F("Cut: At ready position. Blade on, engaging X..."));
        setBlade(true);
        m1.setMaxSpeed(CUT_X_SPEED);
        m1.setAcceleration(CUT_X_ACCEL);
        m1.moveTo((long)(XCutEngagePosition * STEPS_PER_MM));
        cutState = CUT_BLADE_ON_ENGAGE;
      }
      break;

    case CUT_BLADE_ON_ENGAGE:
      cutState = CUT_MOVE_ENGAGE;
      break;

    case CUT_MOVE_ENGAGE:
      if (m1.distanceToGo() == 0) {
        Serial.println(F("Cut: Engaged. Waiting 3 sec..."));
        cutPhaseStartMs = now;
        cutState = CUT_WAIT_ENGAGE_3SEC;
      }
      break;

    case CUT_WAIT_ENGAGE_3SEC:
      if ((now - cutPhaseStartMs) >= (uint32_t)CUT_WAIT_ENGAGE_MS) {
        setBlade(false);
        cutRevSection = 0;
        setBlade(true);  // blade on first, then wait CUT_BLADE_PRE_MS before M3 moves
        cutPhaseStartMs = now;
        cutState = CUT_REV_BLADE_PRE;
        Serial.println(F("Cut: Rev 1 - blade pre..."));
      }
      break;

    case CUT_REV_BLADE_PRE:
      if ((now - cutPhaseStartMs) >= CUT_BLADE_PRE_MS) {
        m3.setMaxSpeed(CUT_M3_SPEED);
        m3.setAcceleration(CUT_M3_ACCEL);
        m3.move(-CUT_M3_STEPS_EIGHTH);
        cutState = CUT_REV_ROTATE;
      }
      break;

    case CUT_REV_ROTATE:
      if (m3.distanceToGo() == 0) {
        cutPhaseStartMs = now;
        cutState = CUT_REV_BLADE_POST;
      }
      break;

    case CUT_REV_BLADE_POST:
      if ((now - cutPhaseStartMs) >= CUT_BLADE_POST_MS) {
        setBlade(false);
        cutState = CUT_REV_NEXT;
      }
      break;

    case CUT_REV_BLADE_OFF_WAIT:
      if ((now - cutPhaseStartMs) >= (uint32_t)CUT_BLADE_OFF_BETWEEN_MS) {
        setBlade(true);
        cutPhaseStartMs = now;
        cutState = CUT_REV_BLADE_PRE;
      }
      break;

    case CUT_REV_NEXT:
      cutRevSection++;
      if (cutRevSection >= 8) {
        Serial.println(F("Cut: Rev 1 done. Blade on, moving to deep..."));
        setBlade(true);
        m1.setMaxSpeed(CUT_X_SPEED);
        m1.setAcceleration(CUT_X_ACCEL);
        m1.moveTo((long)(XCutDeepPosition * STEPS_PER_MM));
        cutState = CUT_BLADE_ON_DEEP;
      } else {
        cutPhaseStartMs = now;
        cutState = CUT_REV_BLADE_OFF_WAIT;  // blade stays off for cooling before next section
      }
      break;

    case CUT_BLADE_ON_DEEP:
      cutState = CUT_MOVE_DEEP;
      break;

    case CUT_MOVE_DEEP:
      if (m1.distanceToGo() == 0) {
        setBlade(false);
        cutRevSection = 0;
        cutPhaseStartMs = now;
        cutState = CUT_WAIT_AFTER_DEEP;
        Serial.println(F("Cut: At deep, waiting 3 sec..."));
      }
      break;

    case CUT_WAIT_AFTER_DEEP:
      if ((now - cutPhaseStartMs) >= (uint32_t)CUT_WAIT_AFTER_DEEP_MS) {
        setBlade(true);
        cutPhaseStartMs = now;
        cutState = CUT_REV2_BLADE_PRE;
        Serial.println(F("Cut: Rev 2 - blade pre..."));
      }
      break;

    case CUT_REV2_BLADE_PRE:
      if ((now - cutPhaseStartMs) >= CUT_BLADE_PRE_MS) {
        m3.setMaxSpeed(CUT_M3_SPEED);
        m3.setAcceleration(CUT_M3_ACCEL);
        m3.move(-CUT_M3_STEPS_EIGHTH);
        cutState = CUT_REV2_ROTATE;
      }
      break;

    case CUT_REV2_ROTATE:
      if (m3.distanceToGo() == 0) {
        cutPhaseStartMs = now;
        cutState = CUT_REV2_BLADE_POST;
      }
      break;

    case CUT_REV2_BLADE_POST:
      if ((now - cutPhaseStartMs) >= CUT_BLADE_POST_MS) {
        setBlade(false);
        cutState = CUT_REV2_NEXT;
      }
      break;

    case CUT_REV2_BLADE_OFF_WAIT:
      if ((now - cutPhaseStartMs) >= (uint32_t)CUT_BLADE_OFF_BETWEEN_MS) {
        setBlade(true);
        cutPhaseStartMs = now;
        cutState = CUT_REV2_BLADE_PRE;
      }
      break;

    case CUT_REV2_NEXT:
      cutRevSection++;
      if (cutRevSection >= 8) {
        Serial.println(F("Cut: Rev 2 done. Moving X to done position..."));
        setBlade(false);
        m1.setMaxSpeed(SPEED);
        m1.setAcceleration(ACCEL);
        m1.moveTo((long)(XCutDonePosition * STEPS_PER_MM));
        cutState = CUT_MOVE_DONE;
      } else {
        cutPhaseStartMs = now;
        cutState = CUT_REV2_BLADE_OFF_WAIT;  // blade stays off for cooling before next section
      }
      break;

    case CUT_MOVE_DONE:
      if (m1.distanceToGo() == 0) {
        Serial.println(F("Cut: X at done. Raising Z to release..."));
        m2.setMaxSpeed(SPEED);
        m2.setAcceleration(ACCEL);
        m2.moveTo((long)(ZReleasePosition * STEPS_PER_MM));
        cutState = CUT_MOVE_Z_RELEASE;
      }
      break;

    case CUT_MOVE_Z_RELEASE:
      if (m2.distanceToGo() == 0) {
        m3.setMaxSpeed(SPEED);
        m3.setAcceleration(ACCEL);
        cutState = CUT_COMPLETE;
        Serial.println(F("Cut: Complete."));
      }
      break;

    case CUT_COMPLETE:
      cutState = CUT_IDLE;
      break;

    default:
      cutState = CUT_IDLE;
      break;
  }
}

void handleKey(char cmd) {
  switch (cmd) {
    case 'H': case 'h':
      if (homingState == HOMING_IDLE && cutState == CUT_IDLE) {
        Serial.println(F("Homing: M1 right until limit, back off, then M2 up..."));
#if !SERIAL_TEST
        homingState = HOMING_M1;
        m1.setMaxSpeed(HOMING_SPEED);
        m1.setAcceleration(HOMING_ACCEL);
        m1.move(-100000);  // move right until limit1
#endif
      } else if (cutState != CUT_IDLE) {
        Serial.println(F("Cut in progress - cannot home"));
      } else {
        Serial.println(F("Homing already in progress"));
      }
      break;
    case 'A': case 'a':
      if (homingState != HOMING_IDLE || cutState != CUT_IDLE) break;
      Serial.println(F("M1: LEFT (A)"));
#if !SERIAL_TEST
      m1.move(moveSteps);
#endif
      break;
    case 'D': case 'd':
      if (homingState != HOMING_IDLE || cutState != CUT_IDLE) break;
      Serial.println(F("M1: RIGHT (D)"));
#if !SERIAL_TEST
      m1.move(-moveSteps);
#endif
      break;
    case 'W': case 'w':
      if (homingState != HOMING_IDLE || cutState != CUT_IDLE) break;
      Serial.println(F("M2: UP (W)"));
#if !SERIAL_TEST
      m2.move(-moveSteps);
#endif
      break;
    case 'S': case 's':
      if (homingState != HOMING_IDLE || cutState != CUT_IDLE) break;
      Serial.println(F("M2: DOWN (S)"));
#if !SERIAL_TEST
      m2.move(moveSteps);
#endif
      break;
    case 'Q': case 'q':
      if (cutState != CUT_IDLE) break;
      Serial.println(F("M3: Q"));
#if !SERIAL_TEST
      m3.move(moveSteps);
#endif
      break;
    case 'E': case 'e':
      if (cutState != CUT_IDLE) break;
      Serial.println(F("M3: E"));
#if !SERIAL_TEST
      m3.move(-moveSteps);
#endif
      break;
    case 'U': case 'u':
      bladeOn = !bladeOn;
      digitalWrite(BLADE_RELAY, bladeOn ? HIGH : LOW);
      Serial.println(bladeOn ? F("Blade ON") : F("Blade OFF"));
      break;
    case 'X': case 'x':
      if (homingState != HOMING_IDLE || cutState != CUT_IDLE) break;
      Serial.print(F("M1: Go to X cut "));
      Serial.print(XCutReadyPosition);
      Serial.println(F(" mm"));
#if !SERIAL_TEST
      m1.moveTo((long)(XCutReadyPosition * STEPS_PER_MM));
#endif
      break;
    case 'Z': case 'z':
      if (homingState != HOMING_IDLE || cutState != CUT_IDLE) break;
      Serial.print(F("M2: Go to Z cut "));
      Serial.print(ZCutQRPosition);
      Serial.println(F(" mm"));
#if !SERIAL_TEST
      m2.moveTo((long)(ZCutQRPosition * STEPS_PER_MM));
#endif
      break;
    case 'C': case 'c':
      if (homingState != HOMING_IDLE) {
        Serial.println(F("Homing in progress - cannot cut"));
      } else if (cutState != CUT_IDLE) {
        Serial.println(F("Cut already in progress"));
      } else {
        Serial.println(F("Cut injectable: starting..."));
        cutState = CUT_MOVE_TO_READY;
      }
      break;
    default:
      break;
  }
}

static bool isCommandChar(char c) {
  return c == 'H' || c == 'h' || c == 'A' || c == 'a' || c == 'D' || c == 'd' || c == 'W' || c == 'w' ||
         c == 'S' || c == 's' || c == 'Q' || c == 'q' || c == 'E' || c == 'e' || c == 'U' || c == 'u' ||
         c == 'X' || c == 'x' || c == 'Z' || c == 'z' || c == 'C' || c == 'c';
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
  Serial.println(F("M1: A/D  M2: W/S  M3: Q/E  |  X/Z = cut pos  |  U = blade  |  C = cut injectable  |  P200 = steps  |  H = home"));
  Serial.println(F("SERIAL_TEST=1: echo only. Set to 0 for motor movement."));

  pinMode(LIMIT_SWITCH_1, INPUT_PULLUP);
  pinMode(LIMIT_SWITCH_2, INPUT_PULLUP);

  pinMode(BLADE_RELAY, OUTPUT);
  digitalWrite(BLADE_RELAY, LOW);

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

  // Homing: move until limit pressed, reverse to back off (active decel stops faster than ENA disable/coast)
#if !SERIAL_TEST
  if (homingState == HOMING_M1 && limit1 == LOW) {
    m1.moveTo(m1.currentPosition() + 100000);  // reverse = active deceleration, then back off
    homingState = HOMING_M1_BACKOFF;
    releaseHighSinceMs = 0;
    Serial.println(F("M1: limit hit, backing off..."));
  } else if (homingState == HOMING_M1_BACKOFF) {
    if (limit1 == LOW) {
      if (releaseHighSinceMs != 0)
        m1.moveTo(m1.currentPosition() + 100000);  // bounce: resume moving
      releaseHighSinceMs = 0;
    } else {
      if (releaseHighSinceMs == 0) {
        m1.moveTo(m1.currentPosition());  // stop at release position
        releaseHighSinceMs = now;
      }
      if ((now - releaseHighSinceMs) >= (uint32_t)HOMING_RELEASE_DEBOUNCE_MS) {
        m1.setCurrentPosition(0);
        homingState = HOMING_M2;
        m2.setMaxSpeed(HOMING_SPEED);
        m2.setAcceleration(HOMING_ACCEL);
        m2.move(-100000);  // move up until limit2
        Serial.println(F("M1: home set. M2 homing..."));
      }
    }
  } else if (homingState == HOMING_M2 && limit2 == LOW) {
    m2.moveTo(m2.currentPosition() + 100000);  // reverse = active deceleration, then back off
    homingState = HOMING_M2_BACKOFF;
    releaseHighSinceMs = 0;
    Serial.println(F("M2: limit hit, backing off..."));
  } else if (homingState == HOMING_M2_BACKOFF) {
    if (limit2 == LOW) {
      if (releaseHighSinceMs != 0)
        m2.moveTo(m2.currentPosition() + 100000);  // bounce: resume moving
      releaseHighSinceMs = 0;
    } else {
      if (releaseHighSinceMs == 0) {
        m2.moveTo(m2.currentPosition());  // stop at release position
        releaseHighSinceMs = now;
      }
      if ((now - releaseHighSinceMs) >= (uint32_t)HOMING_RELEASE_DEBOUNCE_MS) {
        m2.setCurrentPosition(0);
        homingState = HOMING_IDLE;
        m1.setMaxSpeed(SPEED);
        m1.setAcceleration(ACCEL);
        m2.setMaxSpeed(SPEED);
        m2.setAcceleration(ACCEL);
        Serial.println(F("Homing complete. X=0, Z=0"));
      }
    }
  }
#endif

  runCutAutomation(now);

  m1.run();
  m2.run();
  m3.run();

  stageX_mm = m1.currentPosition() * MM_PER_STEP;
  stageZ_mm = m2.currentPosition() * MM_PER_STEP;

  // Print position when stage move (A/D/W/S) completes
  if (homingState == HOMING_IDLE) {
    bool m1Moving = (m1.distanceToGo() != 0);
    bool m2Moving = (m2.distanceToGo() != 0);
    if ((m1WasMoving && !m1Moving) || (m2WasMoving && !m2Moving)) {
      Serial.print(F("X="));
      Serial.print(stageX_mm);
      Serial.print(F(" Z="));
      Serial.println(stageZ_mm);
    }
    m1WasMoving = m1Moving;
    m2WasMoving = m2Moving;
  } else {
    m1WasMoving = (m1.distanceToGo() != 0);
    m2WasMoving = (m2.distanceToGo() != 0);
  }
}
