/*
  ============================================================
   SPRINGTAIL P1 — Bio-inspired walking + jumping robot
   Board : Arduino Uno
   Gait  : tripod gait (2 side servos + 1 rocker servo)
   Jump  : N20 motor winds a slip-gear spring catapult,
           Hall sensor tells us when the gear is "ready"
  ------------------------------------------------------------
   TINKERCAD = 1  -> simulation in Tinkercad Circuits
                     (front ToF sensors replaced by 2 x HC-SR04,
                      DRV8833 replaced by L293D, Hall simulated)
   TINKERCAD = 0  -> real robot (needs the "VL53L0X" library
                     by Pololu, install from Library Manager)
  ============================================================
*/
#define TINKERCAD 1

#include <Servo.h>
#if !TINKERCAD
#include <Wire.h>
#include <VL53L0X.h>
#endif

// ======================= PINS =======================
const byte PIN_SERVO_LEFT   = 9;   // left side legs (front + rear via link bar)
const byte PIN_SERVO_RIGHT  = 10;  // right side legs
const byte PIN_SERVO_ROCKER = 11;  // middle-leg rocker
const byte PIN_MOTOR_IN1    = 5;   // DRV8833 IN1 (PWM)
const byte PIN_MOTOR_IN2    = 7;   // DRV8833 IN2
const byte PIN_HALL         = 2;   // A3144: LOW when the magnet is over it
const byte PIN_REAR_TRIG    = A0;  // rear HC-SR04
const byte PIN_REAR_ECHO    = A1;
const byte PIN_LED          = 13;  // on-board LED = status
#if TINKERCAD
const byte PIN_FLOW_TRIG  = A2;    // front LOW sensor  (stands in for VL53L0X at 15 mm)
const byte PIN_FLOW_ECHO  = A3;
const byte PIN_FHIGH_TRIG = A4;    // front HIGH sensor (stands in for VL53L0X at 35 mm)
const byte PIN_FHIGH_ECHO = A5;
#else
const byte PIN_XSHUT_LOW  = 4;     // VL53L0X at 15 mm above floor
const byte PIN_XSHUT_HIGH = 8;     // VL53L0X at 35 mm above floor
#endif

// ================= SERVO CALIBRATION =================
// Change these on the real robot (see "Calibration" in the guide).
int CENTER_LEFT   = 90;   // servo angle where the left legs point straight out
int CENTER_RIGHT  = 90;   // same for the right legs
int CENTER_ROCKER = 90;   // servo angle where the rocker is level
int DIR_LEFT   = +1;      // +1 or -1 so that "+" swings the left legs FORWARD
int DIR_RIGHT  = -1;      // right servo is mirrored, usually -1
int DIR_ROCKER = +1;      // +1 or -1 so that "+" LIFTS THE LEFT side

const int SIDE_AMPL    = 25;  // leg swing, +/- degrees (design limit 25)
const int ROCKER_ANGLE = 40;  // rocker servo, +/- degrees (design limit 40!)

// ===================== GAIT TIMING =====================
int TILT_MS  = 250;   // time to tilt the rocker
int SWING_MS = 600;   // time to swing the legs
const int STEP_MS = 20;

// ================= SENSOR THRESHOLDS (mm) =================
int SEE_OBSTACLE_MM      = 200; // closer than this = something in front
int JUMP_DIST_MM         = 40;  // jump when the obstacle is this close
int HIGH_CLEAR_MARGIN_MM = 80;  // high sensor must see this much further = obstacle is low
int REAR_CLEAR_MM        = 120; // rear space needed to back up

// ======================== JUMP ========================
byte MOTOR_SPEED = 255;                 // N20 1:1000 needs full power
bool MOTOR_REVERSE = false;             // flip if the motor turns the wrong way
unsigned long RELEASE_TIMEOUT_MS = 2000; // magnet must leave the Hall within this
unsigned long JUMP_TIMEOUT_MS    = 8000; // full fire + recharge must finish within this
const bool AUTO_START = false;          // true = start obstacle mode 5 s after power-on

// ======================= STATE =======================
Servo servoL, servoR, servoK;
float posL = 0, posR = 0, posK = 0;  // logical positions (degrees from centre)
enum Mode { IDLE, WALK, AUTO };
Mode mode = IDLE;
bool errorFlag = false;

#if TINKERCAD
unsigned long simMotorStart = 0;
bool simMotorOn = false;
#else
VL53L0X tofLow, tofHigh;
#endif

// =====================================================
//                      SERVOS
// =====================================================
void writeServos() {
  int aL = constrain(CENTER_LEFT   + DIR_LEFT   * (int)round(posL), 0, 180);
  int aR = constrain(CENTER_RIGHT  + DIR_RIGHT  * (int)round(posR), 0, 180);
  int aK = constrain(CENTER_ROCKER + DIR_ROCKER * (int)round(posK), 0, 180);
  servoL.write(aL);
  servoR.write(aR);
  servoK.write(aK);
}

float smooth(float u) { return u * u * (3 - 2 * u); }   // ease in/out

// Move all three servos together to new positions in "ms" milliseconds
void moveTo(float tL, float tR, float tK, int ms) {
  tL = constrain(tL, -SIDE_AMPL, SIDE_AMPL);
  tR = constrain(tR, -SIDE_AMPL, SIDE_AMPL);
  tK = constrain(tK, -ROCKER_ANGLE, ROCKER_ANGLE);
  float sL = posL, sR = posR, sK = posK;
  int steps = max(1, ms / STEP_MS);
  for (int i = 1; i <= steps; i++) {
    float u = smooth((float)i / steps);
    posL = sL + (tL - sL) * u;
    posR = sR + (tR - sR) * u;
    posK = sK + (tK - sK) * u;
    writeServos();
    delay(STEP_MS);
  }
}

void standNeutral() { moveTo(0, 0, 0, 400); }

// One half of the tripod cycle.
// liftLeft = true : rocker lifts the LEFT side, left legs swing in the air,
//                   right legs push on the ground.
// sl / sr = +1 forward, -1 backward, for each side.
void halfStep(bool liftLeft, int sl, int sr, int ampl) {
  float k = liftLeft ? ROCKER_ANGLE : -ROCKER_ANGLE;
  moveTo(posL, posR, k, TILT_MS);                 // 1) tilt: lift one side
  float tL = liftLeft ?  ampl * sl : -ampl * sl;  // 2) lifted side swings forward,
  float tR = liftLeft ? -ampl * sr :  ampl * sr;  //    stance side pushes back
  moveTo(tL, tR, k, SWING_MS);
}

void walkCycle(int sl, int sr, int ampl) {
  halfStep(true,  sl, sr, ampl);
  halfStep(false, sl, sr, ampl);
}

// =====================================================
//                      SENSORS
// =====================================================
int readUltrasonic(byte trig, byte echo) {
  digitalWrite(trig, LOW);  delayMicroseconds(2);
  digitalWrite(trig, HIGH); delayMicroseconds(10);
  digitalWrite(trig, LOW);
  unsigned long us = pulseIn(echo, HIGH, 25000UL);  // ~4 m max
  if (us == 0) return 9999;                         // nothing seen
  return (int)(us * 343UL / 2000UL);                // mm
}

int readRear() { return readUltrasonic(PIN_REAR_TRIG, PIN_REAR_ECHO); }

#if TINKERCAD
bool initFront() { return true; }
int readFrontLow()  { return readUltrasonic(PIN_FLOW_TRIG,  PIN_FLOW_ECHO); }
int readFrontHigh() { return readUltrasonic(PIN_FHIGH_TRIG, PIN_FHIGH_ECHO); }
#else
bool initFront() {
  pinMode(PIN_XSHUT_LOW, OUTPUT);  digitalWrite(PIN_XSHUT_LOW, LOW);
  pinMode(PIN_XSHUT_HIGH, OUTPUT); digitalWrite(PIN_XSHUT_HIGH, LOW);
  delay(10);
  Wire.begin();
  pinMode(PIN_XSHUT_LOW, INPUT);  delay(10);   // wake LOW sensor only
  tofLow.setTimeout(100);
  if (!tofLow.init()) return false;
  tofLow.setAddress(0x30);                     // give it a new address
  pinMode(PIN_XSHUT_HIGH, INPUT); delay(10);   // now wake HIGH sensor
  tofHigh.setTimeout(100);
  if (!tofHigh.init()) return false;           // keeps default 0x29
  tofLow.startContinuous();
  tofHigh.startContinuous();
  return true;
}
int readTof(VL53L0X &s) {
  uint16_t d = s.readRangeContinuousMillimeters();
  if (s.timeoutOccurred() || d >= 8000) return 9999;
  return d;
}
int readFrontLow()  { return readTof(tofLow); }
int readFrontHigh() { return readTof(tofHigh); }
#endif

// Hall sensor: true when the slip gear is parked at "ready" (springs charged)
bool hallAtReady() {
#if TINKERCAD
  // Simulated: the magnet leaves 0.2 s after the motor starts
  // and comes back 2.5 s later (gear wound back to ready).
  if (!simMotorOn) return true;
  unsigned long t = millis() - simMotorStart;
  return !(t > 200 && t < 2700);
#else
  return digitalRead(PIN_HALL) == LOW;
#endif
}

// =====================================================
//                       MOTOR
// =====================================================
void motorRun() {
  if (!MOTOR_REVERSE) {
    analogWrite(PIN_MOTOR_IN1, MOTOR_SPEED);
    digitalWrite(PIN_MOTOR_IN2, LOW);
  } else {
    analogWrite(PIN_MOTOR_IN1, 255 - MOTOR_SPEED);
    digitalWrite(PIN_MOTOR_IN2, HIGH);
  }
#if TINKERCAD
  simMotorStart = millis();
  simMotorOn = true;
#endif
}

void motorStop() {
  digitalWrite(PIN_MOTOR_IN1, HIGH);   // both HIGH = brake (stops exactly)
  digitalWrite(PIN_MOTOR_IN2, HIGH);
  delay(100);
  digitalWrite(PIN_MOTOR_IN1, LOW);    // both LOW = coast (no current)
  digitalWrite(PIN_MOTOR_IN2, LOW);
#if TINKERCAD
  simMotorOn = false;
#endif
}

// =====================================================
//                        JUMP
// =====================================================
void fail(const __FlashStringHelper *msg) {
  motorStop();
  errorFlag = true;
  mode = IDLE;
  Serial.print(F("ERROR: "));
  Serial.println(msg);
}

bool doJump() {
  Serial.println(F("JUMP: legs to neutral"));
  standNeutral();
  delay(300);
  if (!hallAtReady()) Serial.println(F("  warning: Hall not at ready, jumping anyway"));

  unsigned long t0 = millis();
  motorRun();
  Serial.println(F("  motor ON - releasing"));

  // 1) gear turns, magnet leaves the Hall, racks fire (~2 teeth)
  while (hallAtReady()) {
    if (millis() - t0 > RELEASE_TIMEOUT_MS) {
      fail(F("Hall never released: motor stalled, wrong direction, or Hall stuck LOW"));
      return false;
    }
  }
  Serial.println(F("  fired - recharging"));
  delay(300);  // ignore bounce

  // 2) keep turning: gear re-meshes and winds the springs back up
  while (!hallAtReady()) {
    if (millis() - t0 > JUMP_TIMEOUT_MS) {
      fail(F("Recharge timeout: Hall never came back (magnet position / pole?)"));
      return false;
    }
  }
  motorStop();
  Serial.print(F("  ready again after "));
  Serial.print(millis() - t0);
  Serial.println(F(" ms"));
  delay(500);
  return true;
}

// =====================================================
//                  OBSTACLE MODE (AUTO)
// =====================================================
void autoStep() {
  int low  = readFrontLow();
  int high = readFrontHigh();
  Serial.print(F("AUTO low=")); Serial.print(low);
  Serial.print(F(" high="));    Serial.println(high);

  if (low > SEE_OBSTACLE_MM) {           // path clear
    walkCycle(+1, +1, SIDE_AMPL);
    return;
  }

  bool lowObstacle = (high > low + HIGH_CLEAR_MARGIN_MM);
  if (lowObstacle) {                      // something short: jump it
    if (low > JUMP_DIST_MM) {
      walkCycle(+1, +1, SIDE_AMPL / 2);   // creep closer with half steps
    } else {
      doJump();
    }
    return;
  }

  // tall obstacle (both sensors see it): back up if possible, then turn left
  Serial.println(F("AUTO: too tall - avoiding"));
  standNeutral();
  if (readRear() > REAR_CLEAR_MM) walkCycle(-1, -1, SIDE_AMPL);
  for (int i = 0; i < 3; i++) walkCycle(-1, +1, SIDE_AMPL);
}

// =====================================================
//                 SERIAL COMMANDS (9600)
// =====================================================
void printHelp() {
  Serial.println(F("--- Springtail P1 commands ---"));
  Serial.println(F("w walk  | s stop  | b back  | l left  | r right"));
  Serial.println(F("j jump  | a auto (obstacle mode) | n neutral"));
  Serial.println(F("t sensor test | h Hall state | x clear error"));
  Serial.println(F("1 sweep left legs | 2 sweep right | 3 sweep rocker"));
  Serial.println(F("? help"));
}

void sensorTest() {
  for (int i = 0; i < 10; i++) {
    Serial.print(F("front low=")); Serial.print(readFrontLow());
    Serial.print(F("  front high=")); Serial.print(readFrontHigh());
    Serial.print(F("  rear=")); Serial.print(readRear());
    Serial.print(F("  hall=")); Serial.println(hallAtReady() ? F("READY") : F("not ready"));
    delay(300);
  }
}

void handleSerial() {
  if (!Serial.available()) return;
  char c = Serial.read();
  if (c == '\n' || c == '\r' || c == ' ') return;
  if (errorFlag && c != 'x' && c != '?' && c != 't' && c != 'h') {
    Serial.println(F("In ERROR state - fix the problem, then send x"));
    return;
  }
  switch (c) {
    case 'w': mode = WALK; Serial.println(F("WALK")); break;
    case 's': mode = IDLE; standNeutral(); Serial.println(F("STOP")); break;
    case 'a': mode = AUTO; Serial.println(F("AUTO")); break;
    case 'n': mode = IDLE; standNeutral(); Serial.println(F("NEUTRAL")); break;
    case 'b': mode = IDLE; Serial.println(F("BACK x2"));
              walkCycle(-1, -1, SIDE_AMPL); walkCycle(-1, -1, SIDE_AMPL); standNeutral(); break;
    case 'l':
      mode = IDLE; Serial.println(F("TURN LEFT x3"));
      for (int i = 0; i < 3; i++) walkCycle(-1, +1, SIDE_AMPL);
      standNeutral();
      break;
    case 'r':
      mode = IDLE; Serial.println(F("TURN RIGHT x3"));
      for (int i = 0; i < 3; i++) walkCycle(+1, -1, SIDE_AMPL);
      standNeutral();
      break;
    case 'j': mode = IDLE; doJump(); break;
    case 't': sensorTest(); break;
    case 'h': Serial.println(hallAtReady() ? F("Hall: READY (magnet over sensor)") : F("Hall: not ready")); break;
    case '1': mode = IDLE; moveTo(-SIDE_AMPL, 0, 0, 800); moveTo(SIDE_AMPL, 0, 0, 1600); standNeutral(); break;
    case '2': mode = IDLE; moveTo(0, -SIDE_AMPL, 0, 800); moveTo(0, SIDE_AMPL, 0, 1600); standNeutral(); break;
    case '3': mode = IDLE; moveTo(0, 0, -ROCKER_ANGLE, 800); moveTo(0, 0, ROCKER_ANGLE, 1600); standNeutral(); break;
    case 'x': errorFlag = false; digitalWrite(PIN_LED, LOW); Serial.println(F("error cleared")); break;
    case '?': printHelp(); break;
    default: Serial.print(F("unknown: ")); Serial.println(c);
  }
}

// =====================================================
//                   SETUP / LOOP
// =====================================================
void setup() {
  Serial.begin(9600);
  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_MOTOR_IN1, OUTPUT);
  pinMode(PIN_MOTOR_IN2, OUTPUT);
  motorStop();
  pinMode(PIN_HALL, INPUT_PULLUP);
  pinMode(PIN_REAR_TRIG, OUTPUT);
  pinMode(PIN_REAR_ECHO, INPUT);
#if TINKERCAD
  pinMode(PIN_FLOW_TRIG, OUTPUT);  pinMode(PIN_FLOW_ECHO, INPUT);
  pinMode(PIN_FHIGH_TRIG, OUTPUT); pinMode(PIN_FHIGH_ECHO, INPUT);
#endif

  servoL.attach(PIN_SERVO_LEFT);
  servoR.attach(PIN_SERVO_RIGHT);
  servoK.attach(PIN_SERVO_ROCKER);
  writeServos();                       // all to centre

  Serial.println(F("Springtail P1 ready"));
  if (!initFront()) {
    Serial.println(F("WARNING: front ToF sensors not found - check I2C wiring"));
  }
  printHelp();

  if (AUTO_START) {
    Serial.println(F("Auto mode starts in 5 s..."));
    delay(5000);
    mode = AUTO;
  }
}

void loop() {
  handleSerial();
  if (errorFlag) {                     // blink LED while in error
    digitalWrite(PIN_LED, (millis() / 250) % 2);
    return;
  }
  switch (mode) {
    case WALK: walkCycle(+1, +1, SIDE_AMPL); break;
    case AUTO: autoStep(); break;
    default: break;
  }
}
