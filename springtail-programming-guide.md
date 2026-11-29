# Springtail P1 — Programming Guide (Arduino + Tinkercad)

Bio-inspired walking and jumping robot. This guide covers the code, how to simulate it in **Tinkercad Circuits**, and how to move it to the real robot.

> **Deadline:** presentation on **30 Nov 2026**. Get the Tinkercad version working first, then upload to the real robot and calibrate.

---

## 1. How the robot works (read this first)

### Walking: tripod gait, 3 servos

| Servo | Pin | What it does |
|---|---|---|
| Left side servo | D9 | Swings the **left front + left rear** legs together (they're joined by a link bar). ±25° |
| Right side servo | D10 | Same for the right side. ±25° |
| Rocker servo | D11 | Tilts the **middle legs**. Pressing one middle foot down **lifts the whole opposite pair of feet ~17–20 mm** off the floor. ±40° on the servo = ±15° on the rocker |

**One walking cycle:**
1. Rocker tilts → **left side lifts**.
2. Left legs swing **forward** in the air, right legs **push back** on the ground → robot moves forward.
3. Rocker tilts the other way → **right side lifts**.
4. Right legs swing forward, left legs push back → robot moves forward.

Turning = one side walks forward while the other walks backward.

### Jumping: spring catapult, 1 motor + 1 sensor

| Part | Pin | What it does |
|---|---|---|
| N20 1:1000 motor via DRV8833 | D5 (IN1, PWM), D7 (IN2) | Turns the slip gear |
| A3144 Hall sensor | D2 | Reads **LOW** when the magnet on the slip gear is over it = **"ready" (springs charged)** |

**One jump:**
1. Legs go to neutral.
2. Motor starts → gear turns ~2 teeth → magnet leaves the Hall sensor → the gear's toothless gap reaches the racks → **springs fire, robot jumps**.
3. Motor keeps turning → gear re-meshes and **winds the springs back up** (~2 s).
4. Magnet returns over the Hall sensor → **motor stops**. Ready for the next jump.

The code has timeouts: if the Hall never changes, the motor stops and the robot goes into **ERROR** mode (LED 13 blinks) instead of burning the motor.

### Sensors: deciding when to jump

| Sensor | Pins | Position |
|---|---|---|
| VL53L0X "front low" | I2C A4/A5, XSHUT D4 | Nose, **15 mm** above the floor |
| VL53L0X "front high" | I2C A4/A5, XSHUT D8 | Nose, **35 mm** above the floor |
| HC-SR04 rear | TRIG A0, ECHO A1 | Back of the robot |

**Logic (AUTO mode):**
- Nothing in front → walk forward.
- **Low sensor sees something, high sensor doesn't** → obstacle is **shorter than ~3.5 cm** → creep closer, then **jump**.
- **Both see it** → too tall to jump → back up (if the rear is clear) and turn left.

---

## 2. Full pin map (real robot)

| Uno pin | Connected to | Notes |
|---|---|---|
| D2 | A3144 Hall OUT | `INPUT_PULLUP`, LOW = magnet present |
| D4 | VL53L0X #1 (low) XSHUT | |
| D5 | DRV8833 IN1 | PWM |
| D7 | DRV8833 IN2 | |
| D8 | VL53L0X #2 (high) XSHUT | |
| D9 | Left side servo signal | |
| D10 | Right side servo signal | |
| D11 | Rocker servo signal | |
| D13 | On-board LED | Blinks = ERROR |
| A0 / A1 | Rear HC-SR04 TRIG / ECHO | |
| A4 / A5 | SDA / SCL, both VL53L0X | |
| VIN | Battery + (after the switch) | 7–12 V |
| GND | Common ground | **All grounds joined** |

**Power (real robot):**
- Battery (2 × 18650 = 7.4 V) → switch → **UBEC input** and **Uno VIN**.
- **UBEC 6 V output** → all servo red wires + **DRV8833 VM**.
- **Never power the servos from the Uno 5 V pin** — it will brown out and reset.
- 470–1000 µF capacitor across the battery input.

---

## 3. Tinkercad simulation

Tinkercad doesn't have the VL53L0X, DRV8833 or A3144, so the simulation uses stand-ins. **The code is the same file**; just set `#define TINKERCAD 1` at the top.

| Real robot | Tinkercad stand-in | Why it's OK |
|---|---|---|
| 2 × VL53L0X (front) | 2 × **Ultrasonic Distance Sensor (4-pin)** | Same job: measure distance in mm |
| DRV8833 | **L293D H-bridge** | Same 2-input control (IN1/IN2) |
| N20 motor | **DC Motor** | — |
| A3144 Hall | **Simulated in code** | The code pretends the magnet leaves 0.2 s after the motor starts and comes back 2.5 s later |
| UBEC + 18650 | Uno 5 V for servos, battery pack for the motor | Tinkercad doesn't limit current |

### 3.1 Parts to drag in

- 1 × Arduino Uno R3
- 1 × Breadboard (small)
- 3 × Micro Servo
- 3 × Ultrasonic Distance Sensor (**4-pin**, HC-SR04 type)
- 1 × H-bridge Motor Driver (L293D)
- 1 × DC Motor
- 1 × Battery (9 V, or a 4 × AA pack)

### 3.2 Wiring list

First run **Uno 5V → breadboard + rail** and **Uno GND → breadboard − rail**.

**Servos** (each has Signal / Power / Ground):

| Servo | Signal | Power | Ground |
|---|---|---|---|
| Left | D9 | + rail | − rail |
| Right | D10 | + rail | − rail |
| Rocker | D11 | + rail | − rail |

**Ultrasonic sensors** (VCC / TRIG / ECHO / GND):

| Sensor | TRIG | ECHO | VCC | GND |
|---|---|---|---|---|
| Rear | A0 | A1 | + rail | − rail |
| Front LOW | A2 | A3 | + rail | − rail |
| Front HIGH | A4 | A5 | + rail | − rail |

**L293D** (notch at the top; pin 1 top-left, pins go down the left side 1–8 and up the right side 9–16):

| L293D pin | Name | Connect to |
|---|---|---|
| 1 | Enable 1,2 | + rail (5 V) |
| 2 | Input 1 | **D5** |
| 3 | Output 1 | Motor terminal 1 |
| 4, 5 | GND | − rail |
| 6 | Output 2 | Motor terminal 2 |
| 7 | Input 2 | **D7** |
| 8 | Power 2 (motor supply) | **Battery +** |
| 12, 13 | GND | − rail |
| 16 | Power 1 (logic) | + rail (5 V) |

**Battery −** → − rail (common ground with the Uno). **Don't** connect battery + to the 5 V rail.

### 3.3 Running the simulation

1. Click **Code** → change the dropdown from Blocks to **Text** → delete everything → paste the sketch from section 5.
2. Make sure the first line says `#define TINKERCAD 1`.
3. Click **Start Simulation**, then open **Serial Monitor** (bottom of the code panel).
4. Type a letter and press Send (see the commands in section 4).
5. To test AUTO mode: click a front ultrasonic sensor during the simulation and **drag the target** closer.
   - **Jump test:** front LOW at ~30 mm, front HIGH far away (> 200 mm) → it should jump.
   - **Wall test:** both front sensors at ~100 mm → it should back up and turn.

> If Tinkercad shows an error on the `#include <VL53L0X.h>` line, delete the three lines between `#if !TINKERCAD` and `#endif` at the top. They're only needed on the real robot.

---

## 4. Serial Monitor commands (9600 baud)

| Key | Action |
|---|---|
| `w` | Walk forward continuously |
| `s` | Stop (legs to neutral) |
| `b` | Walk backward 2 cycles |
| `l` / `r` | Turn left / right (3 cycles) |
| `j` | Jump once (fire + recharge) |
| `a` | AUTO obstacle mode |
| `n` | Neutral pose |
| `t` | Print all sensor readings 10 times |
| `h` | Show Hall sensor state |
| `1` / `2` / `3` | Slowly sweep the left legs / right legs / rocker through the full range |
| `x` | Clear an ERROR |
| `?` | Help |

---

## 5. The code

Save it as `Springtail_P1.ino` (the Arduino IDE will put it in a folder called `Springtail_P1`).

```cpp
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
```

---

## 6. Moving to the real robot

1. In the Arduino IDE: **Tools → Manage Libraries** → search **VL53L0X** → install the one **by Pololu**.
2. Change the top line to `#define TINKERCAD 0`.
3. Board: **Arduino Uno**. Upload **with the battery switch OFF** (USB only), so the servos don't move during upload.
4. Do the calibration below **before** typing `w`, `a` or `j`.

### 6.1 Calibration (in this order)

**Step 1: Servo centres** (robot held in the air, battery ON):
1. Type `n`. All three servos go to their centre.
2. Each side's legs should point **straight out sideways**, and the rocker should be **level**.
3. If not, change `CENTER_LEFT`, `CENTER_RIGHT` or `CENTER_ROCKER` (e.g. 90 → 84), upload again, repeat.
   - It's better to also remount the horn one spline tooth closer, so the trim stays small (under ±10°).

**Step 2: Directions:**
1. Type `1`: the left legs should first swing **back**, then **forward**. If reversed, flip `DIR_LEFT` (+1 ↔ −1).
2. Type `2`: same for the right side, flip `DIR_RIGHT` if needed.
3. Type `3`: the rocker should first lift the **right** side, then the **left** side. If reversed, flip `DIR_ROCKER`.
4. While sweeping, watch for **anything hitting** or a servo **buzzing** at the end of travel. If so, reduce `SIDE_AMPL` (25 → 20) or `ROCKER_ANGLE` (40 → 35).

**Step 3: Walk on the table:**
1. Type `w`, then `s` to stop.
2. Too fast / jerky → increase `SWING_MS` (600 → 800) and `TILT_MS` (250 → 350).
3. Feet scraping → check the rocker lift. You may increase `ROCKER_ANGLE` up to **45 max**.

**Step 4: Hall sensor and motor** (jump module assembled, springs **not** fitted yet):
1. Turn the slip gear by hand and type `h` repeatedly. It should say **READY** only when the magnet is right over the sensor.
   - Never says READY → flip the magnet (the A3144 only reacts to the **south pole** facing its printed face) or move it closer.
2. Type `j`. The motor should turn one full gear revolution and stop on READY.
   - Turns the wrong way → set `MOTOR_REVERSE = true` (or swap the motor wires).
   - Error "Recharge timeout" → the gear is slower than expected, increase `JUMP_TIMEOUT_MS`.
3. Fit the springs and test `j` again, robot on the floor.

**Step 5: Sensors:**
1. Type `t` with nothing in front. Note the **front LOW** value: on a smooth floor it may "see" the floor at around 60–100 mm.
2. Set `SEE_OBSTACLE_MM` **below** that floor value (e.g. floor reads 90 → use 70).
3. Put a 2–3 cm tall box in front: LOW should read the box distance, HIGH should read much further.
4. Put a tall object in front: both should read about the same.
5. Then try `a`.

---

## 7. Settings you can change

| Setting | Default | Meaning |
|---|---|---|
| `CENTER_LEFT / RIGHT / ROCKER` | 90 | Servo angle at neutral |
| `DIR_LEFT / RIGHT / ROCKER` | +1 / −1 / +1 | Direction flip |
| `SIDE_AMPL` | 25 | Leg swing ±° (don't exceed 25) |
| `ROCKER_ANGLE` | 40 | Rocker servo ±° (don't exceed 45) |
| `TILT_MS` / `SWING_MS` | 250 / 600 | Gait speed (bigger = slower, smoother) |
| `SEE_OBSTACLE_MM` | 200 | Distance at which something counts as an obstacle |
| `JUMP_DIST_MM` | 40 | How close to get before jumping |
| `HIGH_CLEAR_MARGIN_MM` | 80 | How much further the high sensor must see for "low obstacle" |
| `REAR_CLEAR_MM` | 120 | Rear space needed to back up |
| `MOTOR_SPEED` | 255 | Jump motor power |
| `MOTOR_REVERSE` | false | Flip motor direction |
| `JUMP_TIMEOUT_MS` | 8000 | Max time for fire + recharge |
| `AUTO_START` | false | `true` = AUTO mode starts 5 s after power-on (for the demo) |

---

## 8. Troubleshooting

| Problem | Likely cause | Fix |
|---|---|---|
| Arduino resets when servos move | Servos on Uno 5 V, or battery sagging | Servos on the **UBEC 6 V**, add the capacitor, charge the cells |
| A servo buzzes and gets hot | Mechanical end stop or pivot too tight | Reduce the angle, loosen the pivot |
| Robot walks in circles | One side's stride is stronger | Check centres; reduce the stronger side slightly |
| `WARNING: front ToF sensors not found` | I2C or XSHUT wiring | Check SDA→A4, SCL→A5, XSHUT→D4/D8, VCC, GND |
| ToF reads 9999 always | Sensor not seeing anything / timeout | Check the sensor faces forward, protective film removed |
| Rear sensor reads 9999 | Nothing within 4 m, or wiring | Normal if the space is clear |
| `ERROR: Hall never released` | Motor stalled / not powered / wrong direction | Check DRV8833 VM, wiring, `MOTOR_REVERSE` |
| `ERROR: Recharge timeout` | Magnet not detected at ready | Magnet pole/distance, or increase `JUMP_TIMEOUT_MS` |

---

## 9. Demo checklist (30 Nov)

- [ ] Cells fully charged the night before
- [ ] `t` shows sensible sensor readings in the room
- [ ] `h` says READY before the demo
- [ ] Test `w`, `l`, `r`, `j` once each
- [ ] For a hands-free demo: set `AUTO_START = true`, upload, switch on, put it down within 5 s
