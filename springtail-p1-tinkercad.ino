// Springtail P1 - Tinkercad, one front and one rear sensor
#include <Servo.h>
const byte FRONT_TRIG = A2, FRONT_ECHO = A3;
const byte REAR_TRIG = A0, REAR_ECHO = A1;
const byte MOTOR_IN1 = 5, MOTOR_IN2 = 7;
Servo leftLegs, rightLegs, rocker;
int leftAngle = 0, rightAngle = 0, rockerAngle = 0;
char mode = 's';

void pose(int left, int right, int tilt, int ms) {
  int steps = ms / 20;
  for (int i = 1; i <= steps; ++i) {
    leftLegs.write(90 + leftAngle + (left - leftAngle) * i / steps);
    rightLegs.write(90 - rightAngle - (right - rightAngle) * i / steps);
    rocker.write(90 + rockerAngle + (tilt - rockerAngle) * i / steps);
    delay(20);
  }
  leftAngle = left;
  rightAngle = right;
  rockerAngle = tilt;
}

void walk(int left, int right, int amplitude) {
  pose(leftAngle, rightAngle, 40, 240);
  pose(left * amplitude, -right * amplitude, 40, 600);
  pose(leftAngle, rightAngle, -40, 240);
  pose(-left * amplitude, right * amplitude, -40, 600);
}

int distanceMm(byte trig, byte echo) {
  digitalWrite(trig, LOW);
  delayMicroseconds(2);
  digitalWrite(trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig, LOW);
  unsigned long duration = pulseIn(echo, HIGH, 25000UL);
  return duration ? duration * 343UL / 2000UL : -1;
}

void reportDistance(int reading) {
  if (reading < 0) Serial.print(F("NO ECHO"));
  else { Serial.print(reading); Serial.print(F(" mm")); }
}

void reportSensors() {
  Serial.print(F("Front: "));
  reportDistance(distanceMm(FRONT_TRIG, FRONT_ECHO));
  delay(60);
  Serial.print(F("  Rear: "));
  reportDistance(distanceMm(REAR_TRIG, REAR_ECHO));
  Serial.println();
}

void jump() {
  pose(0, 0, 0, 400);
  Serial.println(F("Motor on - simulated release and recharge"));
  digitalWrite(MOTOR_IN2, LOW);
  digitalWrite(MOTOR_IN1, HIGH);
  delay(2700);
  digitalWrite(MOTOR_IN1, LOW);
  Serial.println(F("Motor off - simulated ready"));
}

void setup() {
  pinMode(FRONT_TRIG, OUTPUT);
  pinMode(FRONT_ECHO, INPUT);
  pinMode(REAR_TRIG, OUTPUT);
  pinMode(REAR_ECHO, INPUT);
  pinMode(MOTOR_IN1, OUTPUT);
  pinMode(MOTOR_IN2, OUTPUT);
  leftLegs.attach(9);
  rightLegs.attach(10);
  rocker.attach(11);
  pose(0, 0, 0, 400);
  Serial.begin(9600);
  Serial.println(F("Springtail ready: t sensors, w walk, a auto, s stop, j jump"));
}

void loop() {
  if (Serial.available()) {
    char command = Serial.read();
    switch (command) {
      case 't': reportSensors(); break;
      case 'w': case 'a': mode = command; break;
      case 's': case 'n': mode = 's'; pose(0, 0, 0, 400); break;
      case 'j': mode = 's'; jump(); break;
      case 'b': mode = 's'; walk(-1, -1, 25); pose(0, 0, 0, 400); break;
      case 'l': mode = 's'; walk(-1, 1, 25); pose(0, 0, 0, 400); break;
      case 'r': mode = 's'; walk(1, -1, 25); pose(0, 0, 0, 400); break;
    }
  }
  if (mode == 'w') walk(1, 1, 25);
  if (mode != 'a') return;
  int front = distanceMm(FRONT_TRIG, FRONT_ECHO);
  if (front > 200) walk(1, 1, 25);
  else if (front > 40) walk(1, 1, 12);
  else {
    mode = 's';
    if (front >= 0) jump();
    else {
      pose(0, 0, 0, 400);
      Serial.println(F("Auto stopped: no front echo"));
    }
  }
}
