#include <Arduino.h>
#include <ESP32Servo.h>

const int PanPin = 18;
const int TiltPin = 19;
const int TriggerPin = 26;
const int EchoPin = 27;

Servo PanServo;
Servo TiltServo;

// Adjust Tilt limits based on your bracket's physical clearance
const int PanMin = 10;
const int PanMax = 170;
const int TiltMin = 10;
const int TiltMax = 170;
const int StepDelay = 65; // >= 60ms prevents indoor acoustic ghosting

void setup() {
  Serial.begin(115200);
  pinMode(TriggerPin, OUTPUT);
  pinMode(EchoPin, INPUT);

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  PanServo.setPeriodHertz(50);
  PanServo.attach(PanPin, 500, 2400);
  TiltServo.setPeriodHertz(50);
  TiltServo.attach(TiltPin, 500, 2400);

  PanServo.write(PanMin);
  TiltServo.write(TiltMin);
  delay(2000);
}

float readSingleDist() {
  digitalWrite(TriggerPin, LOW);
  delayMicroseconds(2);
  digitalWrite(TriggerPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(TriggerPin, LOW);

  long interval = pulseIn(EchoPin, HIGH, 30000);
  if (interval == 0) {
    // Unstick budget HC-SR04 clones if ECHO latches HIGH
    pinMode(EchoPin, OUTPUT);
    digitalWrite(EchoPin, LOW);
    delayMicroseconds(10);
    pinMode(EchoPin, INPUT);
    return -1.0;
  }
  return (interval * 0.0343f) / 2.0f;
}

// Median of 3 samples suppresses single-ping ultrasonic spikes
float getDist() {
  float r[3];
  for (int i = 0; i < 3; i++) {
    r[i] = readSingleDist();
    delay(25);
  }
  // Sort 3 values
  if (r[0] > r[1]) { float t = r[0]; r[0] = r[1]; r[1] = t; }
  if (r[1] > r[2]) { float t = r[1]; r[1] = r[2]; r[2] = t; }
  if (r[0] > r[1]) { float t = r[0]; r[0] = r[1]; r[1] = t; }
  return r[1];
}

void loop() {
  Serial.println("# Scan start");
  bool panRight = true;

  for (int tilt = TiltMin; tilt <= TiltMax; tilt += 5) {
    TiltServo.write(tilt);
    delay(StepDelay * 2);

    if (panRight) {
      for (int pan = PanMin; pan <= PanMax; pan += 5) {
        PanServo.write(pan);
        delay(StepDelay);
        Serial.printf("%d,%d,%.2f\n", pan, tilt, getDist());
      }
    } else {
      for (int pan = PanMax; pan >= PanMin; pan -= 5) {
        PanServo.write(pan);
        delay(StepDelay);
        Serial.printf("%d,%d,%.2f\n", pan, tilt, getDist());
      }
    }
    panRight = !panRight;
  }

  Serial.println("# Scan complete. Returning home...");
  delay(3000);
  TiltServo.write(TiltMin);
  delay(1000);
  PanServo.write(PanMin);
  delay(2000);
}
