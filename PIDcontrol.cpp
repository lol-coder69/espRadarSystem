#include <ESP32Servo.h>
// 1. PIN DEFINITIONS & HARDWARE CONSTANTS
const int servoPin = 18;  // PWM pin for SG90 Servo
const int trigPin = 5;    // Trigger pin for HC-SR04
const int echoPin = 19;   // Echo pin for HC-SR04
const int minAngle = 15;      // Max left pan
const int maxAngle = 165;     // Max right pan
const int maxDistance = 50;   // Maximum detection distance (cm)
const int sweepInterval = 30; // Milliseconds between steps (dt)
Servo radarServo;
// 2. STATE MACHINE & TIMING VARIABLES
enum SystemState { SEARCHING, TRACKING };
SystemState currentState = SEARCHING;
unsigned long previousMillis = 0; 
int currentAngle = minAngle;    // Where the servo is actually pointing
int sweepDirection = 1;         // 1 (forward) or -1 (backward)
// 3. TRACKING & PID VARIABLES
// TUNE THESE CONSTANTS LATER (Start with Kp only)
double Kp = 0.8;  // Proportional gain
double Ki = 0.0;  // Integral gain
double Kd = 0.1;  // Derivative gain
double integralSum = 0;
double lastError = 0;
unsigned long lastPidTime = 0;
int targetCenterAngle = 90;     // The estimated center of the target
int ditherOffset = 0;           // Small sweeps around the target center
int ditherDirection = 1;
const int ditherWidth = 10;     // Sweeps +/- 10 degrees around target
int lostTargetCounter = 0;      // Counter before reverting to SEARCH
//4.SETUP FUNCTION
void setup() {
  Serial.begin(115200);
  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);
  // ESP32 requires specific timer allocation for PWM
  ESP32PWM::allocateTimer(0);
  radarServo.setPeriodHertz(50);      
  radarServo.attach(servoPin, 500, 2400); 
  radarServo.write(currentAngle);
  delay(1000); // Only blocking delay allowed, lets hardware settle
  Serial.println("System Initialized. Entering SEARCH mode...");
}
// 5. MAIN LOOP (NON-BLOCKING)
void loop() 
{
  unsigned long currentMillis = millis();
  switch (currentState) 
  {
    // --- MODE 1: WIDE AREA SEARCH ---
    case SEARCHING:
      if (currentMillis - previousMillis >= sweepInterval) 
      {
        previousMillis = currentMillis;   
        currentAngle += sweepDirection;
        radarServo.write(currentAngle);
        if (currentAngle >= maxAngle || currentAngle <= minAngle) 
        {
          sweepDirection *= -1; 
        }
        int distance = getDistance(); 
        // Target found! Switch to tracking mode
        if (distance > 0 && distance <= maxDistance) 
        {
          Serial.println("\n*** TARGET ACQUIRED ***");
          currentState = TRACKING;
          targetCenterAngle = currentAngle; // Initial guess of center
          lastPidTime = millis();
          lostTargetCounter = 0;
          integralSum = 0; // Reset PID memory
        }
      }
      break;
    // --- MODE 2: CLOSED-LOOP TRACKING ---
    case TRACKING:
      if (currentMillis - previousMillis >= (sweepInterval / 2)) 
      { // Dither slightly faster
        previousMillis = currentMillis;
        // 1. Dither the sensor to find the edges of the target
        ditherOffset += ditherDirection;
        if (abs(ditherOffset) >= ditherWidth) 
        {
          ditherDirection *= -1; // Reverse dither sweep
        }
        currentAngle = targetCenterAngle + ditherOffset;
        currentAngle = constrain(currentAngle, minAngle, maxAngle);
        radarServo.write(currentAngle);
        int distance = getDistance();
        // 2. Evaluate if we are hitting the target
        if (distance > 0 && distance <= maxDistance) 
        {
          lostTargetCounter = 0; // Target is still there, reset counter
          // If we hit the target while dithering left, target center must be further left
          // We calculate the error based on the dither direction
          double error = 0;
          if (ditherOffset > 0) error = 2.0;       // Target detected on the right edge
          else if (ditherOffset < 0) error = -2.0; // Target detected on the left edge
          runPIDController(error);
        } 
        else 
        {
          // Missed! Increment lost counter
          lostTargetCounter++;
          if (lostTargetCounter > 15) { // If missed 15 times in a row, it's gone
            Serial.println("*** TARGET LOST - Reverting to Search ***");
            currentState = SEARCHING;
          }
        }
      }
      break;
  }
}
// 6. ULTRASONIC SENSOR FUNCTION
int getDistance() {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2); 
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  // Timeout is 15000us (~2.5 meters) to keep the loop incredibly fast
  long duration = pulseIn(echoPin, HIGH, 15000); 
  if (duration == 0) return 0;
  return duration * 0.034 / 2;
}
// 7. PID CONTROLLER ALGORITHM
void runPIDController(double error) {
  unsigned long currentTime = millis();
  double dt = (double)(currentTime - lastPidTime);
  if (dt <= 0) return; 
  // P - Proportional
  double P = Kp * error;
  // I - Integral (Anti-windup applied)
  integralSum += (error * dt);
  if (integralSum > 200) integralSum = 200;
  if (integralSum < -200) integralSum = -200;
  double I = Ki * integralSum;
  // D - Derivative
  double derivative = (error - lastError) / dt;
  double D = Kd * derivative;
  // Calculate final adjustment
  double output = P + I + D;
  // Apply adjustment to the central tracking point
  targetCenterAngle += output;
  // Constrain the absolute limits
  targetCenterAngle = constrain(targetCenterAngle, minAngle, maxAngle);
  // Save state for next loop
  lastError = error;
  lastPidTime = currentTime;
}
