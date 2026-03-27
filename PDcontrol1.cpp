#include <ESP32Servo.h>
// --- Pin Definitions ---
const int PAN_PIN = 13;
const int TILT_PIN = 14;
const int TRIG_PIN = 27;
const int ECHO_PIN = 26;
// --- System Parameters ---
const int THRESHOLD_DIST = 50;    // Maximum tracking distance in cm
const int SWEEP_DELAY = 15;       // ms delay for smooth sweeping
const int DITHER_ANGLE = 5;       // Degrees to scan left/right when locked
// --- State Machine Enums ---
enum RadarState 
{
  SWEEPING,
  TRACKING
};
RadarState currentState = SWEEPING;
// --- Servo Objects and Variables ---
Servo panServo;
Servo tiltServo;
int currentPanAngle = 90;
int sweepDirection = 1; // 1 for right, -1 for left
// --- Control System Variables ---
float Kp = 0.5; // Proportional gain for tracking adjustment
float Kd = 0.2; // Derivative gain (dampens overshoot)
float previousError = 0.0; // Stores the error from the last loop iteration
void setup() 
{
  Serial.begin(115200);
  // Initialize Ultrasonic Pins
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  // Initialize Servos
  panServo.setPeriodHertz(50); // Standard 50Hz for SG90
  tiltServo.setPeriodHertz(50);
  panServo.attach(PAN_PIN, 500, 2400); 
  tiltServo.attach(TILT_PIN, 500, 2400);
  // Set initial position
  panServo.write(currentPanAngle);
  tiltServo.write(90); // Keep tilt level for now
  delay(1000);
  
  Serial.println("System Initialized. Beginning Sweep...");
}
void loop() 
{
  long distance = getDistance();
  switch (currentState) 
  {
    case SWEEPING:
      // Open-loop scan
      if (distance > 0 && distance < THRESHOLD_DIST) {
        Serial.print("Target Locked at distance: ");
        Serial.println(distance);
        currentState = TRACKING; 
      } else {
        performSweep();
      }
      break;

    case TRACKING:
      // Closed-loop dithering to maintain lock
      if (distance > THRESHOLD_DIST || distance == 0) {
        Serial.println("Target Lost. Reverting to Sweep...");
        currentState = SWEEPING;
      } else {
        maintainLock(distance);
      }
      break;
  }
}
// --- Helper Functions ---
long getDistance() 
{
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  long duration = pulseIn(ECHO_PIN, HIGH, 30000); // 30ms timeout (~5m max)
  if (duration == 0) return 0;
  return duration * 0.034 / 2; // Convert to cm
}
void performSweep() 
{
  currentPanAngle += sweepDirection;
  if (currentPanAngle >= 170) 
  {
    sweepDirection = -1;
  } else if (currentPanAngle <= 10) 
  {
    sweepDirection = 1;
  }
  panServo.write(currentPanAngle);
  delay(SWEEP_DELAY); 
}
void maintainLock(long currentDist) 
{
  // To track with a single sensor, we must "dither" (micro-sweep) 
  int leftAngle = currentPanAngle - DITHER_ANGLE;
  int rightAngle = currentPanAngle + DITHER_ANGLE;
  panServo.write(leftAngle);
  delay(50);
  long distLeft = getDistance();
  panServo.write(rightAngle);
  delay(50);
  long distRight = getDistance();
  // Calculate current error
  float error = distRight - distLeft; 
  // Calculate derivative (rate of change of error)
  float derivative = error - previousError;
  // Calculate PD control output: u(t) = (Kp * e) + (Kd * de/dt)
  int adjustment = round((Kp * error) + (Kd * derivative));
  // Save the current error for the next loop iteration
  previousError = error;
  // Constrain adjustment to prevent wild swings
  adjustment = constrain(adjustment, -10, 10); 
  currentPanAngle += adjustment;
  currentPanAngle = constrain(currentPanAngle, 10, 170);
  panServo.write(currentPanAngle);
  delay(50); // Settle time
}