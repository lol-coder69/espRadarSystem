#include <ESP32Servo.h>
// --- Pin Definitions ---
const int PAN_PIN = 18;
const int TILT_PIN = 19;
const int TRIG_PIN = 5;
const int ECHO_PIN = 17;
Servo panServo;
Servo tiltServo;
// --- Scanning Limits & Tuning ---
const int PAN_MIN = 0;
const int PAN_MAX = 180;
const int TILT_MIN = 0;
const int TILT_MAX = 90; // Adjust so the sensor doesn't hit your bracket
const int STEP_DELAY = 30; // Milliseconds per degree. Increase for slower, smoother scans
void setup() 
{
  Serial.begin(115200); // High baud rate for fast data streaming
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  // ESP32 hardware timers must be allocated for smooth PWM
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);
  // Attach servos with specific min/max pulse widths for SG90s (usually 500us to 2400us)
  panServo.setPeriodHertz(50);
  panServo.attach(PAN_PIN, 500, 2400);
  tiltServo.setPeriodHertz(50);
  tiltServo.attach(TILT_PIN, 500, 2400);
  // Move to home position
  panServo.write(PAN_MIN);
  tiltServo.write(TILT_MIN);
  delay(2000); // Give servos time to physically reach home
}
// --- Sensor Read Function ---
float getDistance() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  // 30,000us timeout prevents the loop from freezing if no echo is received
  long duration = pulseIn(ECHO_PIN, HIGH, 30000); 
  if (duration == 0) 
  {
    return -1.0; // Return -1 to indicate out of range (no echo received)
  } // -1 represents "out of range"
  return duration * 0.034 / 2.0; // Convert to centimeters
}
void loop() {
  bool panRight = true; // Flag to control the snake pattern direction
  // Outer loop: Tilt upwards incrementally
  for (int tilt = TILT_MIN; tilt <= TILT_MAX; tilt++) 
  {
    tiltServo.write(tilt);
    delay(STEP_DELAY * 2); // Give the tilt axis slightly more time to settle
    if (panRight) 
    {
      // Inner loop: Pan Left to Right
      for (int pan = PAN_MIN; pan <= PAN_MAX; pan++) {
        panServo.write(pan);
        delay(STEP_DELAY); // Short delay allows gear to physically move 1 degree
        float distance = getDistance();
        // Print data as: pan,tilt,distance
        Serial.printf("%d,%d,%.2f\n", pan, tilt, distance);
      }
    } else 
    {
      // Inner loop: Pan Right to Left
      for (int pan = PAN_MAX; pan >= PAN_MIN; pan--) 
      {
        panServo.write(pan);
        delay(STEP_DELAY);
        float distance = getDistance();
        Serial.printf("%d,%d,%.2f\n", pan, tilt, distance);
      }
    }
    panRight = !panRight; // Flip the direction flag for the next row
  }
  // Scan complete. Pause, then return home to start again.
  Serial.println("SCAN_COMPLETE"); 
  delay(3000);
  // Return home smoothly rather than snapping back instantly
  tiltServo.write(TILT_MIN);
  delay(1000);
  panServo.write(PAN_MIN);
  delay(1000);
}
