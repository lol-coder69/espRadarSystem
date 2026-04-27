#include <ESP32Servo.h>
//pin definitions
const int PanPin = 18;
const int TiltPin = 19;
const int TriggerPin = 26;
const int EchoPin = 27;
Servo PanServo;
Servo TiltServo;
//Scanning limits
const int PanMin = 10;
const int PanMax = 170;
const int TiltMin = 10;
const int TiltMax = 170;
const int StepDelay = 50;
void setup()
{
  Serial.begin(115200);
  pinMode(TriggerPin, OUTPUT);
  pinMode(EchoPin, INPUT);
  // ESP32 hardware timers must be allocated for smooth PWM
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);
  // Attach servos with specific min/max pulse widths for SG90s (usually 500us to 2400us)
  PanServo.setPeriodHertz(50);
  PanServo.attach(PanPin, 500, 2400);
  TiltServo.setPeriodHertz(50);
  TiltServo.attach(TiltPin, 500, 2400);
  // Move to home position
  PanServo.write(PanMin);
  TiltServo.write(TiltMin);
  delay(2000); 
  // Give servos time to physically reach home
}
float getDist() // --- Sensor Read Function ---
{
  digitalWrite(TriggerPin, LOW);
  delayMicroseconds(2);
  digitalWrite(TriggerPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(TriggerPin, LOW);
  long Interval = pulseIn(EchoPin, HIGH, 30000);
  if(Interval == 0)
  {
    return -1.0;
    // Return -1 to indicate out of range (no echo received)
  }
  return (Interval * 0.0343)/2.0;
  // Convert time to distance (cm)
}
void loop() //Scanning and Data collection  
{
  bool PanRight = true;// Flag to control the snake pattern direction
  for(int Tilt = TiltMin; Tilt <= TiltMax; Tilt = Tilt+5)
  {
    TiltServo.write(Tilt);
    delay(StepDelay*2);// Inner loop: Pan Right to Left
    if(PanRight)
    {
      // Inner loop: Pan Left to Right
      for(int Pan = PanMin; Pan <= PanMax; Pan = Pan+5)
      {
        PanServo.write(Pan);
        delay(StepDelay);
        float Dist = getDist();
        Serial.printf("%d,%d,%.2f\n",Pan,Tilt,Dist);
      }
    }
    else
    {
      // Inner loop: Pan Right to Left
      for(int Pan = PanMax; Pan >= PanMin; Pan = Pan-5)
      {
        PanServo.write(Pan);
        delay(StepDelay);
        float Dist = getDist();
        Serial.printf("%d,%d,%.2f\n",Pan,Tilt,Dist);
      }
    }
    PanRight = !PanRight;
  }
  // Scan complete. Pause, then return home to start again.
  Serial.println("# Scan complete. Returning home...");
  delay(3000);// Return home smoothly rather than snapping back instantly
  TiltServo.write(TiltMin);
  delay(1000);
  PanServo.write(PanMin);
  delay(2000);
}
