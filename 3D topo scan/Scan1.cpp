#include <Arduino.h>
#include <ESP32Servo.h>
const int PanPin = 18;
const int TiltPin = 19;
const int TriggerPin = 26;
const int EchoPin = 27; // Connect HC-SR04 ECHO through a 1k/2k voltage divider!
Servo PanServo;
Servo TiltServo;

// Calibrated for front-hemisphere scan (Tilt = 90 is horizontal forward)
const int PanMin = 15;
const int PanMax = 165;
const int TiltMin = 45;   // Adjust so sensor clears table/bracket
const int TiltMax = 130;
const int StepDeg = 5;
const int StepDelay = 50; // Settle time for SG90 before pinging
const int PingDelay = 55; // Prevents indoor ultrasonic ghosting between samples

void setup() {
  Serial.begin(115200);
  pinMode(TriggerPin, OUTPUT);
  pinMode(EchoPin, INPUT);
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  PanServo.setPeriodHertz(50);
  PanServo.attach(PanPin, 600, 2400);
  TiltServo.setPeriodHertz(50);
  TiltServo.attach(TiltPin, 600, 2400);
  PanServo.write(90);
  TiltServo.write(90);
  delay(1500);
  Serial.println("# Ready. Send 'S' to start scan.");
}
float readSingleDist() 
{
  digitalWrite(TriggerPin, LOW);
  delayMicroseconds(2);
  digitalWrite(TriggerPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(TriggerPin, LOW);


  // 16000 us timeout ≈ 272 cm max range
  unsigned long interval = pulseIn(EchoPin, HIGH, 16000);
  if (interval == 0) 
  {
    return -1.0f;
  }
  return (interval * 0.0343f) / 2.0f;
}

// Median of valid readings only (ignores -1.0 timeouts)
float getDist() 
{
  float valid[3];
  int count = 0;
  for (int i = 0; i < 3; i++) 
  {
    float d = readSingleDist();
    if (d >= 2.0f && d <= 275.0f) 
    {
      valid[count++] = d;
    }
    if (i < 2) 
    {
      delay(PingDelay);
    }
  }
  if (count == 0) 
  {
    return -1.0f;
  }
  if (count == 1) 
  {
    return valid[0];
  }
  if (count == 2) 
  {
    return (valid[0] + valid[1]) * 0.5f;
  }
  // Sort 3 valid samples
  if (valid[0] > valid[1]) { float t = valid[0]; valid[0] = valid[1]; valid[1] = t; }
  if (valid[1] > valid[2]) { float t = valid[1]; valid[1] = valid[2]; valid[2] = t; }
  if (valid[0] > valid[1]) { float t = valid[0]; valid[0] = valid[1]; valid[1] = t; }
  return valid[1];
}
bool checkAbort()
{
  while(Serial.available()) 
  {
    char abort = Serial.read();
    if(abort == 'X' || abort == 'x')
    {
      Serial.println("Scan has been aborted by user");
      return true;
    }
  }
  return false;
}
void returnHome()
{
  TiltServo.write(90);
  delay(500);
  PanServo.write(90);
  delay(1000);
}
void runScan() 
{
  Serial.println("# Scan start");
  TiltServo.write(TiltMin);
  delay(350);
  PanServo.write(PanMin);
  delay(650);
  bool panRight = true;
  for (int tilt = TiltMin; tilt <= TiltMax; tilt += StepDeg) 
  {
    TiltServo.write(tilt);
    delay(StepDelay * 2);
    if (panRight) 
    {
      for (int pan = PanMin; pan <= PanMax; pan += StepDeg)
      {
        if(checkAbort())
        {
          Serial.println("Scan Aborted");
          returnHome();
          return;
        }
        PanServo.write(pan);
        delay(StepDelay);
        Serial.printf("%d,%d,%.2f\n", pan, tilt, getDist());
      }
    } 
    else 
    {
      for (int pan = PanMax; pan >= PanMin; pan -= StepDeg) 
      {
        if(checkAbort())
        {
          Serial.println("Scan Aborted");
          returnHome();
          return;
        }
        PanServo.write(pan);
        delay(StepDelay);
        Serial.printf("%d,%d,%.2f\n", pan, tilt, getDist());
      }
    }
    panRight = !panRight;
  }
  Serial.println("# Scan complete. Returning home...");
  returnHome();
}
void loop() 
{
  if (Serial.available()) 
  {
    char cmd = Serial.read();
    if (cmd == 'S' || cmd == 's') 
    {
      runScan();
      while(Serial.available()) 
      { 
        Serial.read();
      } // Clear any extra input
      Serial.println("# Ready. Send 'S' to start scan.");
    }
  }
}
