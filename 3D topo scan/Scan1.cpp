#include <Arduino.h>
#include <ESP32Servo.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
const int PanPin = 18;
const int TiltPin = 19;
const int TriggerPin = 26;
const int EchoPin = 27; // Connect HC-SR04 ECHO through a 1k/2k voltage divider!
const int I2cSdaPin = 21;
const int I2cSclPin = 22;
Servo PanServo;
Servo TiltServo;
LiquidCrystal_I2C* lcd = nullptr;

// Calibrated for front-hemisphere scan (Tilt = 90 is horizontal forward)
const int PanMin = 15;
const int PanMax = 165;
const int TiltMin = 45;   // Adjust so sensor clears table/bracket
const int TiltMax = 130;
const int StepDeg = 5;
const int StepDelay = 50; // Settle time for SG90 before pinging
const int PingDelay = 55; // Prevents indoor ultrasonic ghosting between samples

uint8_t DetectLCDAddress()
{
  const uint8_t addr[] = {0x27, 0x3F};
  for(uint8_t address :addr)
  {
    Wire.beginTransmission(address);
    if(Wire.endTransmission() == 0)
    {
      return address;
    }
  }
  return 0; // No valid address found
}
void LCDWriteLines(const char* line0, const char* line1)
{
  if(!lcd)
  {
    return;
  }
  char buff[17];
  snprintf(buff, sizeof(buff), "%-16.16s", line0);
  lcd->setCursor(0, 0);
  lcd->print(buff);
  snprintf(buff, sizeof(buff), "%-16.16s", line1);
  lcd->setCursor(0, 1);
  lcd->print(buff);
}
void LCD_showProgress(int pan, int tilt, float dist, int pct)
{
  if(!lcd)
  {
    return;
  }
  char line0[17];
  char line1[17];

  // Exactly 16 chars: e.g. "P:165 T:150 100%"
  snprintf(line0, sizeof(line0), "P:%3d T:%3d %3d%%", pan, tilt, pct);

  // Exactly 16 chars: e.g. "Dist: 124.5 cm " or "Dist: OutOfRange
  if(dist < 0.0f)
  {
    snprintf(line1, sizeof(line1), "Dist: OutofRange");
  }
  else
  {
    snprintf(line1, sizeof(line1), "Dist: %6.1f cm", dist);  
  }
  lcd->setCursor(0, 0);
  lcd->print(line0);
  lcd->setCursor(0, 1);
  lcd->print(line1);
}
void setup() 
{
  Serial.begin(115200);
  pinMode(TriggerPin, OUTPUT);
  pinMode(EchoPin, INPUT);
  Wire.begin(I2cSdaPin, I2cSclPin);
  Wire.setClock(100000);
  uint8_t lcdAddr = DetectLCDAddress();
  if (lcdAddr != 0) 
  {
    lcd = new LiquidCrystal_I2C(lcdAddr, 16, 2);
    lcd->init();
    lcd->backlight();
    LCDWriteLines("3D Topo Scanner", "Homing Servos...");
  } 
  else 
  {
    Serial.println("# Warning: I2C LCD not detected (0x27/0x3F). Continuing headless.");
  }
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  PanServo.setPeriodHertz(50);
  PanServo.attach(PanPin, 600, 2400);
  TiltServo.setPeriodHertz(50);
  TiltServo.attach(TiltPin, 600, 2400);
  PanServo.write(90);
  TiltServo.write(90);
  delay(1500);
  LCDWriteLines("3D Topo Scanner", "Send 'S' to Scan");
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
  LCDWriteLines("Scanning...", "Please Wait");
  Serial.println("# Scan start");
  TiltServo.write(TiltMin);
  delay(350);
  PanServo.write(PanMin);
  delay(650);
  bool panRight = true;
  int totalTilt = ((TiltMax - TiltMin) / StepDeg) + 1;
  int totalPan  = ((PanMax - PanMin) / StepDeg) + 1;
  int totalPts  = totalTilt * totalPan;
  int donePts   = 0;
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
          LCDWriteLines("Scan Aborted", "Returning Home");
          returnHome();
          return;
        }
        PanServo.write(pan);
        delay(StepDelay);
        float d = getDist();
        donePts++;
        int pct = (donePts * 100) / totalPts;
        LCD_showProgress(pan, tilt, d, pct);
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
          LCDWriteLines("Scan Aborted", "Returning Home");
          returnHome();
          return;
        }
        PanServo.write(pan);
        delay(StepDelay);
        float d = getDist();
        donePts++;
        int pct = (donePts * 100) / totalPts;
        LCD_showProgress(pan, tilt, d, pct);
        Serial.printf("%d,%d,%.2f\n", pan, tilt, getDist());
      }
    }
    panRight = !panRight;
  }
  LCDWriteLines("Scan Complete", "Returning Home");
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
      LCDWriteLines("Scan Complete", "Ready for Next Scan");
      Serial.println("# Ready. Send 'S' to start scan.");
    }
  }
}
