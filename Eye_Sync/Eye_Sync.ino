#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

const int JOY_X   = A1;   // eyes left/right
const int JOY_Y   = A3;   // head forward/back
const int JOY_BTN = 12;   // blink

// Set to true if the right eye moves the opposite way from the left
const bool MIRROR_EYES = false;

// PCA9685 channels
const int CH_NECK_ROTATE = 0;
const int CH_NECK_A      = 1;
const int CH_NECK_B      = 2;
const int CH_LID_A       = 3;   // left eyelid
const int CH_EYE_A       = 4;   // left eyeball
const int CH_LID_B       = 5;   // right eyelid
const int CH_EYE_B       = 6;   // right eyeball

// Rest positions (from the original puppet code)
const int NECK_ROTATE_REST = 1200;
const int NECK_FRONT_REST  = 1650;
const int EYE_REST         = 1500;
const int LID_OPEN         = 1500;
const int LID_CLOSED       = 900;   // left lid; right lid uses 3000 minus this

const int DEADZONE = 8;

float xSmooth = 512;
float ySmooth = 512;
float lidSmooth = LID_OPEN;

void writeServo(int channel, int us) {
  pwm.writeMicroseconds(channel, constrain(us, 600, 2400));
}

void setup() {
  Serial.begin(115200);
  pinMode(JOY_BTN, INPUT_PULLUP);

  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(50);
  delay(10);

  writeServo(CH_NECK_ROTATE, NECK_ROTATE_REST);
  writeServo(CH_NECK_A, NECK_FRONT_REST);
  writeServo(CH_NECK_B, NECK_FRONT_REST);
  writeServo(CH_EYE_A, EYE_REST);
  writeServo(CH_EYE_B, EYE_REST);
  writeServo(CH_LID_A, LID_OPEN);
  writeServo(CH_LID_B, 3000 - LID_OPEN);
}

void loop() {
  int x = analogRead(JOY_X);
  int y = analogRead(JOY_Y);

  if (abs(x - 512) < DEADZONE) x = 512;
  if (abs(y - 512) < DEADZONE) y = 512;

  xSmooth = x * 0.05 + xSmooth * 0.95;
  ySmooth = y * 0.05 + ySmooth * 0.95;

  // Eyes: X axis, left/right
  int eyePos = constrain((int)(EYE_REST + (xSmooth - 512)), 1000, 2000);
  writeServo(CH_EYE_A, eyePos);
  writeServo(CH_EYE_B, MIRROR_EYES ? 3000 - eyePos : eyePos);

  // Head: Y axis, forward/back (same direction on both neck servos)
  int headPos = constrain((int)(NECK_FRONT_REST + (ySmooth - 512)), 1000, 2200);
  writeServo(CH_NECK_ROTATE, NECK_ROTATE_REST);
  writeServo(CH_NECK_A, headPos);
  writeServo(CH_NECK_B, headPos);

  // Blink: button closes both lids while held
  bool blink = (digitalRead(JOY_BTN) == LOW);
  float lidTarget = blink ? LID_CLOSED : LID_OPEN;
  lidSmooth = lidTarget * 0.1 + lidSmooth * 0.9;
  int lidPos = (int)lidSmooth;
  writeServo(CH_LID_A, lidPos);
  writeServo(CH_LID_B, 3000 - lidPos);

  static unsigned long lastPrint = 0;
  if (millis() - lastPrint > 100) {
    lastPrint = millis();
    Serial.print("X: "); Serial.print(x);
    Serial.print("  Y: "); Serial.print(y);
    Serial.print("  Eye: "); Serial.print(eyePos);
    Serial.print("  Head: "); Serial.print(headPos);
    Serial.print("  Lid: "); Serial.print(lidPos);
    Serial.print("  Blink: "); Serial.println(blink ? "ON" : "off");
  }

  delay(10);
}