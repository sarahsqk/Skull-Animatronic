#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

// Joystick inputs (A1, A3 and pin 12 match Eye_Sync)
const int LEFT_EYE_PIN  = A1;
const int RIGHT_EYE_PIN = A0;
const int LEFT_LID_PIN  = A3;
const int RIGHT_LID_PIN = A2;
const int BLINK_BTN     = 12;

// PCA9685 channels (match the friends' code)
const int CH_LID_L = 3;
const int CH_EYE_L = 4;
const int CH_LID_R = 5;
const int CH_EYE_R = 6;

const int DEADZONE = 20;

float leftEye  = 1500;
float rightEye = 1500;
float leftLid  = 1500;
float rightLid = 1500;

int readStick(int pin) {
  int v = analogRead(pin);
  if (abs(v - 512) < DEADZONE) v = 512;
  return v;
}

float smooth(float previous, float target, float amount) {
  return target * amount + previous * (1.0 - amount);
}

void writeServo(int channel, float us) {
  pwm.writeMicroseconds(channel, constrain((int)us, 600, 2400));
}

void setup() {
  pinMode(BLINK_BTN, INPUT_PULLUP);

  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(50);
  delay(10);

  writeServo(CH_EYE_L, leftEye);
  writeServo(CH_EYE_R, rightEye);
  writeServo(CH_LID_L, leftLid);
  writeServo(CH_LID_R, rightLid);
}

void loop() {
  int leftEyeIn  = readStick(LEFT_EYE_PIN);
  int rightEyeIn = readStick(RIGHT_EYE_PIN);
  int leftLidIn  = readStick(LEFT_LID_PIN);
  int rightLidIn = readStick(RIGHT_LID_PIN);
  bool blink     = (digitalRead(BLINK_BTN) == LOW);

  // Eyes
  leftEye  = smooth(leftEye,  (leftEyeIn  - 512) + 1500, 0.02);
  rightEye = smooth(rightEye, (rightEyeIn - 512) + 1500, 0.02);

  // Eyelids
  float leftLidTarget  = constrain((leftLidIn  - 512) * 1.2  + 1500, 900, 2100);
  float rightLidTarget = constrain((rightLidIn - 512) * -1.2 + 1500, 900, 2100);

  // Blink button closes both lids
  if (blink) {
    leftLidTarget  = 900;
    rightLidTarget = 2100;
  }

  leftLid  = smooth(leftLid,  leftLidTarget,  0.05);
  rightLid = smooth(rightLid, rightLidTarget, 0.05);

  writeServo(CH_EYE_L, leftEye);
  writeServo(CH_EYE_R, rightEye);
  writeServo(CH_LID_L, leftLid);
  writeServo(CH_LID_R, rightLid);

  delay(5);
}