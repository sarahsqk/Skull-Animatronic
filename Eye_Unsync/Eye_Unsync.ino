#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

// Left eye joystick
const int LEFT_X   = A1;   // left eyeball left/right
const int LEFT_Y   = A3;   // neck tilt
const int LEFT_BTN = 12;   // left blink

// Right eye joystick
const int RIGHT_X   = A0;  // right eyeball left/right
const int RIGHT_Y   = A2;  // head turn
const int RIGHT_BTN = 3;   // right blink

// PCA9685 channels
const int CH_NECK_ROTATE = 0;
const int CH_NECK_A      = 1;   // tilt motor A
const int CH_NECK_B      = 2;   // tilt motor B
const int CH_LID_L       = 3;
const int CH_EYE_L       = 4;
const int CH_LID_R       = 5;
const int CH_EYE_R       = 6;

// Rest positions and limits
const int DEADZONE = 20;
const float NECK_FRONT_REST  = 1650;
const float NECK_ROTATE_REST = 1200;
const float EYE_REST         = 1500;
const float LID_OPEN         = 1500;
const float LID_CLOSE_AMOUNT = 600;   // left lid goes to 900, right lid to 2100

// Blink timing (ms)
const unsigned long CLOSE_MS = 80;
const unsigned long HOLD_MS  = 80;
const unsigned long OPEN_MS  = 100;

// Smoothed outputs
float leftEye   = EYE_REST;
float rightEye  = EYE_REST;
float neckTilt  = 0;
float neckRotate = NECK_ROTATE_REST;

// Blink state for each eye
bool leftActive = false;
bool rightActive = false;
bool leftLastPressed = false;
bool rightLastPressed = false;
unsigned long leftStart = 0;
unsigned long rightStart = 0;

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

// Returns how closed the lid is: 0 = open, 1 = closed.
// One press starts one blink. Holding the button does not repeat it.
float updateBlink(int pin, bool &active, bool &lastPressed, unsigned long &startMs) {
  bool pressed = (digitalRead(pin) == LOW);
  if (pressed && !lastPressed && !active) {
    active = true;
    startMs = millis();
  }
  lastPressed = pressed;

  if (!active) return 0;

  unsigned long t = millis() - startMs;
  if (t < CLOSE_MS) return (float)t / CLOSE_MS;
  if (t < CLOSE_MS + HOLD_MS) return 1.0;
  if (t < CLOSE_MS + HOLD_MS + OPEN_MS) {
    return 1.0 - (float)(t - CLOSE_MS - HOLD_MS) / OPEN_MS;
  }
  active = false;
  return 0;
}

void setup() {
  pinMode(LEFT_BTN, INPUT_PULLUP);
  pinMode(RIGHT_BTN, INPUT_PULLUP);

  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(50);
  delay(10);

  writeServo(CH_NECK_ROTATE, NECK_ROTATE_REST);
  writeServo(CH_NECK_A, NECK_FRONT_REST);
  writeServo(CH_NECK_B, NECK_FRONT_REST);
  writeServo(CH_EYE_L, EYE_REST);
  writeServo(CH_EYE_R, EYE_REST);
  writeServo(CH_LID_L, LID_OPEN);
  writeServo(CH_LID_R, LID_OPEN);
}

void loop() {
  // Eyes: each joystick X controls its own eye
  int leftXIn  = readStick(LEFT_X);
  int rightXIn = readStick(RIGHT_X);
  leftEye  = smooth(leftEye,  (leftXIn  - 512) + EYE_REST, 0.02);
  rightEye = smooth(rightEye, (rightXIn - 512) + EYE_REST, 0.02);

  // Neck tilt: left Y. Motor A and motor B move in opposite directions.
  int leftYIn = readStick(LEFT_Y);
  neckTilt = smooth(neckTilt, (leftYIn - 512) * 1.2, 0.02);

  // Head turn: right Y drives the rotate motor
  int rightYIn = readStick(RIGHT_Y);
  float turnTarget = (rightYIn - 512) * -1.6 + NECK_ROTATE_REST;
  neckRotate = smooth(neckRotate, constrain(turnTarget, 700.0, 1700.0), 0.02);

  // Blinks: each button closes its own lid once per press
  float leftClosed  = updateBlink(LEFT_BTN,  leftActive,  leftLastPressed,  leftStart);
  float rightClosed = updateBlink(RIGHT_BTN, rightActive, rightLastPressed, rightStart);

  float leftLidPos  = LID_OPEN - leftClosed  * LID_CLOSE_AMOUNT;
  float rightLidPos = LID_OPEN + rightClosed * LID_CLOSE_AMOUNT;

  // Write outputs
  writeServo(CH_EYE_L, leftEye);
  writeServo(CH_EYE_R, rightEye);
  writeServo(CH_LID_L, leftLidPos);
  writeServo(CH_LID_R, rightLidPos);

  writeServo(CH_NECK_ROTATE, neckRotate);
  writeServo(CH_NECK_A, NECK_FRONT_REST - neckTilt);
  writeServo(CH_NECK_B, NECK_FRONT_REST + neckTilt);

  delay(5);
}