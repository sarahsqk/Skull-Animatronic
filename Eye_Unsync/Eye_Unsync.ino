#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

// ---------- Joystick pins ----------
const int LEFT_X_PIN    = A1;
const int LEFT_Y_PIN    = A3;
const int LEFT_BTN_PIN  = 12;

const int RIGHT_X_PIN   = A0;
const int RIGHT_Y_PIN   = A2;
const int RIGHT_BTN_PIN = 3;

// ---------- PCA9685 channels ----------
const int CH_LEFT_LID  = 3;
const int CH_LEFT_EYE  = 4;
const int CH_RIGHT_LID = 5;
const int CH_RIGHT_EYE = 6;
const int CH_NECK_ROT  = 0;
const int CH_TILT_A    = 1;
const int CH_TILT_B    = 2;

// ---------- Reference (centre) positions, in µs ----------
const float EYE_CENTER      = 1500;
const float LID_OPEN        = 1500;
const float NECK_ROT_CENTER = 1500;   // the original code used 1200; 1500 gives full travel both ways
const float TILT_CENTER     = 1650;

// ---------- Angles ----------
// Pulse range is 500 to 2500 µs for 180°, so 1° = 11.1 µs.
// If a motion measures off, adjust this value, not the angles.
const float US_PER_DEG = 2000.0 / 180.0;

const float EYE_DEG      = 90;    // full stick = 90° each way
const float NECK_ROT_DEG = 90;    // full stick = 90° each way
const float TILT_DEG     = 45;    // full stick = 45° each way (tilt is limited)

// Blink closing distance in µs (about 54° of lid travel)
const float LID_CLOSE_US = 600;

// Direction flags: set to -1 to reverse a motion
const int EYE_L_DIR  = 1;
const int EYE_R_DIR  = 1;
const int NECK_ROT_DIR = 1;
const int TILT_DIR   = 1;

// ---------- Joystick settings ----------
const int DEADZONE = 40;   // counts ignored around each stick's centre

// Calibrated centre values (set in setup)
int cLeftX, cLeftY, cRightX, cRightY;

// Smoothed outputs
float leftEye    = EYE_CENTER;
float rightEye   = EYE_CENTER;
float neckRot    = NECK_ROT_CENTER;
float tiltOffset = 0;

// Blink state
bool leftActive = false, rightActive = false;
bool leftLast = false, rightLast = false;
unsigned long leftStart = 0, rightStart = 0;

const unsigned long CLOSE_MS = 80;
const unsigned long HOLD_MS  = 80;
const unsigned long OPEN_MS  = 100;

// ---------- Helpers ----------
int averageRead(int pin) {
  long sum = 0;
  for (int i = 0; i < 100; i++) {
    sum += analogRead(pin);
    delay(2);
  }
  return sum / 100;
}

// Returns -1.0 to +1.0 relative to the calibrated centre
float readAxis(int pin, int centre) {
  int v = analogRead(pin) - centre;
  if (abs(v) < DEADZONE) return 0;
  float f = (v > 0) ? v / (float)(1023 - centre) : v / (float)centre;
  return constrain(f, -1.0, 1.0);
}

float smooth(float previous, float target, float amount) {
  return target * amount + previous * (1.0 - amount);
}

void writeServo(int channel, float us) {
  pwm.writeMicroseconds(channel, constrain((int)us, 500, 2500));
}

// Returns how closed a lid is: 0 = open, 1 = closed.
// One press = one blink. Holding the button does not repeat it.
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

// ---------- Setup ----------
void setup() {
  pinMode(LEFT_BTN_PIN, INPUT_PULLUP);
  pinMode(RIGHT_BTN_PIN, INPUT_PULLUP);

  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(50);
  delay(10);

  // Keep both sticks untouched during power-up
  cLeftX  = averageRead(LEFT_X_PIN);
  cLeftY  = averageRead(LEFT_Y_PIN);
  cRightX = averageRead(RIGHT_X_PIN);
  cRightY = averageRead(RIGHT_Y_PIN);

  writeServo(CH_LEFT_EYE, EYE_CENTER);
  writeServo(CH_RIGHT_EYE, EYE_CENTER);
  writeServo(CH_NECK_ROT, NECK_ROT_CENTER);
  writeServo(CH_TILT_A, TILT_CENTER);
  writeServo(CH_TILT_B, TILT_CENTER);
  writeServo(CH_LEFT_LID, LID_OPEN);
  writeServo(CH_RIGHT_LID, LID_OPEN);
}

// ---------- Main loop ----------
void loop() {
  // Right X: right eyeball, ±90°
  float rX = readAxis(RIGHT_X_PIN, cRightX);
  rightEye = smooth(rightEye,
                    EYE_CENTER + rX * EYE_DEG * US_PER_DEG * EYE_R_DIR,
                    0.03);

  // Right Y: neck rotate, ±90°
  float rY = readAxis(RIGHT_Y_PIN, cRightY);
  neckRot = smooth(neckRot,
                   NECK_ROT_CENTER + rY * NECK_ROT_DEG * US_PER_DEG * NECK_ROT_DIR,
                   0.03);

  // Left X: left eyeball, ±90°
  float lX = readAxis(LEFT_X_PIN, cLeftX);
  leftEye = smooth(leftEye,
                   EYE_CENTER + lX * EYE_DEG * US_PER_DEG * EYE_L_DIR,
                   0.03);

  // Left Y: tilt motors move in opposite directions
  float lY = readAxis(LEFT_Y_PIN, cLeftY);
  tiltOffset = smooth(tiltOffset,
                      lY * TILT_DEG * US_PER_DEG * TILT_DIR,
                      0.03);

  // Blinks
  float leftClosed  = updateBlink(LEFT_BTN_PIN,  leftActive,  leftLast,  leftStart);
  float rightClosed = updateBlink(RIGHT_BTN_PIN, rightActive, rightLast, rightStart);

  // Write outputs
  writeServo(CH_RIGHT_EYE, rightEye);
  writeServo(CH_LEFT_EYE,  leftEye);
  writeServo(CH_NECK_ROT,  neckRot);
  writeServo(CH_TILT_A,    TILT_CENTER - tiltOffset);
  writeServo(CH_TILT_B,    TILT_CENTER + tiltOffset);
  writeServo(CH_LEFT_LID,  LID_OPEN - leftClosed  * LID_CLOSE_US);
  writeServo(CH_RIGHT_LID, LID_OPEN + rightClosed * LID_CLOSE_US);

  delay(5);
}