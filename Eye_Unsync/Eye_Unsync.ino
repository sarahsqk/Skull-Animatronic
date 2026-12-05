#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

// ---------- Joystick pins (unchanged) ----------
const int LEFT_X_PIN    = A1;
const int LEFT_Y_PIN    = A3;
const int LEFT_BTN_PIN  = 12;

const int RIGHT_X_PIN   = A0;
const int RIGHT_Y_PIN   = A2;
const int RIGHT_BTN_PIN = 3;

// ---------- PCA9685 channels ----------
const int CH_NECK_ROT  = 0;   // MG996R
const int CH_TILT_A    = 1;   // MG996R
const int CH_TILT_B    = 2;   // MG996R
const int CH_LEFT_LID  = 3;   // 9g
const int CH_LEFT_EYE  = 4;   // 9g
const int CH_RIGHT_LID = 5;   // 9g
const int CH_RIGHT_EYE = 6;   // 9g

// ---------- Pulse limits (µs) ----------
const int NECK_MIN_US  = 500;
const int NECK_MAX_US  = 2500;
const int SMALL_MIN_US = 500;
const int SMALL_MAX_US = 2400;

// ---------- Centres (µs) ----------
const float EYE_CENTER      = 1500;
const float LID_OPEN        = 1500;
const float NECK_ROT_CENTER = 1500;
const float TILT_CENTER     = 1650;

// ---------- Angles ----------
const float US_PER_DEG = 2000.0 / 180.0;
const float EYE_DEG      = 90;
const float NECK_ROT_DEG = 90;
const float TILT_DEG     = 45;
const float LID_CLOSE_US = 600;

const int EYE_L_DIR    = 1;
const int EYE_R_DIR    = 1;
const int NECK_ROT_DIR = 1;
const int TILT_DIR     = 1;

// ---------- Joystick filtering ----------
const int DEADZONE_LEFT    = 40;
const int DEADZONE_RIGHT_X = 50;
const int DEADZONE_RIGHT_Y = 70;   // largest, because this axis is the noisiest

// Ignore changes smaller than this (one PCA9685 step is about 4.9 µs)
const int MIN_STEP_US = 6;

// Last value sent to each channel
int lastSent[16];

int cLeftX, cLeftY, cRightX, cRightY;   // calibrated centres

float leftEye    = EYE_CENTER;
float rightEye   = EYE_CENTER;
float neckRot    = NECK_ROT_CENTER;
float tiltOffset = 0;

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

// Median of 5 samples: removes short spikes from servo noise
int medianRead(int pin) {
  int s[5];
  for (int i = 0; i < 5; i++) {
    s[i] = analogRead(pin);
  }
  // Simple sort
  for (int i = 0; i < 4; i++) {
    for (int j = i + 1; j < 5; j++) {
      if (s[j] < s[i]) {
        int t = s[i];
        s[i] = s[j];
        s[j] = t;
      }
    }
  }
  return s[2];
}

// Returns -1.0 to +1.0 relative to the calibrated centre
float readAxis(int pin, int centre, int deadzone) {
  int v = medianRead(pin) - centre;
  if (abs(v) < deadzone) return 0;
  float f = (v > 0) ? v / (float)(1023 - centre) : v / (float)centre;
  return constrain(f, -1.0, 1.0);
}

float smooth(float previous, float target, float amount) {
  return target * amount + previous * (1.0 - amount);
}

// Only sends a new value if it differs enough from the last one sent
void writeChannel(int channel, float us, int minUs, int maxUs) {
  int v = constrain((int)us, minUs, maxUs);
  if (abs(v - lastSent[channel]) < MIN_STEP_US) return;
  pwm.writeMicroseconds(channel, v);
  lastSent[channel] = v;
}

void writeNeck(int channel, float us) {
  writeChannel(channel, us, NECK_MIN_US, NECK_MAX_US);
}

void writeSmall(int channel, float us) {
  writeChannel(channel, us, SMALL_MIN_US, SMALL_MAX_US);
}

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

  for (int i = 0; i < 16; i++) lastSent[i] = -1000;

  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(50);
  delay(10);

  // Keep both sticks untouched during power-up
  cLeftX  = averageRead(LEFT_X_PIN);
  cLeftY  = averageRead(LEFT_Y_PIN);
  cRightX = averageRead(RIGHT_X_PIN);
  cRightY = averageRead(RIGHT_Y_PIN);

  writeNeck(CH_NECK_ROT, NECK_ROT_CENTER);
  writeNeck(CH_TILT_A, TILT_CENTER);
  writeNeck(CH_TILT_B, TILT_CENTER);

  writeSmall(CH_LEFT_EYE, EYE_CENTER);
  writeSmall(CH_RIGHT_EYE, EYE_CENTER);
  writeSmall(CH_LEFT_LID, LID_OPEN);
  writeSmall(CH_RIGHT_LID, LID_OPEN);
}

// ---------- Main loop ----------
void loop() {
  // Right X: right eyeball (more filtering, slower smoothing)
  float rX = readAxis(RIGHT_X_PIN, cRightX, DEADZONE_RIGHT_X);
  rightEye = smooth(rightEye,
                    EYE_CENTER + rX * EYE_DEG * US_PER_DEG * EYE_R_DIR,
                    0.02);

  // Right Y: neck rotate (noisiest axis)
  float rY = readAxis(RIGHT_Y_PIN, cRightY, DEADZONE_RIGHT_Y);
  neckRot = smooth(neckRot,
                   NECK_ROT_CENTER + rY * NECK_ROT_DEG * US_PER_DEG * NECK_ROT_DIR,
                   0.02);

  // Left X: left eyeball
  float lX = readAxis(LEFT_X_PIN, cLeftX, DEADZONE_LEFT);
  leftEye = smooth(leftEye,
                   EYE_CENTER + lX * EYE_DEG * US_PER_DEG * EYE_L_DIR,
                   0.03);

  // Left Y: neck tilt
  float lY = readAxis(LEFT_Y_PIN, cLeftY, DEADZONE_LEFT);
  tiltOffset = smooth(tiltOffset,
                      lY * TILT_DEG * US_PER_DEG * TILT_DIR,
                      0.03);

  // Blinks
  float leftClosed  = updateBlink(LEFT_BTN_PIN,  leftActive,  leftLast,  leftStart);
  float rightClosed = updateBlink(RIGHT_BTN_PIN, rightActive, rightLast, rightStart);

  // Neck (MG996R)
  writeNeck(CH_NECK_ROT, neckRot);
  writeNeck(CH_TILT_A,   TILT_CENTER - tiltOffset);
  writeNeck(CH_TILT_B,   TILT_CENTER + tiltOffset);

  // Eyes and lids (9g)
  writeSmall(CH_RIGHT_EYE, rightEye);
  writeSmall(CH_LEFT_EYE,  leftEye);
  writeSmall(CH_LEFT_LID,  LID_OPEN - leftClosed  * LID_CLOSE_US);
  writeSmall(CH_RIGHT_LID, LID_OPEN + rightClosed * LID_CLOSE_US);

  delay(5);
}