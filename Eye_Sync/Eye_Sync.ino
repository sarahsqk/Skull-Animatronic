#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

const int JOY_X   = A1;
const int JOY_Y   = A3;
const int JOY_BTN = 12;

// Set to true if the right eye moves the opposite way from the left
const bool MIRROR_EYES = false;

// PCA9685 channels
const int CH_LID_A = 3;   // left eyelid
const int CH_EYE_A = 4;   // left eyeball
const int CH_LID_B = 5;   // right eyelid
const int CH_EYE_B = 6;   // right eyeball

const int DEADZONE = 8;

float xSmooth = 512;
float ySmooth = 512;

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

  writeServo(CH_EYE_A, 1500);
  writeServo(CH_EYE_B, 1500);
  writeServo(CH_LID_A, 1500);
  writeServo(CH_LID_B, 1500);
}

void loop() {
  int x = analogRead(JOY_X);
  int y = analogRead(JOY_Y);

  if (abs(x - 512) < DEADZONE) x = 512;
  if (abs(y - 512) < DEADZONE) y = 512;

  xSmooth = x * 0.05 + xSmooth * 0.95;
  ySmooth = y * 0.05 + ySmooth * 0.95;

  // Eyes: left/right
  int eyePos = constrain((int)(1500 + (xSmooth - 512)), 1000, 2000);
  writeServo(CH_EYE_A, eyePos);
  writeServo(CH_EYE_B, MIRROR_EYES ? 3000 - eyePos : eyePos);

  // Eyelids: both directions, mirrored
  int lidPos = constrain((int)(1500 + (ySmooth - 512) * 1.2), 900, 2100);
  writeServo(CH_LID_A, lidPos);
  writeServo(CH_LID_B, 3000 - lidPos);

  static unsigned long lastPrint = 0;
  if (millis() - lastPrint > 100) {
    lastPrint = millis();
    Serial.print("X: "); Serial.print(x);
    Serial.print("  Y: "); Serial.print(y);
    Serial.print("  Eye: "); Serial.print(eyePos);
    Serial.print("  Lid: "); Serial.println(lidPos);
  }

  delay(10);
}