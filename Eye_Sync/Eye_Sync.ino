#include <Servo.h>

const int JOY_X = A1;
const int JOY_Y = A3;
const int JOY_BTN = 12;

// Set to true if the right eye moves the opposite way from the left
const bool MIRROR_EYES = false;

Servo eyeA;   // servo5, pin 8
Servo eyeB;   // servo7, pin 10
Servo lidA;   // servo4, pin 7
Servo lidB;   // servo6, pin 9

float xSmooth = 512;
float ySmooth = 512;

void setup() {
  Serial.begin(115200);
  pinMode(JOY_BTN, INPUT_PULLUP);

  eyeA.attach(8);
  eyeB.attach(10);
  lidA.attach(7);
  lidB.attach(9);

  // Start centered
  eyeA.writeMicroseconds(1500);
  eyeB.writeMicroseconds(1500);
  lidA.writeMicroseconds(1500);
  lidB.writeMicroseconds(1500);
}

void loop() {
  int x = analogRead(JOY_X);
  int y = analogRead(JOY_Y);

  // Small dead zone so the servos don't jitter at center
  if (abs(x - 512) < 8) x = 512;
  if (abs(y - 512) < 8) y = 512;

  // Smooth the readings
  xSmooth = x * 0.05 + xSmooth * 0.95;
  ySmooth = y * 0.05 + ySmooth * 0.95;

  // Eyes: left/right
  float eyeTarget = 1500 + (xSmooth - 512);
  eyeTarget = constrain(eyeTarget, 1000, 2000);
  int eyePos = (int)eyeTarget;
  eyeA.writeMicroseconds(eyePos);
  eyeB.writeMicroseconds(MIRROR_EYES ? 3000 - eyePos : eyePos);

  // Eyelids: both directions, mirrored
  float lidTarget = 1500 + (ySmooth - 512) * 1.2;
  lidTarget = constrain(lidTarget, 900, 2100);
  int lidPos = (int)lidTarget;
  lidA.writeMicroseconds(lidPos);
  lidB.writeMicroseconds(3000 - lidPos);

  // Debug output every ~100 ms
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint > 100) {
    lastPrint = millis();
    Serial.print("X: "); Serial.print(x);
    Serial.print("  Y: "); Serial.print(y);
    Serial.print("  Eye: "); Serial.print(eyePos);
    Serial.print("  Lid: "); Serial.print(lidPos);
    Serial.print("  Button: ");
    Serial.println(digitalRead(JOY_BTN) == LOW ? "PRESSED" : "released");
  }

  delay(10);
}