// =====================================================================
//  Basic servo check - ESP32 + PCA9685, 7 servos on channels 0-6
//  Requires libraries: "Adafruit PWM Servo Driver" and "Adafruit BusIO"
// =====================================================================
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

const int NUM_SERVOS = 7;          // channels 0 to 6 on the PCA9685
const int SERVO_MIN_US = 500;      // pulse width at 0 degrees
const int SERVO_MAX_US = 2500;     // pulse width at 180 degrees

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);  // default address

void setAllAngles(int angle) {
  int us = map(angle, 0, 180, SERVO_MIN_US, SERVO_MAX_US);
  for (int ch = 0; ch < NUM_SERVOS; ch++) {
    pwm.writeMicroseconds(ch, us);
  }
}

void setup() {
  Serial.begin(115200);

  Wire.begin(21, 22);              // ESP32 default I2C: SDA = 21, SCL = 22
  pwm.begin();
  pwm.setPWMFreq(50);              // 50 Hz servo signal
  delay(10);

  setAllAngles(90);                // centre all servos
  Serial.println("7-servo check started (PCA9685)");
  delay(1000);
}

void loop() {
  for (int angle = 0; angle <= 180; angle++) {
    setAllAngles(angle);
    delay(15);
  }
  for (int angle = 180; angle >= 0; angle--) {
    setAllAngles(angle);
    delay(15);
  }
}