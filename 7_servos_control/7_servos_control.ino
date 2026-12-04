#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

#define NUM_SERVOS 7
#define SERVO_MIN 500
#define SERVO_MAX 2500

// Control an individual servo
void setAngle(int channel, int angle) {

  angle = constrain(angle, -90, 90);

  int pulse = map(angle, -90, 90, SERVO_MIN, SERVO_MAX);

  pwm.writeMicroseconds(channel, pulse);
}

// Control all servos together
void setAllAngles(int angle) {

  for (int servo = 0; servo < NUM_SERVOS; servo++) {
    setAngle(servo, angle);
  }
}

void setup() {

  Serial.begin(9600);
  Wire.begin();

  if (!pwm.begin()) {
    Serial.println("PCA9685 NOT detected!");

    while (1) {
      delay(1000);
    }
  }

  pwm.setPWMFreq(50);
  delay(100);

  // Initialize all servos to centre
  setAllAngles(0);
  delay(3000);

  Serial.println("All 7 servos initialized");
}

void loop() {

  for (int servo = 0; servo < NUM_SERVOS; servo++) {

    Serial.print("Testing servo: ");
    Serial.println(servo);

    setAngle(servo, 0);
    delay(2000);

    setAngle(servo, -90);
    delay(2000);

    setAngle(servo, 0);
    delay(2000);

    setAngle(servo, 90);
    delay(2000);

    setAngle(servo, 0);
    delay(2000);
  }
}