// =====================================================================
//  Skull Animatronic controller - ESP32 (ESP32Servo library)
//  Eye + neck + eyelid math is taken unchanged from puppet.ino.
//  Jaw removed. Servos: MG90S (neck), SG90 (eyes, eyelids).
//  Presets: Wink, Surprise, Sleep, Laugh (buttons). Power: on/off.
//  Status: untested draft - calibrate offsets and servo directions.
// =====================================================================
#include <ESP32Servo.h>

// ---------------- PINS (suggested - check against your ESP32 board) ----------------
// Joystick 1 : X = eyes side-to-side (pot2), Y = eyelids (pot4)
// Joystick 2 : X = neck rotation (pot1),     Y = neck front-back (pot6)
// Joystick 3 : X = neck side-to-side (pot5)  (Y unused)
const int POT_EYE     = 34;   // pot2
const int POT_LID     = 35;   // pot4
const int POT_NECK_ROT = 36;  // pot1
const int POT_NECK_FB = 39;   // pot6
const int POT_NECK_SS = 32;   // pot5

// Buttons: wired pin -> GND, INPUT_PULLUP, active LOW
const int BTN_POWER = 23, BTN_LAUGH = 25, BTN_SURPRISE = 26, BTN_SLEEP = 27, BTN_WINK = 5;
enum { B_POWER, B_LAUGH, B_SURPRISE, B_SLEEP, B_WINK, NUM_BTN };
const int BTN_PIN[NUM_BTN] = {BTN_POWER, BTN_LAUGH, BTN_SURPRISE, BTN_SLEEP, BTN_WINK};

const int LED_LEFT = 4, LED_RIGHT = 14;

// Servos (same numbering as puppet.ino)
//  servo1 neck rotate | servo2/servo3 neck tilt (differential)
//  servo4/servo6 eyelids | servo5/servo7 eyes
Servo servo1, servo2, servo3, servo4, servo5, servo6, servo7;

// ---------------- STATE ----------------
int pot1 = 512, pot2 = 512, pot4 = 512, pot5 = 512, pot6 = 512;   // 0..1023 domain as in puppet

float pot1Scaled, pot2Scaled, pot4Scaled, pot4aScaled, pot5Scaled, pot6Scaled;
float pot1Smoothed = 512, pot2Smoothed = 512, pot4Smoothed = 512, pot4aSmoothed = 512;
float pot5Smoothed = 512, pot6Smoothed = 512;
float pot1SmoothedPrev = 512, pot2SmoothedPrev = 512, pot4SmoothedPrev = 512;
float pot4aSmoothedPrev = 512, pot5SmoothedPrev = 512, pot6SmoothedPrev = 512;

bool powerOn = false;
enum Preset { NONE, WINK, SURPRISE, SLEEP, LAUGH };
Preset preset = NONE;
unsigned long presetStart = 0;
const unsigned long PRESET_MS = 3000;

float off[8] = {0};     // preset offsets in microseconds, indexed by servo number
bool ledL = false, ledR = false;

// ---------------- HELPERS ----------------
// ESP32 ADC is 0..4095; shift right by 2 to get puppet's 0..1023 range
int readPot(int pin) { return analogRead(pin) >> 2; }

bool buttonPressed(int i) {
  static bool lastState[NUM_BTN];
  static unsigned long lastChange[NUM_BTN];
  static bool init = false;
  if (!init) {
    for (int k = 0; k < NUM_BTN; k++) { lastState[k] = HIGH; lastChange[k] = 0; }
    init = true;
  }
  bool s = digitalRead(BTN_PIN[i]);
  if (s != lastState[i] && millis() - lastChange[i] > 30) {
    lastChange[i] = millis();
    lastState[i] = s;
    return s == LOW;
  }
  return false;
}

void startPreset(Preset p) { preset = p; presetStart = millis(); }

// ---------------- PRESETS ----------------
// Offsets are added to the manual servo position, ramped in over 0.8 s.
// Signs are a guess - flip them to match your mounting.
void applyPreset(unsigned long t) {
  float ms = t;
  float f = min(ms / 800.0f, 1.0f);
  float wave = sin(2 * PI * ms / 400.0f);

  switch (preset) {
    case WINK:      // left lid closes, right eye glows, head tilts forward
      off[4] = -400 * f;
      off[2] = +150 * f;
      off[3] = +150 * f;
      ledR = true;
      break;

    case SURPRISE:  // lids open wide, both eyes glow, head goes back
      off[4] = +300 * f;
      off[6] = -300 * f;
      off[2] = -150 * f;
      off[3] = -150 * f;
      ledL = ledR = true;
      break;

    case SLEEP:     // head drops, lids droop
      off[2] = +300 * f;
      off[3] = +300 * f;
      off[4] = -300 * f;
      off[6] = +300 * f;
      break;

    case LAUGH: {   // head rocks fast, eyes blink
      off[1] = 200 * wave * f;
      off[2] = 150 * wave * f;
      off[3] = 150 * wave * f;
      float blink = (wave > 0.9f) ? -400.0f : 0.0f;
      off[4] = blink * f;
      off[6] = -blink * f;
      break;
    }

    default: break;
  }
}

// ---------------- SETUP ----------------
void setup() {
  Serial.begin(115200);

  for (int i = 0; i < NUM_BTN; i++) pinMode(BTN_PIN[i], INPUT_PULLUP);
  pinMode(LED_LEFT, OUTPUT);
  pinMode(LED_RIGHT, OUTPUT);
  digitalWrite(LED_LEFT, LOW);
  digitalWrite(LED_RIGHT, LOW);

  servo1.setPeriodHertz(50); servo1.attach(13, 500, 2500);
  servo2.setPeriodHertz(50); servo2.attach(16, 500, 2500);
  servo3.setPeriodHertz(50); servo3.attach(17, 500, 2500);
  servo4.setPeriodHertz(50); servo4.attach(18, 500, 2500);
  servo5.setPeriodHertz(50); servo5.attach(19, 500, 2500);
  servo6.setPeriodHertz(50); servo6.attach(21, 500, 2500);
  servo7.setPeriodHertz(50); servo7.attach(22, 500, 2500);

  // rest pose, same as puppet.ino
  servo1.writeMicroseconds(1200);
  servo2.writeMicroseconds(1650);
  servo3.writeMicroseconds(1650);
  servo4.writeMicroseconds(1500);
  servo5.writeMicroseconds(1500);
  servo6.writeMicroseconds(1500);
  servo7.writeMicroseconds(1500);
}

// ---------------- MAIN LOOP (200 Hz) ----------------
void loop() {
  static unsigned long lastTick = 0;
  if (millis() - lastTick < 5) return;
  lastTick = millis();

  // read every button every tick so edges stay correct
  bool pPower = buttonPressed(B_POWER);
  bool pLaugh = buttonPressed(B_LAUGH);
  bool pSurp  = buttonPressed(B_SURPRISE);
  bool pSleep = buttonPressed(B_SLEEP);
  bool pWink  = buttonPressed(B_WINK);

  if (pPower) { powerOn = !powerOn; preset = NONE; }

  ledL = ledR = false;
  for (int k = 0; k < 8; k++) off[k] = 0;

  if (powerOn) {
    if (preset != NONE && millis() - presetStart > PRESET_MS) preset = NONE;
    if (preset == NONE) {
      if      (pLaugh) startPreset(LAUGH);
      else if (pSurp)  startPreset(SURPRISE);
      else if (pSleep) startPreset(SLEEP);
      else if (pWink)  startPreset(WINK);
    }
    pot1 = readPot(POT_NECK_ROT);
    pot2 = readPot(POT_EYE);
    pot4 = readPot(POT_LID);
    pot5 = readPot(POT_NECK_SS);
    pot6 = readPot(POT_NECK_FB);
    if (preset != NONE) applyPreset(millis() - presetStart);
  } else {
    // power off: centre every pot value so the outputs settle at rest pose
    pot1 = pot2 = pot4 = pot5 = pot6 = 512;
  }

  // ---- scale (identical to puppet.ino) ----
  pot1Scaled  = ((pot1 - 512) * -1.6) + 1200;
  pot2Scaled  = (pot2 - 512) + 1500;
  pot4Scaled  = ((pot4 - 512) * 1.2) + 1500;
  pot4aScaled = ((pot4 - 512) * -1.2) + 1500;
  pot5Scaled  = (pot5 - 512) * 1.5;
  pot6Scaled  = (pot6 - 512) + 1650;

  pot4Scaled  = constrain(pot4Scaled, 900, 1500);
  pot4aScaled = constrain(pot4aScaled, 1500, 2100);

  // ---- smooth (identical constants to puppet.ino) ----
  pot1Smoothed  = (pot1Scaled  * 0.02) + (pot1SmoothedPrev  * 0.98);
  pot2Smoothed  = (pot2Scaled  * 0.02) + (pot2SmoothedPrev  * 0.98);
  pot4Smoothed  = (pot4Scaled  * 0.05) + (pot4SmoothedPrev  * 0.95);
  pot4aSmoothed = (pot4aScaled * 0.05) + (pot4aSmoothedPrev * 0.95);
  pot5Smoothed  = (pot5Scaled  * 0.02) + (pot5SmoothedPrev  * 0.98);
  pot6Smoothed  = (pot6Scaled  * 0.02) + (pot6SmoothedPrev  * 0.98);

  pot1SmoothedPrev  = pot1Smoothed;
  pot2SmoothedPrev  = pot2Smoothed;
  pot4SmoothedPrev  = pot4Smoothed;
  pot4aSmoothedPrev = pot4aSmoothed;
  pot5SmoothedPrev  = pot5Smoothed;
  pot6SmoothedPrev  = pot6Smoothed;

  // ---- write servos (same mapping as puppet.ino, plus preset offsets) ----
  servo1.writeMicroseconds(constrain(pot1Smoothed + off[1], 800, 2200));
  servo2.writeMicroseconds(constrain(pot6Smoothed - pot5Smoothed + off[2], 800, 2200));
  servo3.writeMicroseconds(constrain(pot6Smoothed + pot5Smoothed + off[3], 800, 2200));

  servo5.writeMicroseconds(constrain(pot2Smoothed + off[5], 800, 2200));   // eye
  servo7.writeMicroseconds(constrain(pot2Smoothed + off[7], 800, 2200));   // eye

  servo4.writeMicroseconds(constrain(pot4Smoothed + off[4], 800, 2200));   // eyelid
  servo6.writeMicroseconds(constrain(pot4aSmoothed + off[6], 800, 2200));  // eyelid

  digitalWrite(LED_LEFT,  ledL ? HIGH : LOW);
  digitalWrite(LED_RIGHT, ledR ? HIGH : LOW);
}
