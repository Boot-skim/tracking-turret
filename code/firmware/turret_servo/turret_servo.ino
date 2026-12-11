// turret_servo.ino v5 — NO-HOME build
// Hardware: POSITIONAL servos on both axes (user swapped pan to positional)
//           pan: CH1 · tilt: CH0 · laser: D4 · pots: A2/A3
//
// == PHILOSOPHY: THERE IS NO HOME =======================================
// The turret holds whatever angle it was last commanded, forever.
// No defaults, no recentering, no watchdog snaps, no EEPROM homes.
// Power-on state: all channels FULL-OFF (pulse-free — both servos limp
// until the first command arrives; pan axis is vertical so limp = harmless,
// tilt may sag briefly until the tracker starts aiming).
// A continuous-rotation servo must NEVER be reinstalled on CH1: this build
// commands absolute angles and would coil a continuous servo instantly.
// ========================================================================
// Protocol (115200 baud):
//   P<deg>\n  pan absolute angle   (0..165)
//   T<deg>\n  tilt absolute angle  (0..178)
//   S<n>\n    legacy: relative pan jog, 1500 = hold (±0.2°/µs)
//   L1/L0\n   laser on/off
//   A\n       telemetry: A<tilt>,<pan>,<mode>
//   H\n       ignored (kept for tracker compat)
//   R/J/M\n   no-op (kept for tracker compat)
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);
// CONFIRMED DEC 1 (live T-ladder: T commands physically moved the PAN):
// physical PAN = CH0, physical TILT = CH1.
const int PAN_CH  = 0;
const int TILT_CH = 1;

const int LASER_PIN = 4;
const int POT_PAN   = A2;
const int POT_TILT  = A3;

const int PAN_MIN  = 0,   PAN_MAX  = 165;
const int TILT_MIN = 0,   TILT_MAX = 178;
const int TILT_STEP = 2;             // degrees per slew tick (~130°/s max)

int panCur = -1, panTarget = -1;     // -1 = never commanded (pulse-free)
int tiltCur = -1, tiltTarget = -1;
bool manualMode = false;
String buf;

void allOff() { for (int c = 0; c < 16; c++) pwm.setPWM(c, 0, 4096); }

void panWriteDeg(int deg) {
  if (deg < 0) return;                          // never commanded: stay off
  pwm.writeMicroseconds(PAN_CH, 500 + (long)deg * 2000 / 180);
  panCur = deg;
}
void tiltWriteDeg(int deg) {
  if (deg < 0) return;
  pwm.writeMicroseconds(TILT_CH, 500 + (long)deg * 2000 / 180);
  tiltCur = deg;
}

void outputsInit() {
  Wire.begin();
  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(50);
  delay(10);
  allOff();                          // boot: pulse-free, no position assumed
  pinMode(LASER_PIN, OUTPUT);
  pinMode(POT_PAN, INPUT);
  pinMode(POT_TILT, INPUT);
}

void setup() {
  Serial.begin(115200);
  outputsInit();
}

void loop() {
  static unsigned long lastStep = 0;
  unsigned long now = millis();

  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n')      { parseLine(buf); buf = ""; }
    else if (c != '\r') buf += c;
  }

  // slew toward targets once they exist (no home to fall back to)
  if (now - lastStep >= 15) {
    if (manualMode) {
      panTarget  = map(analogRead(POT_PAN),  0, 1023, PAN_MIN, PAN_MAX);
      tiltTarget = map(analogRead(POT_TILT), 0, 1023, TILT_MIN, TILT_MAX);
    }
    if (panTarget >= 0) {
      if (panCur < 0) panCur = panTarget;                  // first jump
      panCur += constrain(panTarget - panCur, -TILT_STEP, TILT_STEP);
      panWriteDeg(panCur);
    }
    if (tiltTarget >= 0) {
      if (tiltCur < 0) tiltCur = tiltTarget;
      tiltCur += constrain(tiltTarget - tiltCur, -TILT_STEP, TILT_STEP);
      tiltWriteDeg(tiltCur);
    }
    lastStep = now;
  }
}

void parseLine(String &s) {
  if (s.length() < 1) return;
  char kind = s[0];
  long val = s.length() > 1 ? s.substring(1).toInt() : 0;

  switch (kind) {
    case 'P': panTarget  = constrain((int)val, PAN_MIN, PAN_MAX);  break;
    case 'T': tiltTarget = constrain((int)val, TILT_MIN, TILT_MAX); break;
    case 'S': // legacy relative jog around the CURRENT angle (no home)
      if (panCur >= 0)
        panTarget = constrain(panCur + (int)((val - 1500) * 0.2),
                              PAN_MIN, PAN_MAX);
      break;
    case 'L': digitalWrite(LASER_PIN, val ? HIGH : LOW); break;
    case 'J': manualMode = true;  break;
    case 'M': manualMode = false; break;
    case 'H': case 'R': case 'B': case 'C': break;   // no-ops in no-home build
    case 'A':
      Serial.print('A'); Serial.print(tiltCur);
      Serial.print(',');
      Serial.print(panCur);
      Serial.print(',');
      Serial.print(manualMode ? "MAN" : "AUTO");
      Serial.print('\n');
      break;
  }
}
