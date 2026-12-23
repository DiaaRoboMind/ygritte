// EEZYbotARM - angle control with collision protection
//   b 20    base angle            (deg, 0 = straight)
//   s 30    lower arm lean        (deg, 0 = vertical, + = forward)
//   e -10   upper arm elevation   (deg, 0 = level,    + = up)
//   g 1500  gripper               (raw servo number, 1000..2000)
//   m b s e  move the three joints together, e.g.  m 10 20 -15
//   h = home (0 0 0),  ? = show,  x = STOP / release
// Before the first command, hold the arm in the home pose (0 0 0).
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm(0x40);

const int CH_B = 15, CH_S = 12, CH_E = 4, CH_G = 3;
const float US_PER_DEG = 11.0;
const float ZERO_B = 1500, ZERO_S = 1040, ZERO_E = 1500;   // servo numbers at 0 deg
const float STEP = 0.3;                         // deg per 10 ms

float cur[3] = {0, 0, 0};                       // base, s, e
int   grip = 1500;
bool  on = false;

// true if the arm parts do not touch each other or the table
bool isSafe(float b, float s, float e) {
  if (b < -45 || b > 45) return false;
  if (s < -10 || s > 55) return false;
  if (e < -70 || e > 34) return false;
  if (e < -44 - s) return false;                // upper arm folds onto lower arm
  if (e > 54 - s) return false;                 // arm stretched too far
  float wrist = 70 + 80 * cos(radians(s)) + 80 * sin(radians(e));   // mm above table
  return wrist > 40;
}

void writeArm() {
  pwm.writeMicroseconds(CH_B, ZERO_B + US_PER_DEG * cur[0]);
  pwm.writeMicroseconds(CH_S, ZERO_S + US_PER_DEG * cur[1]);
  pwm.writeMicroseconds(CH_E, ZERO_E + US_PER_DEG * cur[2]);
}

void show(const char* tag) {
  Serial.print(tag);
  for (int i = 0; i < 3; i++) { Serial.print(' '); Serial.print(cur[i], 1); }
  Serial.println();
}

void allOff() {
  for (int i = 0; i < 16; i++) pwm.setPWM(i, 0, 4096);
  on = false;
  Serial.println("OFF");
}

void moveTo(float b, float s, float e) {
  float goal[3] = {b, s, e}, start[3], big = 0;
  for (int i = 0; i < 3; i++) { start[i] = cur[i]; big = max(big, fabs(goal[i] - cur[i])); }
  int n = max(1, (int)ceil(big / STEP));

  for (int k = 0; k <= n; k++) {                // check the whole path first
    float t = (float)k / n;
    if (!isSafe(start[0] + t * (goal[0] - start[0]),
                start[1] + t * (goal[1] - start[1]),
                start[2] + t * (goal[2] - start[2]))) {
      show("REFUSED, still at");
      return;
    }
  }
  if (!on) { writeArm(); on = true; delay(500); }
  for (int k = 1; k <= n; k++) {
    if (Serial.peek() == 'x') { Serial.read(); allOff(); return; }
    float t = (float)k / n;
    for (int i = 0; i < 3; i++) cur[i] = start[i] + t * (goal[i] - start[i]);
    writeArm();
    delay(10);
  }
  show("OK");
}

void setup() {
  Serial.begin(9600);
  Serial.setTimeout(100);
  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(50);
  allOff();
  Serial.println("READY");
}

void loop() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;
  char c = line[0];
  String rest = line.substring(1);
  rest.trim();
  bool num = rest.length() > 0;
  float v = rest.toFloat();

  if (c == 'x') allOff();
  else if (c == '?') show(on ? "ON" : "OFF");
  else if (c == 'h') moveTo(0, 0, 0);
  else if (c == 'b' && num) moveTo(v, cur[1], cur[2]);
  else if (c == 's' && num) moveTo(cur[0], v, cur[2]);
  else if (c == 'e' && num) moveTo(cur[0], cur[1], v);
  else if (c == 'g' && num) {
    grip = constrain((int)v, 1000, 2000);
    pwm.writeMicroseconds(CH_G, grip);
    Serial.print("OK g "); Serial.println(grip);
  }
  else if (c == 'm' && num) {
    int p1 = rest.indexOf(' ');
    int p2 = rest.indexOf(' ', p1 + 1);
    if (p1 < 0 || p2 < 0) { Serial.println("ERROR use: m 10 20 -15"); return; }
    moveTo(rest.substring(0, p1).toFloat(), rest.substring(p1 + 1, p2).toFloat(), rest.substring(p2 + 1).toFloat());
  }
  else Serial.println("ERROR");
}
