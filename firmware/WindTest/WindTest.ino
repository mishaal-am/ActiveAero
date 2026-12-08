/*
  WindTest.ino  -  measure drag of the airbrake, stowed vs deployed
  Hardware: Arduino Nano, HX711 (DT D4, SCK D5) + 1-5 kg bar load cell,
            MG996R servo on D9 (6 V rail), table fan.
  Library:  "HX711 Arduino Library" by Bogdan Necula (Library Manager)

  Mount the rig so airflow pushes along the load cell's sensing direction
  (rig bolted to the free end of the bar, other end clamped to the table).

  Serial 115200 commands:
    t  - tare (fan OFF, flap stowed)
    c  - calibrate: put a known weight on the cell when asked
    s  - start test: CYCLES x (stowed STEP_MS, deployed STEP_MS), fan ON
    x  - stop
  Output CSV: t_ms,flap_deg,force_g   -> python analyze.py wind run.csv
*/
#include <HX711.h>
#include <Servo.h>

const uint8_t DT_PIN = 4, SCK_PIN = 5, SERVO_PIN = 9;

// Same servo calibration as ActiveAero.ino
const int   SERVO_STOW = 20;
const int   SERVO_DIR  = 1;
const float FLAP_DEPLOYED = 60.0;
const float FLAP_PTS[]  = {0, 10, 20, 30, 40, 50, 60};
const float SERVO_PTS[] = {0, 11, 22, 34, 45, 57, 69};
const uint8_t N_PTS = 7;

const uint8_t  CYCLES  = 5;
const uint32_t STEP_MS = 8000;    // time in each position
const float    KNOWN_WEIGHT_G = 100.0;

float calFactor = 420.0;          // replace with the value printed by 'c'

HX711 scale;
Servo flapServo;
float flapCmd = 0;
bool running = false;
uint32_t tStart = 0;

float servoForFlap(float flap) {
  flap = constrain(flap, 0, FLAP_PTS[N_PTS - 1]);
  for (uint8_t i = 1; i < N_PTS; i++)
    if (flap <= FLAP_PTS[i]) {
      float f = (flap - FLAP_PTS[i - 1]) / (FLAP_PTS[i] - FLAP_PTS[i - 1]);
      return SERVO_PTS[i - 1] + f * (SERVO_PTS[i] - SERVO_PTS[i - 1]);
    }
  return SERVO_PTS[N_PTS - 1];
}

void setFlap(float flap) {
  flapCmd = flap;
  flapServo.write(constrain(SERVO_STOW + SERVO_DIR * (int)(servoForFlap(flap) + 0.5), 0, 180));
}

void waitForEnter() {
  while (Serial.available()) Serial.read();
  while (!Serial.available()) delay(10);
  while (Serial.available()) Serial.read();
}

void calibrate() {
  Serial.println(F("# Remove all load, press Enter"));
  waitForEnter();
  scale.set_scale();
  scale.tare(20);
  Serial.print(F("# Place "));
  Serial.print(KNOWN_WEIGHT_G, 0);
  Serial.println(F(" g on the cell (in the drag direction), press Enter"));
  waitForEnter();
  float reading = scale.get_units(20);
  calFactor = reading / KNOWN_WEIGHT_G;
  scale.set_scale(calFactor);
  Serial.print(F("# calFactor = "));
  Serial.print(calFactor, 2);
  Serial.println(F("  <- copy this into the sketch"));
}

void setup() {
  Serial.begin(115200);
  flapServo.attach(SERVO_PIN);
  setFlap(0);
  scale.begin(DT_PIN, SCK_PIN);
  scale.set_scale(calFactor);
  delay(500);
  scale.tare(20);
  Serial.println(F("# WindTest ready: t=tare c=calibrate s=start x=stop"));
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 't') { scale.tare(20); Serial.println(F("# tared")); }
    else if (c == 'c') calibrate();
    else if (c == 's') {
      running = true;
      tStart = millis();
      setFlap(0);
      Serial.println(F("t_ms,flap_deg,force_g"));
    }
    else if (c == 'x') { running = false; setFlap(0); Serial.println(F("# stopped")); }
  }

  if (!running) return;

  uint32_t t = millis() - tStart;
  uint32_t step = t / STEP_MS;
  if (step >= 2UL * CYCLES) {
    running = false;
    setFlap(0);
    Serial.println(F("# done"));
    return;
  }
  float want = (step % 2) ? FLAP_DEPLOYED : 0;
  if (want != flapCmd) setFlap(want);

  if (scale.is_ready()) {
    Serial.print(t);
    Serial.print(',');
    Serial.print(flapCmd, 1);
    Serial.print(',');
    Serial.println(scale.get_units(1), 2);
  }
}
