/*
  ActiveAero.ino  -  accelerometer-triggered airbrake
  Hardware: Arduino Uno/Nano, MPU6050 (I2C: A4 SDA, A5 SCL), MG996R servo on D9,
            push-button D2 -> GND, external 5-6 V supply for the servo (common GND!)

  Button:  short press  = manual toggle (stow / deploy), switches to MANUAL mode
           long press   = back to AUTO mode (accelerometer trigger)

  Serial (115200): CSV log at 100 Hz + "#" event lines. Feed it to analyze.py.
*/
#include <Wire.h>
#include <Servo.h>

// ---------------- Pins ----------------
const uint8_t SERVO_PIN = 9;
const uint8_t BTN_PIN   = 2;
const uint8_t LED_PIN   = 13;

// ---------------- Mounting ----------------
// MPU6050 axis that points in the direction of travel (0 = X, 1 = Y, 2 = Z)
// and its sign. Braking then reads as POSITIVE deceleration.
const uint8_t FWD_AXIS = 0;
const int8_t  FWD_SIGN = 1;

// ---------------- Servo / linkage ----------------
const int   SERVO_STOW = 20;    // servo angle that holds the flap flat: TRIM THIS on the real build
const int   SERVO_DIR  = 1;     // flip to -1 if the flap moves the wrong way
const float FLAP_DEPLOYED = 60.0;
// Flap angle -> servo rotation from stowed (from the Fusion linkage study)
const float FLAP_PTS[]  = {0, 10, 20, 30, 40, 50, 60};
const float SERVO_PTS[] = {0, 11, 22, 34, 45, 57, 69};
const uint8_t N_PTS = sizeof(FLAP_PTS) / sizeof(FLAP_PTS[0]);

// ---------------- Trigger tuning ----------------
const float    DEPLOY_G        = 0.35;  // filtered deceleration that deploys the brake (g)
const float    RETRACT_G       = 0.10;  // below this the brake may retract (hysteresis)
const uint16_t DEPLOY_HOLD_MS  = 100;   // decel must stay above DEPLOY_G this long
const uint16_t RETRACT_HOLD_MS = 500;   // and below RETRACT_G this long to retract
const uint16_t MIN_DEPLOYED_MS = 800;   // never retract sooner than this
const float    ALPHA           = 0.20;  // low-pass filter: higher = faster but noisier
const uint16_t LOOP_MS         = 5;     // 200 Hz control loop
const uint8_t  LOG_EVERY       = 2;     // log every 2nd loop = 100 Hz

// ---------------- MPU6050 ----------------
const uint8_t MPU = 0x68;
const float   LSB_PER_G = 8192.0;       // +-4 g range

Servo flapServo;
enum State : uint8_t { STOWED, ARMING, DEPLOYED, RETRACTING };
enum Mode  : uint8_t { AUTO, MANUAL };
State state = STOWED;
Mode  mode  = AUTO;

float bias = 0;           // gravity / mounting offset on the forward axis
float aFilt = 0;
float flapCmd = 0;
uint32_t tArm = 0, tDeployed = 0, tRetractStart = 0, tFirstRawCross = 0;
uint8_t logCount = 0;
bool manualDeployed = false;

// ---------- helpers ----------
void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

bool readAccel(float g[3]) {
  Wire.beginTransmission(MPU);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU, (uint8_t)6) != 6) return false;
  for (uint8_t i = 0; i < 3; i++) {
    int16_t raw = (Wire.read() << 8) | Wire.read();
    g[i] = raw / LSB_PER_G;
  }
  return true;
}

float servoForFlap(float flap) {
  flap = constrain(flap, 0, FLAP_PTS[N_PTS - 1]);
  for (uint8_t i = 1; i < N_PTS; i++) {
    if (flap <= FLAP_PTS[i]) {
      float f = (flap - FLAP_PTS[i - 1]) / (FLAP_PTS[i] - FLAP_PTS[i - 1]);
      return SERVO_PTS[i - 1] + f * (SERVO_PTS[i] - SERVO_PTS[i - 1]);
    }
  }
  return SERVO_PTS[N_PTS - 1];
}

void setFlap(float flap) {
  flapCmd = flap;
  int s = SERVO_STOW + SERVO_DIR * (int)(servoForFlap(flap) + 0.5);
  flapServo.write(constrain(s, 0, 180));
  digitalWrite(LED_PIN, flap > 0 ? HIGH : LOW);
}

void event(const char *name, long value) {
  Serial.print(F("#EVENT,"));
  Serial.print(millis());
  Serial.print(',');
  Serial.print(name);
  Serial.print(',');
  Serial.println(value);
}

void calibrate() {
  Serial.println(F("# Calibrating - keep still..."));
  float sum = 0, g[3];
  uint16_t n = 0;
  for (uint16_t i = 0; i < 500; i++) {
    if (readAccel(g)) { sum += FWD_SIGN * g[FWD_AXIS]; n++; }
    delay(2);
  }
  bias = n ? sum / n : 0;
  Serial.print(F("# Bias (g): "));
  Serial.println(bias, 4);
}

// Button: returns 1 = short press, 2 = long press, 0 = nothing
uint8_t readButton() {
  static bool last = HIGH;
  static uint32_t tDown = 0;
  bool now = digitalRead(BTN_PIN);
  uint8_t r = 0;
  if (last == HIGH && now == LOW) tDown = millis();
  if (last == LOW && now == HIGH) {
    uint32_t held = millis() - tDown;
    if (held > 1000) r = 2;
    else if (held > 30) r = 1;
  }
  last = now;
  return r;
}

// ---------- setup ----------
void setup() {
  Serial.begin(115200);
  pinMode(BTN_PIN, INPUT_PULLUP);
  pinMode(LED_PIN, OUTPUT);
  Wire.begin();
  Wire.setClock(400000);
  mpuWrite(0x6B, 0x00);   // wake up
  mpuWrite(0x1C, 0x08);   // accel +-4 g
  mpuWrite(0x1A, 0x03);   // on-chip low-pass ~44 Hz
  flapServo.attach(SERVO_PIN);
  setFlap(0);
  delay(500);
  calibrate();
  Serial.println(F("t_ms,a_raw_g,a_filt_g,state,mode,flap_deg"));
}

// ---------- loop ----------
void loop() {
  static uint32_t tNext = 0;
  uint32_t now = millis();
  if ((int32_t)(now - tNext) < 0) return;
  tNext = now + LOOP_MS;

  float g[3];
  if (!readAccel(g)) { event("imu_error", 0); return; }
  float aRaw = FWD_SIGN * g[FWD_AXIS] - bias;   // + = deceleration
  aFilt += ALPHA * (aRaw - aFilt);

  // Button
  uint8_t b = readButton();
  if (b == 1) {
    mode = MANUAL;
    manualDeployed = !manualDeployed;
    setFlap(manualDeployed ? FLAP_DEPLOYED : 0);
    event(manualDeployed ? "manual_deploy" : "manual_stow", 0);
  } else if (b == 2) {
    mode = AUTO;
    manualDeployed = false;
    state = STOWED;
    setFlap(0);
    event("auto_mode", 0);
  }

  // Automatic trigger
  if (mode == AUTO) {
    if (state == STOWED && aRaw > DEPLOY_G && tFirstRawCross == 0) tFirstRawCross = now;
    if (state == STOWED && aRaw < DEPLOY_G && aFilt < DEPLOY_G) tFirstRawCross = 0;

    switch (state) {
      case STOWED:
        if (aFilt > DEPLOY_G) { state = ARMING; tArm = now; }
        break;
      case ARMING:
        if (aFilt < DEPLOY_G) { state = STOWED; event("rejected_spike", now - tArm); }
        else if (now - tArm >= DEPLOY_HOLD_MS) {
          state = DEPLOYED;
          tDeployed = now;
          setFlap(FLAP_DEPLOYED);
          event("deploy_latency_ms", tFirstRawCross ? (long)(now - tFirstRawCross) : -1);
          tFirstRawCross = 0;
        }
        break;
      case DEPLOYED:
        if (aFilt < RETRACT_G && now - tDeployed >= MIN_DEPLOYED_MS) {
          state = RETRACTING;
          tRetractStart = now;
        }
        break;
      case RETRACTING:
        if (aFilt > RETRACT_G) state = DEPLOYED;
        else if (now - tRetractStart >= RETRACT_HOLD_MS) {
          state = STOWED;
          setFlap(0);
          event("retract", now - tDeployed);
        }
        break;
    }
  }

  // Log
  if (++logCount >= LOG_EVERY) {
    logCount = 0;
    Serial.print(now);            Serial.print(',');
    Serial.print(aRaw, 3);        Serial.print(',');
    Serial.print(aFilt, 3);       Serial.print(',');
    Serial.print((uint8_t)state); Serial.print(',');
    Serial.print((uint8_t)mode);  Serial.print(',');
    Serial.println(flapCmd, 1);
  }
}
