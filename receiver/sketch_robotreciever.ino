/*
  ROBOT ESP32 (RECEIVER) — FULL COMBINED CODE
  - ESP-NOW receive (IDF v5+ callback)
  - Mode 0 = DRIVE (mecanum: pitch=forward/back, roll=strafe)
  - Mode 1 = ARM (3DOF: pitch->shoulder, roll->elbow, flex->gripper)
  - Arm moves SLOW and HOLDS when glove returns to center (no snap-back)
  - Motors STOP in Arm mode

  IMPORTANT:
  - STBY on BOTH TB6612 drivers must be tied to 3.3V
  - Servo power is from buck OUT (6V) to PCA green terminal V+/GND
  - PCA logic: VCC=3.3V, GND=GND, SDA=21, SCL=22
*/

#include <WiFi.h>
#include <esp_now.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

// ===================== PACKET (must match glove) =====================
typedef struct struct_message {
  float x_tilt;     // roll (L/R)
  float y_tilt;     // pitch (F/B)
  int flex_value;   // analog
  int mode_state;   // 0=drive, 1=arm
} struct_message;

struct_message incoming;
volatile bool gotPacket = false;
unsigned long lastPacketMs = 0;

void onDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len == sizeof(struct_message)) {
    memcpy(&incoming, data, sizeof(incoming));
    gotPacket = true;
    lastPacketMs = millis();
  }
}

// ===================== USER TUNING =====================
const float DEADBAND_ARM   = 25.0;  // arm only moves when tilt >= 20 deg
const float DEADBAND_DRIVE = 10.0;  // drive is easier: moves when tilt >= 10 deg

const int   MAX_PWM = 200;          // drive speed cap (0-255). raise later if  want
const int   FLEX_GRIP_THRESHOLD = 700; // flex < 1000 = close, else open

bool INVERT_STRAFE   = false; // if strafe goes wrong direction, set true
bool INVERT_SHOULDER = false; // if shoulder direction feels backwards, set true
bool INVERT_ELBOW    = true; // if elbow direction feels backwards, set true

// ===================== PCA9685 (ARM) =====================
Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);
const int I2C_SDA = 21;
const int I2C_SCL = 22;

// Channels (ignore base CH0)
const uint8_t CH_SHOULDER = 1;
const uint8_t CH_ELBOW    = 2;
const uint8_t CH_GRIPPER  = 3;

// Pulse range (counts)
const int SERVO_MIN = 120;
const int SERVO_MAX = 600;

int angleToCount(int angle) {
  angle = constrain(angle, 0, 180);
  return map(angle, 0, 180, SERVO_MIN, SERVO_MAX);
}
void setServo(uint8_t ch, int angle) {
  pwm.setPWM(ch, 0, angleToCount(angle));
}

// Your limits/defaults (shoulder max = 178)
int shMin = 118, shMax = 178, shHome = 118;
int elMin = 75,  elMax = 170, elHome = 75;
int grMin = 30,  grMax = 110, grHome = 100;

// Current angles (float for smooth stepping)
float shAng = shHome;
float elAng = elHome;
float grAng = grHome;

void armHomeInstant() {
  shAng = shHome;
  elAng = elHome;
  grAng = grHome;
  setServo(CH_SHOULDER, (int)shAng);
  setServo(CH_ELBOW,    (int)elAng);
  setServo(CH_GRIPPER,  (int)grAng);
}

// Map helper: tilt degrees -> angle range (with deadband handling outside)
int mapTiltToAngle(float tiltDeg, int outMin, int outMax, bool invert) {
  float t = constrain(tiltDeg, -45.0f, 45.0f);
  int ang = (int)map((int)t, -45, 45, outMin, outMax);
  ang = constrain(ang, outMin, outMax);
  if (invert) ang = outMax - (ang - outMin);
  return ang;
}

// Gripper: threshold logic
int gripperFromFlex(int flex) {
  return (flex < FLEX_GRIP_THRESHOLD) ? grMin : grMax;
}

// ARM MODE UPDATE:
// - pitch controls shoulder (forward = shoulder up per your mapping)
// - roll controls elbow (right = elbow down per your mapping)
// - if near center, HOLD current angles (no snap-back)
void armModeUpdate(float roll, float pitch, int flex) {
  bool pitchActive = fabs(pitch) >= DEADBAND_ARM;
  bool rollActive  = fabs(roll)  >= DEADBAND_ARM;

  int targetSh = (int)shAng;
  int targetEl = (int)elAng;

  if (pitchActive) {
    targetSh = mapTiltToAngle(pitch, shMin, shMax, INVERT_SHOULDER);
  }
  if (rollActive) {
    targetEl = mapTiltToAngle(roll, elMin, elMax, INVERT_ELBOW);
  }

  int targetGr = gripperFromFlex(flex);

  // SLOW SPEED LIMIT (make smaller to go slower)
  const float MAX_STEP_DEG = 0.3f;   // try 0.3; use 0.2 if you want even slower

  auto stepToward = [&](float current, int target) {
    float diff = target - current;
    if (diff >  MAX_STEP_DEG) diff =  MAX_STEP_DEG;
    if (diff < -MAX_STEP_DEG) diff = -MAX_STEP_DEG;
    return current + diff;
  };

  shAng = stepToward(shAng, targetSh);
  elAng = stepToward(elAng, targetEl);
  grAng = stepToward(grAng, targetGr);

  shAng = constrain(shAng, (float)shMin, (float)shMax);
  elAng = constrain(elAng, (float)elMin, (float)elMax);
  grAng = constrain(grAng, (float)grMin, (float)grMax);

  setServo(CH_SHOULDER, (int)shAng);
  setServo(CH_ELBOW,    (int)elAng);
  setServo(CH_GRIPPER,  (int)grAng);
}

// ===================== MOTORS (2x TB6612) =====================
// Safe pin map (no GPIO12). STBY tied to 3.3V.
const int FL_IN1 = 4;
const int FL_IN2 = 14;
const int FL_PWM = 13;

const int FR_IN1 = 26;
const int FR_IN2 = 27;
const int FR_PWM = 25;

const int BL_IN1 = 18;
const int BL_IN2 = 19;
const int BL_PWM = 23;

const int BR_IN1 = 16;
const int BR_IN2 = 17;
const int BR_PWM = 32;

void setMotor(int in1, int in2, int pwmPin, int pwm, bool forward) {
  pwm = constrain(pwm, 0, 255);
  digitalWrite(in1, forward ? HIGH : LOW);
  digitalWrite(in2, forward ? LOW  : HIGH);
  analogWrite(pwmPin, pwm);
}

void stopMotors() {
  analogWrite(FL_PWM, 0);
  analogWrite(FR_PWM, 0);
  analogWrite(BL_PWM, 0);
  analogWrite(BR_PWM, 0);
}

// DRIVE MODE UPDATE (mecanum: pitch=forward/back, roll=strafe)
void driveModeUpdate(float roll, float pitch) {
  float p = (fabs(pitch) < DEADBAND_DRIVE) ? 0.0f : pitch;
  float r = (fabs(roll)  < DEADBAND_DRIVE) ? 0.0f : roll;

  // Normalize to -1..+1 using 45 degrees as "full"
  float vx = constrain(p / 45.0f, -1.0f, 1.0f);
  float vy = constrain(r / 45.0f, -1.0f, 1.0f);
  if (INVERT_STRAFE) vy = -vy;

  // Typical mecanum (no rotation term)
  float fl = vx - vy;
  float fr = vx + vy;
  float bl = vx + vy;
  float br = vx - vy;

  // Normalize if needed
  float m = max(max(fabs(fl), fabs(fr)), max(fabs(bl), fabs(br)));
  if (m > 1.0f) { fl/=m; fr/=m; bl/=m; br/=m; }

  int pwmFL = (int)(fabs(fl) * MAX_PWM);
  int pwmFR = (int)(fabs(fr) * MAX_PWM);
  int pwmBL = (int)(fabs(bl) * MAX_PWM);
  int pwmBR = (int)(fabs(br) * MAX_PWM);

  setMotor(FL_IN1, FL_IN2, FL_PWM, pwmFL, fl >= 0);
  setMotor(FR_IN1, FR_IN2, FR_PWM, pwmFR, fr >= 0);
  setMotor(BL_IN1, BL_IN2, BL_PWM, pwmBL, bl >= 0);
  setMotor(BR_IN1, BR_IN2, BR_PWM, pwmBR, br >= 0);
}

// ===================== SETUP / LOOP =====================
int lastMode = 0;

void setup() {
  Serial.begin(115200);
  delay(300);

  // Motor pins
  pinMode(FL_IN1, OUTPUT); pinMode(FL_IN2, OUTPUT); pinMode(FL_PWM, OUTPUT);
  pinMode(FR_IN1, OUTPUT); pinMode(FR_IN2, OUTPUT); pinMode(FR_PWM, OUTPUT);
  pinMode(BL_IN1, OUTPUT); pinMode(BL_IN2, OUTPUT); pinMode(BL_PWM, OUTPUT);
  pinMode(BR_IN1, OUTPUT); pinMode(BR_IN2, OUTPUT); pinMode(BR_PWM, OUTPUT);
  stopMotors();

  // PCA9685
  Wire.begin(I2C_SDA, I2C_SCL);
  pwm.begin();
  pwm.setPWMFreq(50);
  delay(200);
  armHomeInstant();

  // ESP-NOW
  WiFi.mode(WIFI_STA);
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    while (true) {}
  }
  esp_now_register_recv_cb(onDataRecv);

  Serial.println("Robot receiver ready.");
}

void loop() {
  // Fail-safe: stop motors if glove stops sending
  if (millis() - lastPacketMs > 500) {
    stopMotors();
  }

  if (!gotPacket) return;
  gotPacket = false;

  //  debug 
 // Serial.print("mode="); Serial.print(incoming.mode_state);
  // Serial.print(" roll="); Serial.print(incoming.x_tilt, 1);
  // Serial.print(" pitch="); Serial.print(incoming.y_tilt, 1);
   //Serial.print(" flex="); Serial.println(incoming.flex_value);

  // On mode change, do something safe
  if (incoming.mode_state != lastMode) {
    if (incoming.mode_state == 1) {
      // entering ARM mode: stop motors and go to safe home instantly
      stopMotors();
      armHomeInstant();
    } else {
      // entering DRIVE mode: stop motors briefly (prevents twitch)
      stopMotors();
    }
    lastMode = incoming.mode_state;
  }

  if (incoming.mode_state == 0) {
    // DRIVE
    driveModeUpdate(-incoming.y_tilt, -incoming.x_tilt);
  } else {
    // ARM
    stopMotors();
    armModeUpdate(-incoming.x_tilt, -incoming.y_tilt, incoming.flex_value);
  }
}
