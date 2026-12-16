// =========================================================================
// Furuta pendulum - rig identification sketch (ESP32, Arduino core)
//
// Uses exactly the same pins as hardware/Furuta_Pendulum_Control*.slx:
//   Motor driver : PWM (duty) = GPIO 23, IN1 = GPIO 22 (high for V > 0),
//                  IN2 = GPIO 21 (high for V < 0), duty = |V| * 255 / V_MAX
//   Arm encoder  : A = GPIO 19, B = GPIO 18   (224 PPR, 4x -> 896 counts/rev)
//   Pend encoder : A = GPIO 16, B = GPIO 17   (600 PPR, 4x -> 2400 counts/rev)
//
// Open the Serial Monitor at 115200 baud and send one letter:
//   d : motor dead-zone test (open-loop PWM ramps through the real driver)
//   f : pendulum free-decay log (motor off), for analysis/fit_free_decay.m
//   z : print the current angles (sign checks)
//
// Power up with the pendulum hanging still: angles are zeroed at power-up.
// Keep a hand on the motor supply switch while the dead-zone test runs.
// =========================================================================

// ---- pins (match the Simulink HIL model) ----
#define PIN_PWM     23
#define PIN_IN1     22
#define PIN_IN2     21
#define MOTOR_ENC_A 19
#define MOTOR_ENC_B 18
#define PEND_ENC_A  16
#define PEND_ENC_B  17

// ---- settings ----
const float V_MAX        = 10.8;  // same as V_max in furuta_params_analysis_final.m
const int   PWM_FREQ_HZ  = 490;   // same as the Simulink PWM block
const int   STEP_MS      = 200;   // time per PWM step during a ramp
const int   MOVE_COUNTS  = 2;     // arm "has moved" threshold (2 counts = 0.8 deg)
const int   MAX_DUTY     = 120;   // abort a ramp above this (about 5.1 V)
const long  TRAVEL_LIMIT = 299;   // stop a run after 120 deg of arm travel (counts)
const int   N_PER_DIR    = 5;     // runs per direction
const unsigned long DECAY_MS = 35000;  // free-decay log length
const unsigned long LOG_US   = 5000;   // free-decay sample period (5 ms, like the HIL model)

const float CNT_ARM  = 4.0 * 224.0;
const float CNT_PEND = 4.0 * 600.0;

volatile long motorCount = 0, pendCount = 0;
volatile uint8_t lastMotorState = 0, lastPendState = 0;
const int8_t quadTable[16] = { 0,-1, 1, 0,  1, 0, 0,-1, -1, 0, 0, 1,  0, 1,-1, 0 };

void IRAM_ATTR isrMotor() {
  uint8_t s = (digitalRead(MOTOR_ENC_A) << 1) | digitalRead(MOTOR_ENC_B);
  motorCount += quadTable[(lastMotorState << 2) | s];
  lastMotorState = s;
}
void IRAM_ATTR isrPend() {
  uint8_t s = (digitalRead(PEND_ENC_A) << 1) | digitalRead(PEND_ENC_B);
  pendCount += quadTable[(lastPendState << 2) | s];
  lastPendState = s;
}

long armCnt()  { return motorCount; }   // 32-bit reads are atomic on the ESP32
long pendCnt() { return pendCount; }

// dir = +1 / -1 / 0, duty 0..255
void motor(int dir, int duty) {
  if (dir == 0 || duty <= 0) {
    analogWrite(PIN_PWM, 0);
    digitalWrite(PIN_IN1, LOW);
    digitalWrite(PIN_IN2, LOW);
    return;
  }
  digitalWrite(PIN_IN1, dir > 0 ? HIGH : LOW);
  digitalWrite(PIN_IN2, dir < 0 ? HIGH : LOW);
  analogWrite(PIN_PWM, constrain(duty, 0, 255));
}

float dutyToVolt(int d) { return d * V_MAX / 255.0; }

bool stopRequested() {
  if (Serial.available()) { while (Serial.available()) Serial.read(); return true; }
  return false;
}

// One ramp up then down in one direction.
// breakaway = first duty at which the arm moved; keepMoving = lowest duty at which it still moved.
// Returns false if aborted.
bool deadZoneRun(int dir, int &breakaway, int &keepMoving, long &moved) {
  long start = armCnt();
  breakaway = -1; keepMoving = -1;
  int d = 0;
  for (d = 1; d <= MAX_DUTY; d++) {
    motor(dir, d);
    delay(STEP_MS);
    if (labs(armCnt() - start) >= MOVE_COUNTS) { breakaway = d; break; }
    if (stopRequested()) { motor(0, 0); return false; }
  }
  if (breakaway < 0) { motor(0, 0); return false; }

  keepMoving = breakaway;
  for (d = breakaway; d >= 0; d--) {
    long before = armCnt();
    motor(dir, d);
    delay(STEP_MS);
    long step = labs(armCnt() - before);
    if (labs(armCnt() - start) > TRAVEL_LIMIT) break;   // keepMoving stays an upper bound
    if (step < 1) break;                                 // stopped at this duty
    keepMoving = d;
    if (stopRequested()) break;
  }
  motor(0, 0);
  moved = armCnt() - start;
  return true;
}

void deadZoneTest() {
  Serial.println();
  Serial.println("=== Motor dead-zone test ===");
  Serial.println("Pendulum mounted, arm free to turn about +/-120 deg. Send any key to abort.");
  for (int i = 3; i > 0; i--) { Serial.print("Starting in "); Serial.println(i); delay(1000); }

  float sumB[2] = {0, 0}, sumK[2] = {0, 0};
  int n[2] = {0, 0};
  bool signWarned = false;

  for (int r = 0; r < 2 * N_PER_DIR; r++) {
    int dir = (r % 2 == 0) ? +1 : -1;
    int b, k; long moved = 0;
    if (!deadZoneRun(dir, b, k, moved)) {
      Serial.println("Run aborted (key pressed, or no motion up to MAX_DUTY).");
      motor(0, 0);
      return;
    }
    int idx = dir > 0 ? 0 : 1;
    sumB[idx] += dutyToVolt(b); sumK[idx] += dutyToVolt(k); n[idx]++;
    Serial.printf("run %2d  dir %+d  breakaway %3d (%.2f V)  keep-moving %3d (%.2f V)  arm moved %+.1f deg\n",
                  r + 1, dir, b, dutyToVolt(b), k, dutyToVolt(k), moved * 360.0 / CNT_ARM);
    if (!signWarned && dir > 0 && moved < 0) {
      Serial.println("  WARNING: positive voltage DECREASED theta0. Swap the motor wires (or the arm encoder pins) before closed loop.");
      signWarned = true;
    }
    delay(1000);
  }

  float bP = sumB[0] / n[0], kP = sumK[0] / n[0], bN = sumB[1] / n[1], kN = sumK[1] / n[1];
  Serial.println();
  Serial.printf("Positive: breakaway %.2f V, keep-moving %.2f V\n", bP, kP);
  Serial.printf("Negative: breakaway %.2f V, keep-moving %.2f V\n", bN, kN);
  float kAvg = (kP + kN) / 2, bAvg = (bP + bN) / 2;
  Serial.printf("Average : breakaway %.2f V, keep-moving %.2f V\n", bAvg, kAvg);
  float vdz = min(kAvg, 0.75f * bAvg);
  Serial.printf("==> Suggested V_dz = %.2f V (the smaller of keep-moving %.2f V and 0.75 x breakaway %.2f V)\n",
                vdz, kAvg, 0.75 * bAvg);
  if (fabs(kP - kN) > 0.3)
    Serial.println("Note: the two directions differ by more than 0.3 V (driver or gearbox asymmetry).");
  Serial.println("Write V_dz in section 8 of params/furuta_params_analysis_final.m. Repeat at 2-3 arm positions.");
}

void freeDecayLog() {
  motor(0, 0);
  Serial.println();
  Serial.println("=== Free decay (motor off) ===");
  Serial.println("Lift the pendulum about 30 deg from hanging and hold it still. Release on GO.");
  for (int i = 5; i > 0; i--) { Serial.print(i); Serial.println("..."); delay(1000); }
  Serial.println("GO");
  Serial.println("DATA_BEGIN");
  Serial.println("t_ms,pend_counts,arm_counts");
  unsigned long t0 = micros(), next = t0;
  while (micros() - t0 < DECAY_MS * 1000UL) {
    if ((long)(micros() - next) >= 0) {
      next += LOG_US;
      Serial.printf("%lu,%ld,%ld\n", (micros() - t0) / 1000UL, pendCnt(), armCnt());
    }
  }
  Serial.println("DATA_END");
}

void printAngles() {
  Serial.printf("theta0 (arm) %+.2f deg (%ld counts) | theta1 from hanging %+.2f deg (%ld counts)\n",
                armCnt() * 360.0 / CNT_ARM, armCnt(), pendCnt() * 360.0 / CNT_PEND, pendCnt());
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_PWM, OUTPUT);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  analogWriteFrequency(PIN_PWM, PWM_FREQ_HZ);
#else
  analogWriteFrequency(PWM_FREQ_HZ);
#endif
  analogWriteResolution(8);
  motor(0, 0);

  pinMode(MOTOR_ENC_A, INPUT_PULLUP);
  pinMode(MOTOR_ENC_B, INPUT_PULLUP);
  pinMode(PEND_ENC_A,  INPUT_PULLUP);
  pinMode(PEND_ENC_B,  INPUT_PULLUP);
  lastMotorState = (digitalRead(MOTOR_ENC_A) << 1) | digitalRead(MOTOR_ENC_B);
  lastPendState  = (digitalRead(PEND_ENC_A)  << 1) | digitalRead(PEND_ENC_B);
  attachInterrupt(digitalPinToInterrupt(MOTOR_ENC_A), isrMotor, CHANGE);
  attachInterrupt(digitalPinToInterrupt(MOTOR_ENC_B), isrMotor, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PEND_ENC_A),  isrPend,  CHANGE);
  attachInterrupt(digitalPinToInterrupt(PEND_ENC_B),  isrPend,  CHANGE);

  delay(500);
  Serial.println("Rig identification ready. Send: d = dead-zone test, f = free decay, z = angles");
}

void loop() {
  if (!Serial.available()) return;
  char c = Serial.read();
  while (Serial.available()) Serial.read();
  switch (c) {
    case 'd': case 'D': deadZoneTest(); break;
    case 'f': case 'F': freeDecayLog(); break;
    case 'z': case 'Z': printAngles(); break;
    default: break;
  }
  Serial.println("Send: d = dead-zone test, f = free decay, z = angles");
}
