// =========================================================================
// ESP32 Dual Quadrature Encoder Test (4x Decoding) - Right-Side Pinout
// Motor Encoder (theta0):    Ch A = GPIO 19, Ch B = GPIO 18  (224 PPR)
// Pendulum Encoder (theta1): Ch A = GPIO 16 (RX2), Ch B = GPIO 17 (TX2) (600 PPR; matches HIL model)
// =========================================================================

#define MOTOR_ENC_A 19
#define MOTOR_ENC_B 18
#define PEND_ENC_A  16   // RX2 (matches hardware/Furuta_Pendulum_Control*.slx and rig_identification.ino)
#define PEND_ENC_B  17   // TX2

const float PPR_MOTOR = 224.0;
const float PPR_PEND  = 600.0;

volatile long motorCount = 0;
volatile long pendCount  = 0;

volatile uint8_t lastMotorState = 0;
volatile uint8_t lastPendState  = 0;

// 4x Quadrature lookup table
const int8_t quadTable[16] = {
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};

void IRAM_ATTR isrMotor() {
  uint8_t state = (digitalRead(MOTOR_ENC_A) << 1) | digitalRead(MOTOR_ENC_B);
  motorCount += quadTable[(lastMotorState << 2) | state];
  lastMotorState = state;
}

void IRAM_ATTR isrPend() {
  uint8_t state = (digitalRead(PEND_ENC_A) << 1) | digitalRead(PEND_ENC_B);
  pendCount += quadTable[(lastPendState << 2) | state];
  lastPendState = state;
}

void setup() {
  Serial.begin(115200);
  delay(500);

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

  Serial.println("Encoder Test Ready. Rotate each shaft 1 full turn (360 deg).");
}

void loop() {
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint >= 100) {
    lastPrint = millis();

    noInterrupts();
    long mCnt = motorCount;
    long pCnt = pendCount;
    interrupts();

    float theta0_deg = (mCnt * 360.0) / (4.0 * PPR_MOTOR);
    float theta1_deg = (pCnt * 360.0) / (4.0 * PPR_PEND);

    Serial.print("Motor (theta0): ");
    Serial.print(mCnt);
    Serial.print(" cnt (");
    Serial.print(theta0_deg, 1);
    Serial.print(" deg)  |  Pendulum (theta1): ");
    Serial.print(pCnt);
    Serial.print(" cnt (");
    Serial.print(theta1_deg, 1);
    Serial.println(" deg)");
  }
}