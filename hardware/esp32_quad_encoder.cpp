#include "esp32_quad_encoder.h"
#include "Arduino.h"
#include "soc/gpio_struct.h"

#define ESP32_MAX_ENCODERS 4

static DRAM_ATTR const int8_t quadTable[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};

static DRAM_ATTR volatile int32_t encCount[ESP32_MAX_ENCODERS] = {0, 0, 0, 0};
static DRAM_ATTR volatile uint8_t encLastState[ESP32_MAX_ENCODERS] = {0, 0, 0, 0};
static DRAM_ATTR uint8_t encPinA[ESP32_MAX_ENCODERS] = {0, 0, 0, 0};
static DRAM_ATTR uint8_t encPinB[ESP32_MAX_ENCODERS] = {0, 0, 0, 0};

static inline uint8_t IRAM_ATTR readPinFast(uint8_t pin) {
    if (pin < 32) {
        return (uint8_t)((GPIO.in >> pin) & 0x1U);
    }
    return (uint8_t)((GPIO.in1.val >> (pin - 32)) & 0x1U);
}

static inline uint8_t IRAM_ATTR readQuadState(uint8_t pinA, uint8_t pinB) {
    if (pinA < 32 && pinB < 32) {
        uint32_t reg = GPIO.in;
        return (uint8_t)(((reg >> pinA) & 0x1U) << 1) | (uint8_t)((reg >> pinB) & 0x1U);
    }
    return (uint8_t)((readPinFast(pinA) << 1) | readPinFast(pinB));
}

static inline void IRAM_ATTR handleEncISR(uint8_t idx) {
    uint8_t state = readQuadState(encPinA[idx], encPinB[idx]);
    uint8_t prev  = encLastState[idx];
    encCount[idx] += (int32_t)quadTable[(prev << 2) | state];
    encLastState[idx] = state;
}

static void IRAM_ATTR isrEnc0(void) { handleEncISR(0); }
static void IRAM_ATTR isrEnc1(void) { handleEncISR(1); }
static void IRAM_ATTR isrEnc2(void) { handleEncISR(2); }
static void IRAM_ATTR isrEnc3(void) { handleEncISR(3); }

extern "C" void esp32_quad_enc_init(uint8_t idx, uint8_t pinA, uint8_t pinB) {
    if (idx >= ESP32_MAX_ENCODERS) {
        return;
    }

    encPinA[idx] = pinA;
    encPinB[idx] = pinB;
    encCount[idx] = 0;

    pinMode(pinA, INPUT_PULLUP);
    pinMode(pinB, INPUT_PULLUP);

    encLastState[idx] = readQuadState(pinA, pinB);

    void (*isr)(void) = isrEnc0;
    switch (idx) {
        case 0: isr = isrEnc0; break;
        case 1: isr = isrEnc1; break;
        case 2: isr = isrEnc2; break;
        case 3: isr = isrEnc3; break;
        default: return;
    }

    attachInterrupt(digitalPinToInterrupt(pinA), isr, CHANGE);
    attachInterrupt(digitalPinToInterrupt(pinB), isr, CHANGE);
}

extern "C" int32_t esp32_quad_enc_read(uint8_t idx) {
    if (idx >= ESP32_MAX_ENCODERS) {
        return 0;
    }
    return encCount[idx];
}

extern "C" void esp32_quad_enc_release(uint8_t idx) {
    if (idx >= ESP32_MAX_ENCODERS) {
        return;
    }
    detachInterrupt(digitalPinToInterrupt(encPinA[idx]));
    detachInterrupt(digitalPinToInterrupt(encPinB[idx]));
}
