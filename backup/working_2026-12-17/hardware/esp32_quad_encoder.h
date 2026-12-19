#ifndef ESP32_QUAD_ENCODER_H
#define ESP32_QUAD_ENCODER_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void esp32_quad_enc_init(uint8_t idx, uint8_t pinA, uint8_t pinB);
int32_t esp32_quad_enc_read(uint8_t idx);
void esp32_quad_enc_release(uint8_t idx);

#ifdef __cplusplus
}
#endif

#endif /* ESP32_QUAD_ENCODER_H */
