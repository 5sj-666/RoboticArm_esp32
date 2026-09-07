#include <stdint.h>

float uint16_to_float(uint16_t x, float min, float max) {
    float range = max - min;
    return (float)x * range / 65535.0f + min;
}

uint16_t float_to_uint16(float x, float min, float max) {
    if (x < min) x = min;
    else if (x > max) x = max;
    float range = max - min;
    return (uint16_t)((x - min) * 65535.0f / range);
}

uint8_t float_to_uint8(float x, float min, float max) {
    if (x < min) x = min;
    else if (x > max) x = max;
    float range = max - min;
    return (uint8_t)((x - min) * 255.0f / range);
}