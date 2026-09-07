#ifndef utils_index_h
#define utils_index_h

#include <stdint.h>

float uint16_to_float(uint16_t x, float min, float max);

// uint16_t float_to_uint16(float x, float min, float max);

uint8_t float_to_uint8(float x, float min, float max);

#endif // utils_index_h