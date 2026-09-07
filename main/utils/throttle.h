
#ifndef THROTTLE_H
#define THROTTLE_H

#include <stdbool.h>
#include "freertos/FreeRTOS.h"

bool throttle_should_fire(TickType_t *last_tick, uint32_t interval_ms);

#endif // THROTTLE_H