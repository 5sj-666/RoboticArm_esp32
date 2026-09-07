#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "utils/throttle.h"

bool throttle_should_fire(TickType_t *last_tick, uint32_t interval_ms)
{
    TickType_t now = xTaskGetTickCount();

    if (*last_tick == 0) {
        *last_tick = now;
        return true;
    }

    if ((now - *last_tick) >= pdMS_TO_TICKS(interval_ms)) {
        *last_tick = now;
        return true;
    }

    return false;
}