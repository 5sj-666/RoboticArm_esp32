#ifndef BLE_H
#define BLE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void initBle(void);
void ble_notify_data(uint8_t *data, uint16_t len);

#ifdef __cplusplus
}
#endif

#endif // BLE_H
