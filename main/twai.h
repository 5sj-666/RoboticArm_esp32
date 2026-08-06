// twai.h
#ifndef TWAI_H
#define TWAI_H

#include <stdint.h>
#include "driver/twai.h"

#ifndef EXAMPLE_TAG
#define EXAMPLE_TAG "TWAI_CUSTOM"
#endif

// 声明函数，告诉别人我有这个功能
void startTwai(void);
void consoleTwaiStatus(int type);
void receive_msg(void *arg);
void ctrl_task(void *arg);
// void emitMsg(uint32_t id, uint8_t *data);
void emitMsg(long unsigned int id,  uint8_t dataArr[]);

#endif
