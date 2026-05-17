// twai.h
#ifndef TWAI_H
#define TWAI_H

#include <stdint.h>

// 声明函数，告诉别人我有这个功能
// void emitMsg(uint32_t id, uint8_t *data);
void emitMsg(long unsigned int id,  uint8_t dataArr[]);

#endif