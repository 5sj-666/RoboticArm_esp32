// 首先定义电机状态结构体和参数映射范围。
// 小米电机的物理量通常映射在特定的数值区间（如 $-12.5$ 到 $12.5$ rad），需要进行线性还原。

#ifndef CYBERGEAR_DECODE_H
#define CYBERGEAR_DECODE_H

#include <stdint.h>
#include <stdio.h>

// 小米电机反馈数据结构
typedef struct {
    uint16_t motor_id;    // 电机ID
    float position;       // 当前位置 (rad)
    float speed;          // 当前速度 (rad/s)
    float torque;         // 当前扭矩 (Nm)
    float temperature;    // 当前温度 (℃)
    uint16_t error_code;  // 错误代码
} CyberGear_State_t;

// // 协议限制常量 (根据小米官方手册)
// #define P_MIN -12.5f
// #define P_MAX 12.5f
// #define V_MIN -45.0f
// #define V_MAX 45.0f
// #define T_MIN -12.0f
// #define T_MAX 12.0f
// #define TEMP_MIN -40.0f
// #define TEMP_MAX 150.0f

/**
 * @brief 将uint16格式还原为浮点数
 */
static float uint16_to_float(uint16_t x, float min, float max) {
    float range = max - min;
    return (float)x * range / 65535.0f + min;
}


void CyberGear_Parse(uint32_t can_id, uint8_t* data, CyberGear_State_t* state);

/**
 * @brief 解析CyberGear反馈帧
 * @param can_id  CAN扩展帧ID (29位)
 * @param data    CAN数据负载 (8字节)
 * @param state   输出解析后的状态结构体
 */
void CyberGear_Parse_Type2_Response(uint32_t can_id, uint8_t* data, CyberGear_State_t* state);

void CyberGear_Parse_Type17_Response(uint32_t can_id, uint8_t* data);

#endif