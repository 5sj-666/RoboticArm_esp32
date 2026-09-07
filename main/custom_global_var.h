// 全局变量
#ifndef CUSTOM_GLOBAL_VAR_H
#define CUSTOM_GLOBAL_VAR_H

// typedef struct {
//     uint16_t motor_id;    // 电机ID
//     float position;       // 当前位置 (rad)
//     float speed;          // 当前速度 (rad/s)
//     float torque;         // 当前扭矩 (Nm)
//     float temperature;    // 当前温度 (℃)
//     uint16_t error_code;  // 错误代码
// } CyberGear_State_t;

#include "cybergear/decoder.h"

// 3：力矩模式， 0：运控模式 -1: 空闲/未初始化状态
extern int MOTOR_RUN_MODE; 

// 关节位置数组，单位为弧度
extern CyberGear_State_t joint_states[6];

#endif