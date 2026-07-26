// #ifndef CYBERGEAR_ENCODER_H
// #define CYBERGEAR_ENCODER_H

// #include <stdint.h>

// // 小米 CyberGear 协议命令 ID (CMD_ID)
// #define CMD_RESET               0   // 电机停止/复位
// #define CMD_ENABLE              3   // 电机使能 (运行)
// #define CMD_SET_ZERO            6   // 设置当前位置为机械零位
// #define CMD_WRITE_PARAM         18  // 写参数 (位置/电流/速度模式切换在此)

// typedef struct {
//     uint32_t can_id;
//     uint8_t  data[8];
// } CAN_Frame_t;

// // 函数声明
// CAN_Frame_t CyberGear_Encode_Enable(uint8_t target_id, uint8_t master_id);
// CAN_Frame_t CyberGear_Encode_Reset(uint8_t target_id, uint8_t master_id);
// CAN_Frame_t CyberGear_Encode_SetZero(uint8_t target_id, uint8_t master_id);

// #endif

#ifndef CYBERGEAR_ENCODER_H
#define CYBERGEAR_ENCODER_H

#include <stdint.h>

// // 小米 CyberGear 协议命令 ID (CMD_ID)
#define CMD_GET_ID              0   // 获取设备ID
#define CMD_CONTROL             1   // 运控模式
#define CMD_FEEDBACK            2   // 电机反馈数据 （通信类型 2） 用来向主机反馈电机运行状态
#define CMD_ENABLE              3   // 电机使能运行 （通信类型 3）
#define CMD_DISABLE             4   // 电机停止 （通信类型 4）
#define CMD_SET_ZERO            6   // 设置电机机械零位（通信类型 6）会把当前电机位置设为机械零
#define CMD_SET_ID              7   // 7 设置电机 CAN_ID（通信类型 7）更改当前电机 CAN_ID , 立即生效。
#define CMD_READ_PARAM          17  // 单个参数读取（通信类型 17）
#define CMD_WRITE_PARAM         18  // 单个参数写入（通信类型 18） （掉电丢失）
#define CMD_ERR_FEEDBACK        21  // 故障反馈帧（通信类型 21）
#define CMD_BAUDRATE            22  //  波特率修改（通信类型 22）

// 运控模式下的参数限制（需与电机固件匹配）
// #define P_MIN -12.5f 
// #define P_MAX 12.5f 
// #define V_MIN -30.0f 
// #define V_MAX 30.0f 
// #define KP_MIN 0.0f 
// #define KP_MAX 500.0f 
// #define KD_MIN 0.0f 
// #define KD_MAX 5.0f 
// #define T_MIN -12.0f 
// #define T_MAX 12.0f

// #define TEMP_MIN -40.0f
// #define TEMP_MAX 150.0f

typedef struct {
    uint32_t can_id;
    uint8_t  data[8];
} CAN_Frame_t;

/**
 * @brief 生成运控模式控制帧
 * @param target_id 目标电机ID
 * @param pos      目标位置 (rad)
 * @param vel      目标速度 (rad/s)
 * @param kp       比例增益
 * @param kd       微分增益
 * @param torque   前馈扭矩 (Nm)
 */
CAN_Frame_t CyberGear_Encode_Control(uint8_t target_id, float pos, float vel, float kp, float kd, float torque);

/**
 * @brief 生成使能指令
 */
// CAN_Frame_t CyberGear_Encode_Enable(uint8_t target_id, uint8_t master_id);

// // 函数声明
CAN_Frame_t motor_enable(uint8_t target_id, uint8_t master_id);
CAN_Frame_t motor_disable(uint8_t target_id, uint8_t master_id);
CAN_Frame_t motor_setzero(uint8_t target_id, uint8_t master_id);
CAN_Frame_t motor_set_runmode(uint8_t target_id, uint8_t master_id, uint8_t run_mode);
CAN_Frame_t read_param(uint8_t target_id, uint8_t master_id, uint16_t param_id);
CAN_Frame_t write_param(uint8_t target_id, uint8_t master_id, uint16_t param_id, float value);


#endif