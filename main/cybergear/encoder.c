
#include "./context.h"
#include "./encoder.h"
#include <string.h>
#include <stdio.h>

// 内部线性映射函数：浮点转整型
static uint16_t float_to_uint(float x, float x_min, float x_max, int bits) {
    float span = x_max - x_min;
    if (x < x_min) x = x_min;
    else if (x > x_max) x = x_max;
    return (uint16_t)((x - x_min) * ((1 << bits) - 1) / span);
}

// static int float_to_uint(float x, float x_min, float x_max, int bits){ 
//   float span = x_max - x_min; 
//   float offset = x_min; 
//   if(x > x_max) x=x_max; 
//   else if(x < x_min) x= x_min; 
//   return (int) ((x-offset)*((float)((1<<bits)-1))/span); 
// }

/**
 * @brief 运控模式
 * @param target_id 目标电机ID
 * @param pos       目标位置 (rad)
 * @param vel       目标速度 (rad/s)
 * @param kp        比例增益
 * @param kd        微分增益
 * @param torque    前馈扭矩 (Nm)
 * 
 */
CAN_Frame_t CyberGear_Encode_Control(uint8_t target_id, float pos, float vel, float kp, float kd, float torque) {
    CAN_Frame_t frame;
    
    // 1. 构建 CAN ID (运控模式)
    // Bit 28-24: CMD_ID (2)
    // Bit 23-16: 扭矩映射 (16位取高8位)
    // Bit 15-8:  主站ID (假设为0)
    // Bit 7-0:   电机ID
    uint16_t t_raw = float_to_uint(torque, T_MIN, T_MAX, 16);
    frame.can_id = (CMD_CONTROL << 24) | (t_raw << 8) | target_id;

    // 2. 填充 Data 数据段
    // Pos: Data[0-1], Vel: Data[2-3], Kp: Data[4-5], Kd: Data[6-7]
    uint16_t p_raw = float_to_uint(pos, P_MIN, P_MAX, 16);
    uint16_t v_raw = float_to_uint(vel, V_MIN, V_MAX, 16);
    uint16_t kp_raw = float_to_uint(kp, KP_MIN, KP_MAX, 16);
    uint16_t kd_raw = float_to_uint(kd, KD_MIN, KD_MAX, 16);

    frame.data[0] = p_raw >> 8;
    frame.data[1] = p_raw & 0xFF;
    frame.data[2] = v_raw >> 8;
    frame.data[3] = v_raw & 0xFF;
    frame.data[4] = kp_raw >> 8;
    frame.data[5] = kp_raw & 0xFF;
    frame.data[6] = kd_raw >> 8;
    frame.data[7] = kd_raw & 0xFF;

    return frame;
}

// /**
//  * @brief 运控模式发送函数 (通信类型 1)
//  * @param motor_id  目标电机 ID
//  * @param p_des     目标位置 (rad), 范围 [-12.5, 12.5]
//  * @param v_des     目标速度 (rad/s), 范围 [-30.0, 30.0]
//  * @param kp        位置比例增益, 范围 [0.0, 500.0]
//  * @param kd        速度微分增益, 范围 [0.0, 5.0]
//  * @param tau_ff    前馈力矩 (Nm), 范围 [-12.0, 12.0]
//  */
// void motor_control_motion(uint8_t motor_id, float p_des, float v_des, float kp, float kd, float tau_ff) {
//     CAN_Frame_t frame;
//     // uint8_t master_id = 0x00; // 主站 ID

//     // 1. 将物理量映射为整数
//     uint16_t p_int = float_to_uint(p_des, -12.5f, 12.5f, 16);
//     uint16_t v_int = float_to_uint(v_des, -30.0f, 30.0f, 16);
//     uint16_t kp_int = float_to_uint(kp, 0.0f, 500.0f, 16);
//     uint16_t kd_int = float_to_uint(kd, 0.0f, 5.0f, 16);
//     uint16_t tau_int = float_to_uint(tau_ff, -12.0f, 12.0f, 12);

//     // 2. 构造扩展 CAN ID (29位)
//     // Bit 28-24: Type=1
//     // Bit 23-12: Torque (12 bits)
//     // Bit 11-8:  Master ID (4 bits, 实际小米 ID 占位可能略有不同，请以 1.0 版本文档为准)
//     // 注意：小米官方 ID 拼接逻辑较复杂，以下为常用拼接方式：
//     frame.can_id = (1 << 24) | (tau_int << 8) | motor_id; 
//     // 注意：有些固件版本要求 ID 尾部固定为 0xFF，主站 ID 放在中间，请根据实测调整。

//     // frame.can_dlc = 8;

//     // 3. 填充 Data 域 (大端序拼接，按小米文档 Byte 0 为高 8 位)
//     frame.data[0] = p_int >> 8;
//     frame.data[1] = p_int & 0xFF;
//     frame.data[2] = v_int >> 8;
//     frame.data[3] = v_int & 0xFF;
//     frame.data[4] = kp_int >> 8;
//     frame.data[5] = kp_int & 0xFF;
//     frame.data[6] = kd_int >> 8;
//     frame.data[7] = kd_int & 0xFF;

//     // 发送指令
//     emitMsg(frame.can_id, frame.data);
// }

// CAN_Frame_t CyberGear_Encode_Enable(uint8_t target_id, uint8_t master_id) {
//     CAN_Frame_t frame;
//     // 小米使能指令通常是 CMD_ID = 3
//     frame.can_id = (CMD_ENABLE << 24) | (master_id << 8) | target_id;
//     for(int i=0; i<8; i++) frame.data[i] = 0; // 使能通常数据段全0或特定格式
//     return frame;
// }

/**
 * @brief 内部工具：生成扩展帧 ID
 */
static uint32_t build_base_id(uint8_t cmd, uint8_t master_id, uint8_t target_id) {
    // 小米协议格式：CMD_ID(5bit) + 通讯类型(3bit,通常0) + 主站ID(8bit) + 目标ID(8bit)
    return (uint32_t)((cmd & 0x1F) << 24) | ((uint32_t)master_id << 8) | target_id;
}

/**
 * @brief 电机使能
 */
CAN_Frame_t motor_enable(uint8_t target_id, uint8_t master_id) {
    CAN_Frame_t frame;
    frame.can_id = build_base_id(CMD_ENABLE, master_id, target_id);
    memset(frame.data, 0, 8); // 使能指令数据段通常全 0
    return frame;
}

/**
 * @brief 电机停止
 */
CAN_Frame_t motor_disable(uint8_t target_id, uint8_t master_id) {
    CAN_Frame_t frame;
    frame.can_id = build_base_id(CMD_DISABLE, master_id, target_id);
    memset(frame.data, 0, 8);
    return frame;
}

/**
 * @brief 设置零位：将当前机械位置标记为 0 rad
 * 注意：该指令通常在电机使能前执行
 */
CAN_Frame_t motor_setzero(uint8_t target_id, uint8_t master_id) {
    CAN_Frame_t frame;
    frame.can_id = build_base_id(CMD_SET_ZERO, master_id, target_id);
    memset(frame.data, 0, 8);
    frame.data[0] = 0x01; // 协议要求 Data[0] 置 1 表示确认设置零位
    return frame;
}

// 通讯类型17
/**
 * @brief 读取单个参数
 * @param param_id 参数ID (具体含义需参考电机协议文档)
    0X7005 run_mode 0: 运控模式 1: 位置模式 2: 速度模式 3: 电流模式 uint8 1 W/R 
    0X7006 iq_ref 电流模式 Iq 指令 float 4 -23~23A W/R 
    0X700A spd_ref 转速模式转速指令 float 4 -30~30rad/s W/R 
    0X700B imit_torque 转矩限制 float 4 0~12Nm W/R 
    0X7010 cur_kp 电流的 Kp float 4 默认值 0.125 W/R 
    0X7011 cur_ki 电流的 Ki float 4 默认值 0.0158 W/R 
    0X7014 cur_filt_gain 电流滤波系数 filt_gain float 4 0~1.0，默认值 0.1 W/R 
    0X7016 loc_ref 位置模式角度指令 float 4 rad W/R 
    0X7017 limit_spd 位置模式速度限制 float 4 0~30rad/s W/R 
    0X7018 limit_cur 速度位置模式电流限制 float 4 0~23A W/R 
    0x7019 mechPos 负载端计圈机械角度 float 4 rad R
    0x701A iqf iq 滤波值 float 4 -23~23A R
    0x701B mechVel 负载端转速 float 4 -30~30rad/s R
    0x701C VBUS 母线电压 float 4 V R
    0x701D rotation 圈数 int16 2 圈数 W/R
    0x701E loc_kp 位置的 kp float 4 默认值 30 W/R
    0x701F spd_kp 速度的 kp float 4 默认值 1 W/R
    0x7020 spd_ki 速度的 ki float 4 默认值 0.002 W/R
 */
CAN_Frame_t read_param(uint8_t target_id, uint8_t master_id, uint16_t param_id) {
  printf("-----读取参数 0x%04X------\n", param_id);
    CAN_Frame_t frame;
    frame.can_id = build_base_id(CMD_READ_PARAM, master_id, target_id);
    memset(frame.data, 0, 8);
    // frame.data[0] = param_id & 0xFF;        // 存储低位 (0x05)
    // frame.data[1] = (param_id >> 8) & 0xFF; // 存储高位 (0x70)
    memcpy(&frame.data[0], &param_id, 2);
    return frame;
}

/**
 * @brief: 写入单个参数, runmode 和 rotation 不能调用此函数,因为数据类型不同, 需要特殊处理
 * @param param_id 参数ID (具体含义需参考电机协议文档) 
    0X7005 run_mode 0: 运控模式  1: 位置模式  2: 速度模式  3: 电流模式 uint8 1 W/R 
    0X7006 iq_ref 电流模式 Iq 指令 float 4 -23~23A W/R 
    0X700A spd_ref 转速模式转速指令 float 4 -30~30rad/s W/R 
    0X700B imit_torque 转矩限制 float 4 0~12Nm W/R 
    0X7010 cur_kp 电流的 Kp float 4 默认值 0.125 W/R 
    0X7011 cur_ki 电流的 Ki float 4 默认值 0.0158 W/R 
    0X7014 cur_filt_gain 电流滤波系数 filt_gain float 4 0~1.0，默认值 0.1 W/R 
    0X7016 loc_ref 位置模式角度指令 float 4 rad W/R 
    0X7017 limit_spd 位置模式速度限制 float 4 0~30rad/s W/R 
    0X7018 limit_cur 速度位置模式电流限制 float 4 0~23A W/R 
    0x7019 mechPos 负载端计圈机械角度 float 4 rad R
    0x701A iqf iq 滤波值 float 4 -23~23A R
    0x701B mechVel 负载端转速 float 4 -30~30rad/s R
    0x701C VBUS 母线电压 float 4 V R
    0x701D rotation 圈数 int16 2 圈数 W/R
    0x701E loc_kp 位置的 kp float 4 默认值 30 W/R
    0x701F spd_kp 速度的 kp float 4 默认值 1 W/R
    0x7020 spd_ki 速度的 ki float 4 默认值 0.002 W/R
 */
CAN_Frame_t write_param(uint8_t target_id, uint8_t master_id, uint16_t param_id, float value) {
    CAN_Frame_t frame;
    frame.can_id = build_base_id(CMD_WRITE_PARAM, master_id, target_id);
    memset(frame.data, 0, 8);
    // 填充参数ID
    memcpy(&frame.data[0], &param_id, 2);
    // 填充参数值 (4字节浮点数)
    // if(param_id == 0x7005) { // run_mode 是 uint8 类型
    //     uint8_t mode = (uint8_t)value;
    //     frame.data[4] = mode;
    //     return frame;
    // }else {
    //   memcpy(&frame.data[4], &value, 4);
    // }
    memcpy(&frame.data[4], &value, 4);
    
    return frame;
}

/**
 * @brief 设置电机runmode
 * @param run_mode 0: 运控模式  1: 位置模式  2: 速度模式  3: 电流模式
 */
CAN_Frame_t motor_set_runmode(uint8_t target_id, uint8_t master_id, uint8_t run_mode) {
    CAN_Frame_t frame;
    frame.can_id = build_base_id(CMD_WRITE_PARAM, master_id, target_id);
    uint16_t param_id = 0x7005; // run_mode 参数ID
    memcpy(&frame.data[0], &param_id, 2);
    frame.data[4] = run_mode; // 运行模式放在 Data[4]
    return frame;
}





