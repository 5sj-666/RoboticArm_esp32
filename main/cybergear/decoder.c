#include "./context.h"
#include "./decoder.h"
#include <inttypes.h>
#include <stdio.h>
#include <string.h>

static float uint16_to_float(uint16_t x, float min, float max) {
    float range = max - min;
    return (float)x * range / 65535.0f + min;
}

// static uint16_t float_to_uint16(float x, float min, float max) {
//     if (x < min) x = min;
//     else if (x > max) x = max;
//     float range = max - min;
//     return (uint16_t)((x - min) * 65535.0f / range);
// }

void CyberGear_Parse(uint32_t can_id, uint8_t* data, CyberGear_State_t* state) {
  int messageType = (can_id >> 24) & 0xFF; // 提取消息类型
  printf("通讯类型 %d 的 应答帧", messageType);
  if(messageType == 17) {
    // motor_read_param_ans(can_id, data, state);
    CyberGear_Parse_Type17_Response(can_id, data);
  }else {
    CyberGear_Parse_Type2_Response(can_id, data, state);
    printf("--ID: %d, Pos: %.2f, Spd: %.2f\n, T: %.2f, TEMP: %.2f", state->motor_id, state->position, state->speed, state->torque, state->temperature);
  }
}

void CyberGear_Parse_Type2_Response(uint32_t can_id, uint8_t* data, CyberGear_State_t* state) {
    // 1. 从 CAN ID 中提取信息 (假设使用小米标准运控协议反馈帧)
    // Bit [15:8] 通常是主站ID，Bit [7:0] 是电机目标ID
    state->motor_id = (can_id >> 8) & 0xFF;
    
    // 提取错误码 (通常在 ID 的特定位段，具体需参考对应模式)
    state->error_code = (can_id >> 16) & 0x3F;

    // 2. 解析数据段 (Data[0]-Data[7])
    // 位置 (Pos): Data[0]高8位 + Data[1]低8位
    uint16_t p_raw = (data[0] << 8) | data[1];
    // 速度 (Vel): Data[2]高8位 + Data[3]低8位
    uint16_t v_raw = (data[2] << 8) | data[3];
    // 扭矩 (Torque): Data[4]高8位 + Data[5]低8位
    uint16_t t_raw = (data[4] << 8) | data[5];
    // 温度 (Temp): Data[6]高8位 + Data[7]低8位
    uint16_t temp_raw = (data[6] << 8) | data[7];

    // 3. 线性映射还原
    state->position = uint16_to_float(p_raw, P_MIN, P_MAX);
    state->speed    = uint16_to_float(v_raw, V_MIN, V_MAX);
    state->torque   = uint16_to_float(t_raw, T_MIN, T_MAX);
    state->temperature = uint16_to_float(temp_raw, TEMP_MIN, TEMP_MAX);
}


/**
 * @brief 解析通信类型 17 (读取单个参数) 的应答帧
 * 严格对应《CyberGear 微电机使用说明书》4.1.12 节参数表
 * * @param can_id 接收到的 29 位扩展帧 ID
 * @param data   接收到的 8 字节数据负载
 */
void CyberGear_Parse_Type17_Response(uint32_t can_id, uint8_t* data) {
    // 1. 提取 ID 关键信息
    uint8_t cmd_type = (can_id >> 24) & 0x1F;
    if (cmd_type != 17) {
        return; // 只处理读取参数应答
    }

    // uint8_t motor_id = (can_id >> 16) & 0xFF;  // 响应电机的 ID
    uint8_t motor_id = (can_id >> 8) & 0xFF;
    uint16_t index = (data[1] << 8) | data[0]; // Index 在 Byte 0-1 (小端序)
    printf("can_id: %08lX  ,", can_id);
    printf("motor_id: %d  ,", motor_id);
    printf("Raw Data: %02X %02X %02X %02X %02X %02X %02X %02X\n", 
        data[0], data[1], data[2], data[3], data[4], data[5], data[6], data[7]);

    printf("\n[CyberGear 应答] 电机ID: %d | 参数索引: 0x%04X\n", motor_id, index);

    // 2. 根据说明书 4.1.12 表格的分支解析
    // 数据起始位：Byte 4
    
    // --- 情况 A: uint8 类型 (1字节) ---
    if (index == 0x7005) { // 运行模式 run_mode
        uint8_t mode = data[4];
        const char* mode_names[] = {"运控模式", "位置模式", "速度模式", "电流模式"};
        printf("    >> 运行模式: %d (%s)\n", mode, (mode <= 3) ? mode_names[mode] : "未知");
    }
    
    // --- 情况 B: int16 类型 (2字节) ---
    else if (index == 0x701D) { // 圈数 rotation
        int16_t laps;
        memcpy(&laps, &data[4], 2);
        printf("    >> 圈数: %d 圈\n", laps);
    }
    
    // --- 情况 C: float 类型 (4字节，标准 IEEE 754) ---
    else {
        float val;
        memcpy(&val, &data[4], 4);

        switch (index) {
            case 0x7006: printf("    >> 电流模式 Iq 指令 [iq_ref]: %.3f A\n", val); break;
            case 0x700A: printf("    >> 速度模式转速指令 [spd_ref]: %.2f rad/s\n", val); break;
            case 0x700B: printf("    >> 转矩限制 [limit_torque]: %.2f Nm\n", val); break;
            case 0x7010: printf("    >> 电流 Kp [cur_kp]: %.3f\n", val); break;
            case 0x7011: printf("    >> 电流 Ki [cur_ki]: %.3f\n", val); break;
            case 0x7014: printf("    >> 电流滤波系数filt_gain [cur_filt_gain]: %.3f\n", val); break;
            case 0x7016: printf("    >> 位置模式角度指令 [loc_ref]: %.3f rad\n", val); break;
            case 0x7017: printf("    >> 位置模式速度限制 [limit_spd]: %.2f rad/s\n", val); break;
            case 0x7018: printf("    >> 速度位置模式电流限制 [limit_cur]: %.2f A\n", val); break;
            case 0x7019: printf("    >> 负载端计圈机械角度 [mechPos]: %.3f rad\n", val); break;
            case 0x701A: printf("    >> iq 滤波值 [iqf]: %.3f A\n", val); break;
            case 0x701B: printf("    >> 负载端转速 [mechVel]: %.2f rad/s\n", val); break;
            case 0x701C: printf("    >> 实时母线电压 [VBUS]: %.2f V\n", val); break;
            case 0x701E: printf("    >> 位置的 kp [loc_kp]: %.3f rad/s\n", val); break; 
            case 0x701F: printf("    >> 速度的 kp [spd_kp]: %.4f rad\n", val); break;  
            case 0x7020: printf("    >> 速度的 ki [spd_ki]: %.3f Nm\n", val); break;   
            
            default:
                printf("    >> 数值: %.4f (未定义或自定义索引)\n", val);
                break;
        }
    }
}
