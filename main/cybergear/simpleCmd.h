#ifndef CYBERGEAR_SIMPLECMD_H
#define CYBERGEAR_SIMPLECMD_H


 /* --- 
    位置模式 步骤： 
      1. runmode 1   
      2.使能  
      3. 通信类型18写入limit_spd  
      4. 通信类型18写入locref  
  --- */

/**
 * @description 发送位置模式命令的简化接口
 * @param motorID 电机ID
 * @param master_id 主站ID（通常255）
 * @param spd 位置模式下的速度限制 (rad/s)
 * @param pos 位置模式下的目标位置 (rad)
 */
void send_motor_pos_mode_cmd(uint8_t motorID, uint8_t master_id, float spd, float pos);



// void send_motor_spd_mode_cmd(uint8_t motorID, uint8_t master_id, float spd);

void send_motor_control_cmd(uint8_t motorID, float pos, float vel, float kp, float kd, float torque);


#endif