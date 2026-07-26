#include "./context.h"
#include "./encoder.h"
#include "../twai.h"
#include "freertos/FreeRTOS.h"


void send_motor_pos_mode_cmd(uint8_t motorID, uint8_t master_id, float spd, float pos) {
  CAN_Frame_t frame_setMode = motor_set_runmode(motorID, master_id, 1); // 设置为位置模式
  emitMsg(frame_setMode.can_id, frame_setMode.data);
  // printf("--更改mode id: %lu,  0x%02X, 0x%02X , 0x%02X, 0x%02X,  0x%02X, 0x%02X, 0x%02X, 0x%02X, ", frame_setMode.can_id, frame_setMode.data[0], frame_setMode.data[1],frame_setMode.data[2],frame_setMode.data[3], frame_setMode.data[4], frame_setMode.data[5], frame_setMode.data[6], frame_setMode.data[7]);

  vTaskDelay(pdMS_TO_TICKS(1)); 
  CAN_Frame_t frame_spd = write_param(motorID, master_id, PARAM_LIMIT_SPD, spd); 
  emitMsg(frame_spd.can_id, frame_spd.data);
  // printf("--位置模式设置速度 id: %lu,  0x%02X, 0x%02X , 0x%02X, 0x%02X,  0x%02X, 0x%02X, 0x%02X, 0x%02X, ", frame_spd.can_id, frame_spd.data[0], frame_spd.data[1],frame_spd.data[2],frame_spd.data[3], frame_spd.data[4], frame_spd.data[5], frame_spd.data[6], frame_spd.data[7]);


  vTaskDelay(pdMS_TO_TICKS(1)); 
  CAN_Frame_t frame_loc = write_param(motorID, master_id, PARAM_LOC_REF, pos); 
  emitMsg(frame_loc.can_id, frame_loc.data);

  // printf("--位置模式设置位置 id: %lu,  0x%02X, 0x%02X , 0x%02X, 0x%02X,  0x%02X, 0x%02X, 0x%02X, 0x%02X, ", frame_loc.can_id, frame_loc.data[0], frame_loc.data[1],frame_loc.data[2],frame_loc.data[3], frame_loc.data[4], frame_loc.data[5], frame_loc.data[6], frame_loc.data[7]);
}

// void void send_motor_control_cmd(uint8_t motorID, float pos, float vel, float kp, float kd, float torque) {

// }
