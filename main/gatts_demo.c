// https://github.com/espressif/esp-idf/blob/c9df77ef/examples/bluetooth/bluedroid/ble/gatt_server/tutorial/Gatt_Server_Example_Walkthrough.md

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_system.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_bt.h"
#include "esp_gap_ble_api.h"
#include "esp_gatts_api.h"
#include "esp_bt_defs.h"
#include "esp_bt_main.h"
#include "esp_gatt_common_api.h"
#include "sdkconfig.h"
#include "./cybergear/decoder.h"
#include "./cybergear/decoder.c"
#include "./cybergear/encoder.h"
#include "./cybergear/encoder.c"
#include "./cybergear/simpleCmd.h"
#include "./cybergear/simpleCmd.c"
#include "./cybergear/quinticCoeffs.h"
#include "./cybergear/quinticCoeffs.c"
#include "./test/test_quintic.c"
#include "ble.h"
#include "custom_global_var.h"

extern int MOTOR_RUN_MODE;

int MOTOR_RUN_MODE = -1;
// float jointsRad[6] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
CyberGear_State_t joint_states[6] = {
    {21, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}, // Joint 1
    {22, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}, // Joint 2
    {23, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}, // Joint 3
    {24, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}, // Joint 4
    {25, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}, // Joint 5
    {26, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}  // Joint 6
};

// #include "freertos/queue.h"
// #include "freertos/semphr.h"
// #include "esp_err.h"
// #include "driver/twai.h"

#include "twai.h"

/* ↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓ TWAI 接收↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓ */

/**
 * @description 接收报文
 */

// 任务句柄
TaskHandle_t MotorControlTaskHandle = NULL;

// 运行在 Core 1 的超高优先级控制任务
void IRAM_ATTR motor_control_core1_task(void *pvParameters) {
  ESP_LOGI("ROBOT", "电机控制循环启动，当前核心 ID: %d", xPortGetCoreID());
    // // TickType_t xLastWakeTime = xTaskGetTickCount();
    // // const TickType_t xFrequency = pdMS_TO_TICKS(10); // 严格的 10ms 周期

    // ESP_LOGI("ROBOT", "电机控制循环启动，当前核心 ID: %d", xPortGetCoreID());

    // QuinticTrajectory my_trj;

    // // 步骤 1：动作开始前，调用你的函数生成系数
    // // 假设：从 0 rad 运动到 1.57 rad（90度），总共用时 2.0 秒
    // // 起始和终点的速度、加速度都为 0（平稳起停）
    // float q0 = 0.0f,   q1 = 1.57f;
    // float v0 = 0.0f,   v1 = 0.0f;
    // float acc0 = 0.0f, acc1 = 0.0f;
    // float T = 1.0f;

    // plan_quintic_rad(&my_trj, q0, q1, v0, v1, acc0, acc1, T);

    // // 步骤 2：在控制循环中（例如每 10ms 循环一次），让 t 从 0 增加到 T
    // // float dt = 0.01f; // 10ms 的控制周期
    // float current_time = 0.0f;

    // // printf("开始运动...\n");
    // // while (current_time <= my_trj.duration) {

    // vTaskDelay(pdMS_TO_TICKS(1000 * 10)); // 等待 10 秒后开始运动，确保一切准备就绪 

    // // printf("-----切换runmode------");
    // // CAN_Frame_t frame_runmode = motor_set_runmode(23,255, 0); // 切换到运控模式

    // // printf("-----运控模式------");
    // // CAN_Frame_t frame_control = CyberGear_Encode_Control(23, 0.0f, 1.0f, 1.0f, 1.0f, 1.0f);
    // // emitMsg(frame_control.can_id, frame_control.data);

    // // 将电机位置移动到零位：
    // printf("-----电机使能------\n");
    // CAN_Frame_t frame_enable = motor_enable(23, 255);
    // emitMsg(frame_enable.can_id, frame_enable.data);

    // // vTaskDelay(pdMS_TO_TICKS(1));
    // printf("----- 设置为零位 ------\n");
    // CAN_Frame_t frame_setzero = motor_setzero(23, 255);
    // emitMsg(frame_setzero.can_id, frame_setzero.data);
    // vTaskDelay(pdMS_TO_TICKS(1));

    // printf("-----切换runmode------\n");
    // CAN_Frame_t frame_runmode = motor_set_runmode(23,255, 0); // 切换到运控模式
    // emitMsg(frame_runmode.can_id, frame_runmode.data);
 
    // // printf("-----运控模式 移动到0位------\n");
    // // CAN_Frame_t frame_ctrl_zero = CyberGear_Encode_Control(23, 0.0f, 1.0f, 5.0f, 1.0f, 0.01f);
    // // emitMsg(frame_ctrl_zero.can_id, frame_ctrl_zero.data);

    // vTaskDelay(pdMS_TO_TICKS(1000 * 3));

    // // printf("-----运控模式 移动到 2.0rad 位------\n");
    // // CAN_Frame_t frame_control1 = CyberGear_Encode_Control(23, 2.0f, 1.0f, 1.0f, 1.0f, 0.1f);
    // // emitMsg(frame_control1.can_id, frame_control1.data);

    // // vTaskDelay(pdMS_TO_TICKS(1000 * 2));

    // // printf("-----运控模式 移动到 0rad 位------\n");
    // // CAN_Frame_t frame_control2 = CyberGear_Encode_Control(23, 0.0f, 1.0f, 1.0f, 1.0f, 0.1f);
    // // emitMsg(frame_control2.can_id, frame_control2.data);

    // // vTaskDelay(pdMS_TO_TICKS(1000 * 10));

    // // printf("-----电机停止------\n");
    // // CAN_Frame_t frame_disable = motor_disable(23, 255);
    // // emitMsg(frame_disable.can_id, frame_disable.data);

    // // 全局物理常量定义
    // const float M_LOAD = 0.30f;       // 负载质量 300g -> 0.3kg
    // const float L_ARM = 0.15f;        // 臂长 15cm -> 0.15m
    // const float G_ACC = 9.81f;        // 重力加速度
    // // const float J_MOTOR_OUT = 0.000153f; // 之前算出的电机自身折算到输出轴的惯量

    // // 15cm外300g负载引入的转动惯量
    // // const float J_LOAD = M_LOAD * L_ARM * L_ARM; // 0.00675 kg.m^2
    // // 总惯量 = 电机自身惯量 + 负载惯量
    // // const float J_TOTAL = J_MOTOR_OUT + J_LOAD;   // 0.006903 kg.m^2


    // /// 适应滑杆的指令操作，需要将蓝牙接收到的信息，转移到此执行。需要的信息有：起始和结束的位置。 速度和加速度默认为0。时间默认为2s
    // /// 设置蓝牙的接收数据: 目前暂定为: [ 关节id， 起始位置， 终点位置， 时间 ]。 因为上位机可能改动时间的可能性较大。
    // /// 每个关节的重力系数和速度扭矩都是不同的，待考虑如何解决


    // int i = 0; 
    while (1) {
      // if(MOTOR_RUN_MODE == 3) {

      // }
      //  printf("---电机运行模式: %d /n", MOTOR_RUN_MODE);
      // if(CONTROL_MODE == 1) {
      //   printf("---控制模式: slider");
      // }
      // CONTROL_MODE = 0;
      // // printf("-----  五次多项式循环  ------ \n");
      // if(current_time <= my_trj.duration) {
      //   float target_q, target_v, target_acc;

      //   // 实时计算当前时间点对应的目标状态
      //   evaluate_quintic(&my_trj, current_time, &target_q, &target_v, &target_acc);

      //   i++;
      //   // 【在这里将 target_q, target_v 发送给你的电机/控制器】
      //   // printf("\n --i: %d --时间: %.4fs -> 目标位置: %.3f rad, 速度: %.3f rad/s, 加速度: %.3f rad/s^2\n", 
      //   //        i, current_time, target_q, target_v, target_acc);

      //   // 2. 动态计算前馈力矩的两大核心分量
      //   // 分量 A: 克服总惯量所需的【加速度力矩】
      //   // float t_inertia = J_TOTAL * target_acc;
        
      //   // 分量 B: 克服当前角度下重力下坠所需的【平衡重力矩】
      //   // 注：假设 target_q = 0 为水平位置。如果你的坐标系不同，可能需要将 cosf 改为 sinf 
      //   float t_gravity = M_LOAD * G_ACC * L_ARM * cosf(target_q); 
        
      //   // 3. 最终合并为总前馈力矩
      //   // float t_ff = t_inertia + t_gravity;

      //   // CAN_Frame_t frame_ctrl = CyberGear_Encode_Control(23, target_q, target_v, 5.0f, 1.0f,  0.000153f * target_acc);
      //   CAN_Frame_t frame_ctrl = CyberGear_Encode_Control(23, target_q, target_v, 5.0f, 1.0f,  0.000153f * t_gravity);
      //   emitMsg(frame_ctrl.can_id, frame_ctrl.data);
        
      //   // 时间累加
      //   // current_time += dt;
      //   current_time += 0.01f; // 10ms 的控制周期

      //   // vTaskDelayUntil(&xLastWakeTime, xFrequency);
      //   vTaskDelay(pdMS_TO_TICKS(1000 / 100)); 

      // }else {
      //   vTaskDelay(pdMS_TO_TICKS(1000* 5)); 

      //   // printf("-----电机停止------\n");
      //   CAN_Frame_t frame_disable = motor_disable(23, 255);
      //   emitMsg(frame_disable.can_id, frame_disable.data);
      // }
      // // vTaskDelay(pdMS_TO_TICKS(1000)); 
      vTaskDelay(pdMS_TO_TICKS(10)); 
    }
    return ;
  }




/* ↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑   ---- TWAI 接收 ----    ↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑ */

void app_main()
{
    
    initBle();

    startTwai();
    consoleTwaiStatus(1);

    twai_reconfigure_alerts(TWAI_ALERT_ABOVE_ERR_WARN | TWAI_ALERT_ERR_PASS | TWAI_ALERT_BUS_OFF, NULL);

    xTaskCreatePinnedToCore(receive_msg, "TWAI_rx", 4096, NULL, 1, NULL, 0);
    xTaskCreatePinnedToCore(ctrl_task, "TWAI_ctrl", 4096, NULL, 2, NULL, 0);



    // 测试五次多项式
    // test_quintic_boundaries();

    // 创建任务并绑定到 Core 1
    xTaskCreatePinnedToCore(
        motor_control_core1_task,   // 任务函数
        "MotorCtrlTask",            // 任务名称
        4096,                       // 栈大小（根据IK算法复杂度调整，一般4KB足够）
        NULL,                       // 传递给任务的参数
        configMAX_PRIORITIES - 1,   // 【关键】赋予接近系统最高优先级，保证任何其他任务无法打断它
        &MotorControlTaskHandle,    // 任务句柄
        1                           // 【关键】绑定到核心 1 (Core 1)
    );

    


    // xTaskCreatePinnedToCore(recycle_transmit_msg, "TWAI_tx", 4096, NULL, 10, NULL, tskNO_AFFINITY); 
    /// 测试发送can数据
    // printf("-----电机使能------");
    // CAN_Frame_t frame = motor_enable(23, 255);
    // // twai_transmit(&frame, portMAX_DELAY);
    // emitMsg(frame.can_id, frame.data);

    // vTaskDelay(pdMS_TO_TICKS(1000)); 

    // printf("-----运控模式------");
    // CAN_Frame_t frame_control = CyberGear_Encode_Control(23, 0.0f, 1.0f, 1.0f, 1.0f, 1.0f);
    // emitMsg(frame_control.can_id, frame_control.data);

    // while(1) {
    //   // 参数含义：ID, 位置0, 速度0, Kp=50, Kd=1, 力矩0
    //   // 这会让电机产生一个回正的弹力，且没有位置模式的顿挫感
    //   motor_control_motion(23, 0.0f, 0.0f, 50.0f, 1.0f, 0.0f);
      
    //   // 运控模式建议发送频率：10ms一次 (100Hz)
    //   vTaskDelay(pdMS_TO_TICKS(10)); 
    // }

    // vTaskDelay(pdMS_TO_TICKS(1000)); 

    // send_motor_pos_mode_cmd(23, 255, 1.0, 1.0);

    // vTaskDelay(pdMS_TO_TICKS(2000)); 

    // send_motor_pos_mode_cmd(23, 255, 1.0, 2.0);

    // vTaskDelay(pdMS_TO_TICKS(3000)); 

    // send_motor_pos_mode_cmd(23, 255, 1.0, 0.0);

    // vTaskDelay(pdMS_TO_TICKS(3000)); 
    // printf("-----读取参数------");
    // CAN_Frame_t frame1 = read_param(23, 255, 0X7005);
    // emitMsg(frame1.can_id, frame1.data);

    // vTaskDelay(pdMS_TO_TICKS(8000)); 

    // CAN_Frame_t frame_disable = motor_disable(23, 255);
    // printf("-----电机停止------");
    // emitMsg(frame_disable.can_id, frame_disable.data);





    return ;
}
