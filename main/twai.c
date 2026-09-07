#include <stdio.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_err.h"
#include "esp_log.h"
#include "driver/twai.h"
#include "./cybergear/decoder.h"
#include "ble.h"
#include "custom_global_var.h"
#include "utils/throttle.h"
#include "utils/index.h"
#include "cybergear/context.h"

#include <string.h>



#define TX_GPIO_NUM             CONFIG_EXAMPLE_TX_GPIO_NUM   //  发送的GPIO序号   General Purpose Input Output 通用输入输出
#define RX_GPIO_NUM             CONFIG_EXAMPLE_RX_GPIO_NUM   //  接收的GPIO序号
#define TX_QUEUE_LEN            100

#define EXAMPLE_TAG     "TWAI_CUSTOM"

// 使用初始化宏初始化配置结构体
twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(TX_GPIO_NUM, RX_GPIO_NUM, TWAI_MODE_NORMAL); // , TX_QUEUE_LEN
// twai_general_config_t g_config = {
//                                     .mode = TWAI_MODE_NO_ACK , //TWAI_MODE_NORMAL / TWAI_MODE_NO_ACK / TWAI_MODE_LISTEN_ONLY
//                                     .tx_io = CONFIG_EXAMPLE_TX_GPIO_NUM, // 发送gpio编号
//                                     .rx_io = CONFIG_EXAMPLE_RX_GPIO_NUM, // 接收gpioIO号
//                                     .clkout_io = -1, //TWAI_IO_UNUSED, //io号，不用为-1
//                                     .bus_off_io = -1, //TWAI_IO_UNUSED,//io号，不用为-1
//                                     .tx_queue_len = 10, //发送队列长度，0-禁用发送队列
//                                     .rx_queue_len = 100, // 接收队列长度 0-禁用接收队列
//                                     .alerts_enabled = TWAI_ALERT_ALL,  //警告标志 TWAI_ALERT_ALL 可开启所有警告
//                                     .clkout_divider = 0, // 1 to 14 , 0-不用
//                                     .intr_flags = ESP_INTR_FLAG_LEVEL1 //中断优先级
//                                   };
twai_timing_config_t t_config = TWAI_TIMING_CONFIG_1MBITS();
twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

static CyberGear_State_t cur_motor_state;

void startTwai() {
  // 安装 TWAI 驱动程序
    if (twai_driver_install(&g_config, &t_config, &f_config) == ESP_OK) {
        printf("TWAI Driver installed\n");
    } else {
        printf("Failed to install driver\n");
        return;
    }

    // 启动 TWAI 驱动程序
    if (twai_start() == ESP_OK) {
        printf("TWAI Driver started\n");
    } else {
        printf("Failed to start driver\n");
        return;
    }

    
}

/**
 * @description 控制台打印当前twai的状态 type: info 1  warn 2  error 3
  状态信息: 
    twai_status_info_t status_info={
      .state=,//TWAI_STATE_STOPPED 0 / TWAI_STATE_RUNNING 1 / TWAI_STATE_BUS_OFF 2 / TWAI_STATE_RECOVERING 3
      .msgs_to_tx=,//发送队列消息数       
      .msgs_to_rx=,//接收队列消息数    
      .tx_error_counter=, //发送错误计数
      .rx_error_counter=, //接收错误计数
      .tx_failed_count=,  //发送失败计数
      .rx_missed_count=,  //因接收队列满丢失的消息数
      .rx_overrun_count=, //因接收buf(64Byte)满而丢失的消息数
      .arb_lost_count=,   //仲裁失败计数
      .bus_error_count=};//总线错误计数
    }
 */
void consoleTwaiStatus(int type) {

  // 获取状态
  twai_status_info_t status_info;
  twai_get_status_info(&status_info);

  if(type == 3) {
    ESP_LOGE("TWAI 状态", "state: %u  发送队列(msgs_to_tx): %lu  -接收队列(msgs_to_tx), %lu -发送错误计数(tx_error_counter): %lu  -接收错误计数(rx_error_counter): %lu  ", status_info.state, status_info.msgs_to_tx, status_info.msgs_to_rx, status_info.tx_error_counter, status_info.rx_error_counter);
    ESP_LOGE("TWAI 状态", "-发送失败计数(tx_failed_count): %lu  -接收失败计数(rx_missed_count): %lu -接收队列的溢出丢失数(rx_overrun_count): %lu -仲裁失败计数(arb_lost_count): %lu -总线错误计数(bus_error_count): %lu  \n", status_info.tx_failed_count, status_info.rx_missed_count,status_info.rx_overrun_count, status_info.arb_lost_count, status_info.bus_error_count);
  }
  else if(type == 2) {
    ESP_LOGW("TWAI 状态", "state: %u  发送队列(msgs_to_tx): %lu  -接收队列(msgs_to_tx), %lu -发送错误计数(tx_error_counter): %lu  -接收错误计数(rx_error_counter): %lu  ", status_info.state, status_info.msgs_to_tx, status_info.msgs_to_rx, status_info.tx_error_counter, status_info.rx_error_counter);
    ESP_LOGW("TWAI 状态", "-发送失败计数(tx_failed_count): %lu  -接收失败计数(rx_missed_count): %lu -接收队列的溢出丢失数(rx_overrun_count): %lu -仲裁失败计数(arb_lost_count): %lu -总线错误计数(bus_error_count): %lu  \n", status_info.tx_failed_count, status_info.rx_missed_count,status_info.rx_overrun_count, status_info.arb_lost_count, status_info.bus_error_count);
  }else {
    ESP_LOGI("TWAI 状态", "state: %u  发送队列(msgs_to_tx): %lu  -接收队列(msgs_to_tx), %lu -发送错误计数(tx_error_counter): %lu  -接收错误计数(rx_error_counter): %lu  ", status_info.state, status_info.msgs_to_tx, status_info.msgs_to_rx, status_info.tx_error_counter, status_info.rx_error_counter);
    ESP_LOGI("TWAI 状态", "-发送失败计数(tx_failed_count): %lu  -接收失败计数(rx_missed_count): %lu -接收队列的溢出丢失数(rx_overrun_count): %lu -仲裁失败计数(arb_lost_count): %lu -总线错误计数(bus_error_count): %lu  \n", status_info.tx_failed_count, status_info.rx_missed_count,status_info.rx_overrun_count, status_info.arb_lost_count, status_info.bus_error_count);
  }
}


/**
 * @description 发送can数据
    // 配置要传输的报文
    twai_message_t message = {
        // 设置报文类型及格式
        .extd = 1,              // 标准格式或是扩展格式
        .rtr = 0,               // 数据帧或是远程传输请求帧
        .ss = 0,                // 报文是否为单次发送（即，在报错时不重复发送）
        .self = 0,              // 报文是否为自收发（回环）
        .dlc_non_comp = 0,      // 数据长度代码小于 8
        // 报文 ID 及有效载荷
        .identifier = 0xAAAA,
        .data_length_code = 4,
        .data = {0, 1, 2, 3},
    };
 */
void emitMsg(long unsigned int id,  uint8_t dataArr[]) {
  twai_message_t msg = { .extd = 1, .identifier = id, .data_length_code = 8, 
  // .ss = 1 
  };

  // printf("emitMsg 帧 frameID= %lu 数组：", id);
  for(int i = 0; i < 8; i++) {
    msg.data[i] = dataArr[i];
    // printf("%hhu ", dataArr[i]);
  }

  // esp_err_t res = twai_transmit(&msg, portMAX_DELAY);
  twai_transmit(&msg, portMAX_DELAY);


  // if(res) {
  //   ESP_LOGE("TWAI 发送", "%x, -- %s", res, esp_err_to_name(res));
  //   // 控制台打印tawi状态
  //   consoleTwaiStatus(3);

  //   // 暂停	
  //   // twai_stop();
  //   // 遇到错误就卸载，重新安装
  //   // ESP_ERROR_CHECK(twai_driver_uninstall());
  //   // startTwai();
 
  //   // 发送错误后恢复总线 
  //   twai_initiate_recovery();
  //   twai_start();
  //   ESP_LOGW("TWAI 重启", "重启" );

  //   // twai_transmit(&msg, pdMS_TO_TICKS(500));
  //   // // 重发该消息
  //   // if (twai_transmit(&msg, pdMS_TO_TICKS(1000)) == ESP_OK) {
  //   //     printf("msg queued for transmission\n");
  //   // } else {
  //   //     printf("Failed to queue msg for transmission\n");
  //   //     // 再次重发该消息
  //   //     twai_transmit(&msg, pdMS_TO_TICKS(1000));
  //   // }
  // }else {
  //    // 获取状态
  //   // twai_status_info_t status_info;
  //   // twai_get_status_info(&status_info);
  //   // ESP_LOGI("TWAI 状态", "state: %u ---tx_error_counter: %lu ---rx_error_counter: %lu", status_info.state, status_info.tx_error_counter, status_info.rx_error_counter);
  //   consoleTwaiStatus(0);
  // }      
  
  // vTaskDelay(pdMS_TO_TICKS(20)); 
  vTaskDelay(pdMS_TO_TICKS(1)); 
}
 
/**
 * @description 接收报文
 */
void receive_msg(void *arg) { // 发送相同的消息时，好像有时会丢失
  (void)arg;
  vTaskDelay(pdMS_TO_TICKS(500));
  printf("开始接收报文 receive_msg\n");
  while(true) { // FreeRTOS: FreeRTOS Task "TWAI_rx" should not return, Aborting now! 这个函数应该要死循环，不然报错
    twai_message_t rx_msg;
    twai_receive(&rx_msg, portMAX_DELAY);
    ESP_LOGW(EXAMPLE_TAG, "--接收接收到can信号: %lu", rx_msg.identifier);

    CyberGear_Parse(rx_msg.identifier, rx_msg.data, &cur_motor_state);
    
    int messageType = (rx_msg.identifier >> 24) & 0xFF;

    /// 电机反馈帧的消息类型2时，将电机实时状态存入全局变量 joint_states 数组中
    if(messageType == 2) {
      joint_states[cur_motor_state.motor_id - 21].position = cur_motor_state.position;
      joint_states[cur_motor_state.motor_id - 21].speed = cur_motor_state.speed;
      joint_states[cur_motor_state.motor_id - 21].torque = cur_motor_state.torque;
      joint_states[cur_motor_state.motor_id - 21].temperature = cur_motor_state.temperature;
      joint_states[cur_motor_state.motor_id - 21].error_code = cur_motor_state.error_code;
    }


    uint8_t notify_data[12];

    // printf("帧内容 : ");
    for (int i = 0; i < 12; ++i) {
      if(i < 4) {
        notify_data[i] = (rx_msg.identifier >> (8 * (3 - i))) & 0xff;
      } else {
        // printf(" 0x%02X", rx_msg.data[i - 4]);
        notify_data[i] = rx_msg.data[i - 4];
      }
    }
    // printf("\n");

    /// 力矩模式： 将六个关节的位置信息返回给上位机，
    /// 如果有6个关节，那么此处可能回接收到六次can信息，那么返回6次关节信息给上位机时不合适的，容易数据爆炸
    /// 所以在此需要节流函数，每1秒向上位机返回一次关节数据
    if(MOTOR_RUN_MODE == 3) {
      // printf("MOTOR_RUN_MODE == 3, 发送关节位置数据给上位机\n");
      // if (throttle_should_fire(&g_last_joint_report_tick, 1000)) {
      //   float floats[7];
      //   floats[0] = 3.0f;
      //   for (int i = 1; i < 7; i++) {
      //       floats[i] = joint_states[i - 1].position;
      //   }

      //   uint8_t bytes[sizeof(floats)];
      //   memcpy(bytes, floats, sizeof(floats));
      //   printf("发送的数据: ");
      //   for(int i = 0; i < 7; i++) {
      //     printf(" %f", floats[i]);
      //   }
      //   printf("\n");
      //   printf("发送的byte数据: ");
      //   for(int i = 0; i < sizeof(bytes); i++) {
      //     printf(" 0x%02X", bytes[i]);
      //   }
      //   printf("\n");
      //   float out[7];
      //   memcpy(out, bytes, sizeof(out));
      //   printf("发送的unit8_t数据反解: ");
      //   for(int i = 0; i < 7; i++) {
      //     printf(" %f", out[i]);
      //   }
      //   printf("\n");

      //   ble_notify_data(bytes, sizeof(bytes));
      // }
    }else {
      ble_notify_data(notify_data, sizeof(notify_data));
    }

  }
}

void ctrl_task(void *arg)
{
    twai_reconfigure_alerts(TWAI_ALERT_ABOVE_ERR_WARN | TWAI_ALERT_ERR_PASS | TWAI_ALERT_BUS_OFF | TWAI_ALERT_ARB_LOST | TWAI_ALERT_ERR_ACTIVE | TWAI_ALERT_RECOVERY_IN_PROGRESS | TWAI_ALERT_ABOVE_ERR_WARN, NULL);

    while (true) {
        uint32_t alerts;
        twai_read_alerts(&alerts, portMAX_DELAY);
        if(alerts) {
          switch(alerts) {
            case TWAI_ALERT_TX_IDLE: 
              printf("队列中无待传输报文 TWAI_ALERT_TX_IDLE \n");
              break;

            case TWAI_ALERT_TX_SUCCESS: 
              printf("上一次传输成功 TWAI_ALERT_TX_SUCCESS \n");
              break;

            case TWAI_ALERT_RX_DATA: 
              printf("收到一帧数据并添加到RX队列 TWAI_ALERT_RX_DATA \n");
              break;
            
            case TWAI_ALERT_BELOW_ERR_WARN: 
              printf("两个错误计数器都低于错误报警限制 TWAI_ALERT_BELOW_ERR_WARN \n");
              break;

            case TWAI_ALERT_ERR_ACTIVE: 
              printf("TWAI 控制器已进入主动错误状态 TWAI_ALERT_ERR_ACTIVE \n");
              break;

            case TWAI_ALERT_RECOVERY_IN_PROGRESS: 
              printf("TWAI控制器正在进行离线恢复 TWAI_ALERT_RECOVERY_IN_PROGRESS  \n");
              break;

            case TWAI_ALERT_BUS_RECOVERED: 
              printf("TWAI 控制器已成功完成离线恢复 TWAI_ALERT_BUS_RECOVERED  \n");
              break;
            
            case TWAI_ALERT_ARB_LOST: 
              printf("TWAI 上一次传输丢失仲裁 TWAI_ALERT_ARB_LOST  \n");
              break;

            case TWAI_ALERT_ABOVE_ERR_WARN: 
              printf("TWAI 有错误计数器超过了错误报警限制 TWAI_ALERT_ABOVE_ERR_WARN  \n");
              break;

            case TWAI_ALERT_BUS_ERROR: 
              printf("TWAI 总线上发生了（位、填充、CRC、格式、ACK）错误 TWAI_ALERT_BUS_ERROR  \n");
              break;

            case TWAI_ALERT_TX_FAILED: 
              printf("TWAI 上一次传输失败 TWAI_ALERT_TX_FAILED \n");
              break;

            case TWAI_ALERT_RX_QUEUE_FULL: 
              printf("TWAI RX 队列已满，接收的帧丢失 TWAI_ALERT_RX_QUEUE_FULL  \n");
              break;
            
            case TWAI_ALERT_ERR_PASS: 
              printf("TWAI 控制器已进入被动错误状态 TWAI_ALERT_ERR_PASS  \n");
              break;

            case TWAI_ALERT_BUS_OFF: 
              printf("离线条件已触发，TWAI 控制器无法干扰总线 TWAI_ALERT_BUS_OFF \n");
              break;

            default: 
              break;
          }
        }
    }

}

/**
 * @description 测试周期性发送报文
 */
void recycle_transmit_msg() {
    long unsigned int id = 0x1A000000; //emitMsg
    uint8_t data[8] = {0x05, 0x70, 0x00, 0x00, 0x07, 0x00, 0x7f, 0xff};
    // long unsigned int index = 0x1A000000;
    while(true) {
      id++;
      // 发送twai报文
      emitMsg(id, data);
      // twai_transmit(&ping_message, portMAX_DELAY);
      // ESP_LOGI(EXAMPLE_TAG, "发送报文: %lu", ping_message.identifier);
      vTaskDelay(pdMS_TO_TICKS(3000));
    }    
} 


// void app_main() {
//     startTwai();
//     consoleTwaiStatus(1);
//     xTaskCreatePinnedToCore(receive_msg, "TWAI_rx", 4096, NULL, 7, NULL, tskNO_AFFINITY);
//     // xTaskCreatePinnedToCore(recycle_transmit_msg, "TWAI_tx", 4096, NULL, 10, NULL, tskNO_AFFINITY);
// }




