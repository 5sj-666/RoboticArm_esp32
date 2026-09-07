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
#include "ble.h"
#include "twai.h"
#include "./cybergear/encoder.h"
#include "./cybergear/context.h"
#include "custom_global_var.h"

extern int MOTOR_RUN_MODE;

#define GATTS_TAG "GATTS_DEMO"

// --- 定时任务
static TaskHandle_t g_timer_handle = NULL;

static void timer_task(void *arg)
{
    while (1) {
      
      float floats[7];
      floats[0] = 3.0f;
      for (int i = 1; i < 7; i++) {
          floats[i] = joint_states[i - 1].position;
      }
      printf("力矩模式定时发送关节角度:");
      for(int i = 0; i < 7; i++) {
        printf(" %f", floats[i]);
      }
      printf("\n");


      uint8_t bytes[sizeof(floats)];
      memcpy(bytes, floats, sizeof(floats));
      // printf("发送的数据: ");
      // for(int i = 0; i < 7; i++) {
      //   printf(" %f", floats[i]);
      // }
      // printf("\n");
      // printf("发送的byte数据: ");
      // for(int i = 0; i < sizeof(bytes); i++) {
      //   printf(" 0x%02X", bytes[i]);
      // }
      // printf("\n");
      // float out[7];
      // memcpy(out, bytes, sizeof(out));
      // printf("发送的unit8_t数据反解: ");
      // for(int i = 0; i < 7; i++) {
      //   printf(" %f", out[i]);
      // }
      // printf("\n");

      ble_notify_data(bytes, sizeof(bytes));
      
      vTaskDelay(pdMS_TO_TICKS(100));
    }
}

void start_timer(void)
{
    xTaskCreate(timer_task, "timer_task", 4096, NULL, 5, &g_timer_handle);
}

void stop_timer(void)
{
    if (g_timer_handle != NULL) {
        vTaskDelete(g_timer_handle);
        g_timer_handle = NULL;
    }
}
// ---定时任务结束


static void bytes_to_float_array(const uint8_t *src, float *dst, size_t float_count)
{
    for (size_t i = 0; i < float_count; i++) {
        uint8_t bytes[4];
        memcpy(bytes, src + i * 4, 4);

        // 这里按 little-endian 解释成 float
        uint32_t u = ((uint32_t)bytes[0]) |
                     ((uint32_t)bytes[1] << 8) |
                     ((uint32_t)bytes[2] << 16) |
                     ((uint32_t)bytes[3] << 24);

        float value = 0.0f;
        memcpy(&value, &u, sizeof(float));
        dst[i] = value;
    }
}

// static int bleState = 0; // 0: 未初始化, 1: 已初始化但未连接, 2: 已连接
// static int tawiState = 0; // 0: 未初始化, 1: 已初始化但未启动, 2: 已启动


/**
 * profile 结构体 
 */
struct gatts_profile_inst {
    esp_gatts_cb_t gatts_cb; 
    uint16_t gatts_if;  
    uint16_t app_id;  
    uint16_t conn_id;  
    uint16_t service_handle;  
    esp_gatt_srvc_id_t service_id;  
    uint16_t char_handle;  
    esp_bt_uuid_t char_uuid;  
    esp_gatt_perm_t perm;  
    esp_gatt_char_prop_t property;  
    uint16_t descr_handle;  
    esp_bt_uuid_t descr_uuid;  
};

static void gatts_profile_a_event_handler(esp_gatts_cb_event_t event, esp_gatt_if_t gatts_if, esp_ble_gatts_cb_param_t *param);

#define GATTS_SERVICE_UUID_TEST_A   0x00FF
#define GATTS_CHAR_UUID_TEST_A      0xFF01
// #define GATTS_DESCR_UUID_TEST_A     0x3333
#define GATTS_NUM_HANDLE_TEST_A     4


#define TEST_DEVICE_NAME            "ESP_GATTS_DEMO"
#define TEST_MANUFACTURER_DATA_LEN  17 

#define PROFILE_NUM 1
#define PROFILE_A_APP_ID 0

// QuinticTrajectory my_trj;
// // float q0 = 0.0f,   q1 = 1.57f;
// //     float v0 = 0.0f,   v1 = 0.0f;
// //     float acc0 = 0.0f, acc1 = 0.0f;
// //     float T = 1.0f;
// // 关节1 ~ 6  滑杠控制模式： 起始位置（需要赋值），起始速度为0，加速度为0，时间为2s， 
// QuinticTrajectory trj_21;
// QuinticTrajectory trj_22;
// QuinticTrajectory trj_23;
// QuinticTrajectory trj_24;
// QuinticTrajectory trj_25;
// QuinticTrajectory trj_26;

// 设置全局信号量，core2每次循环都读取信号量，以判断是否需要执行
// static int CONTROL_MODE = 1; // 0: idle状态  1：slider滑杆操作  2：关键帧操作
// static int CONTROL_STATE = 0; // 0: idle  1： runing 2：pause  3：error
// static int MOTOR_MODE = 0; // 0: 力矩模式 1. 速度模式 2. 位置模式 3：运控模式



static void numToUint8Array(float num, uint8_t arr[4]) {
    union {
        float f;
        uint8_t bytes[4];
    } u;
    u.f = num;

    for (int i = 0; i < 4; i++) {
        arr[i] = u.bytes[i];
    }
}

/* One gatt-based profile one app_id and one gatts_if, this array will store the gatts_if returned by ESP_GATTS_REG_EVT */
/* profile数组 */
static struct gatts_profile_inst gl_profile_tab[PROFILE_NUM] = {
    [PROFILE_A_APP_ID] = {
        .gatts_cb = gatts_profile_a_event_handler,
        .gatts_if = ESP_GATT_IF_NONE,       /* Not get the gatt_if, so initial is ESP_GATT_IF_NONE */
    },
    // 需要注册其他profile 往下加就可以了, 并且增加PROFILE_NUM
    // [PROFILE_B_APP_ID] = {
    //     .gatts_cb = gatts_profile_b_event_handler,                   /* This demo does not implement, similar as profile A */
    //     .gatts_if = ESP_GATT_IF_NONE,       /* Not get the gatt_if, so initial is ESP_GATT_IF_NONE */
    // },
};

/**
 * gatt(GATT (Generic Attribute Profile) )事件处理
 */
static void gatts_event_handler(esp_gatts_cb_event_t event, esp_gatt_if_t gatts_if, esp_ble_gatts_cb_param_t *param)
{
    /* If event is register event, store the gatts_if for each profile */
    /* 注册profile */
    if (event == ESP_GATTS_REG_EVT) {
        if (param->reg.status == ESP_GATT_OK) {
            gl_profile_tab[param->reg.app_id].gatts_if = gatts_if;
        } else {
            ESP_LOGE(GATTS_TAG, "gatts_event_handler配置失败 Reg app failed, app_id %04x, status %d",
                    param->reg.app_id,
                    param->reg.status);
            return;
        }
    }

    /* If the gatts_if equal to profile A, call profile A cb handler,
     * so here call each profile's callback */
    do {
        int idx;
        for (idx = 0; idx < PROFILE_NUM; idx++) {
            if (gatts_if == ESP_GATT_IF_NONE || /* ESP_GATT_IF_NONE, not specify a certain gatt_if, need to call every profile cb function */
                    gatts_if == gl_profile_tab[idx].gatts_if) {
                if (gl_profile_tab[idx].gatts_cb) {
                    gl_profile_tab[idx].gatts_cb(event, gatts_if, param);
                }
            }
        }
    } while (0);
}


// #define GATTS_DEMO_CHAR_VAL_LEN_MAX 0x40

// #define PREPARE_BUF_MAX_SIZE 1024 // 蓝牙一次性传输超出23字节长度时，在此暂时用不到

static uint8_t char1_str[] = {0x11,0x22,0x33};
static esp_gatt_char_prop_t a_property = 0;


static esp_attr_value_t gatts_demo_char1_val =
{
    // .attr_max_len = GATTS_DEMO_CHAR_VAL_LEN_MAX,
    .attr_max_len = 0x40,
    .attr_len     = sizeof(char1_str),
    .attr_value   = char1_str,
};

static uint8_t adv_config_done = 0;
#define adv_config_flag      (1 << 0)
#define scan_rsp_config_flag (1 << 1)

// // 如果定义了自定义的蓝牙广播数据, 则条件编译以下变量
// #ifdef CONFIG_SET_RAW_ADV_DATA
// static uint8_t raw_adv_data[] = {
//         0x02, 0x01, 0x06,                  // Length 2, Data Type 1 (Flags), Data 1 (LE General Discoverable Mode, BR/EDR Not Supported)
//         0x02, 0x0a, 0xeb,                  // Length 2, Data Type 10 (TX power leve), Data 2 (-21)
//         0x03, 0x03, 0xab, 0xcd,            // Length 3, Data Type 3 (Complete 16-bit Service UUIDs), Data 3 (UUID)
// };
// static uint8_t raw_scan_rsp_data[] = {     // Length 15, Data Type 9 (Complete Local Name), Data 1 (ESP_GATTS_DEMO)
//         0x0f, 0x09, 0x45, 0x53, 0x50, 0x5f, 0x47, 0x41, 0x54, 0x54, 0x53, 0x5f, 0x44,
//         0x45, 0x4d, 0x4f
// };
// // 否则编译以下默认变量
// #else
static uint8_t adv_service_uuid128[32] = {
    /* LSB <--------------------------------------------------------------------------------> MSB */
    //first uuid, 16bit, [12],[13] is the value
    0xfb, 0x34, 0x9b, 0x5f, 0x80, 0x00, 0x00, 0x80, 0x00, 0x10, 0x00, 0x00, 0xEE, 0x00, 0x00, 0x00,
    //second uuid, 32bit, [12], [13], [14], [15] is the value
    0xfb, 0x34, 0x9b, 0x5f, 0x80, 0x00, 0x00, 0x80, 0x00, 0x10, 0x00, 0x00, 0xFF, 0x00, 0x00, 0x00,
};


// typedef struct {
//     bool set_scan_rsp;            /*!< Set this advertising data as scan response or not*/
//     bool include_name;            /*!< Advertising data include device name or not */
//     bool include_txpower;         /*!< Advertising data include TX power */
//     int min_interval;             /*!< Advertising data show slave preferred connection min interval */
//     int max_interval;             /*!< Advertising data show slave preferred connection max interval */
//     int appearance;               /*!< External appearance of device */
//     uint16_t manufacturer_len;    /*!< Manufacturer data length */
//     uint8_t *p_manufacturer_data; /*!< Manufacturer data point */
//     uint16_t service_data_len;    /*!< Service data length */
//     uint8_t *p_service_data;      /*!< Service data point */
//     uint16_t service_uuid_len;    /*!< Service uuid length */
//     uint8_t *p_service_uuid;      /*!< Service uuid array point */
//     uint8_t flag;                 /*!< Advertising flag of discovery mode, see BLE_ADV_DATA_FLAG detail */
// } esp_ble_adv_data_t;  // 定义的广播结构体

// The length of adv data must be less than 31 bytes
//static uint8_t test_manufacturer[TEST_MANUFACTURER_DATA_LEN] =  {0x12, 0x23, 0x45, 0x56};
//adv data  广播的默认数据
static esp_ble_adv_data_t adv_data = {
    .set_scan_rsp = false,
    .include_name = true,
    .include_txpower = false,
    // 从机连接的最小连接间隔 0x0006 * 1.25ms = 7.5ms    slave connection min interval, Time = min_interval * 1.25 msec
    .min_interval = 0x0006, 
    // 从机连接的最大连接间隔 0x0010 * 1.25ms = 16 * 1.25 = 20ms   slave connection max interval, Time = max_interval * 1.25 msec
    .max_interval = 0x000A, 
    .appearance = 0x00,
    .manufacturer_len = 0, //TEST_MANUFACTURER_DATA_LEN,
    .p_manufacturer_data =  NULL, //&test_manufacturer[0],
    .service_data_len = 0,
    .p_service_data = NULL,
    .service_uuid_len = sizeof(adv_service_uuid128),
    .p_service_uuid = adv_service_uuid128,
    .flag = (ESP_BLE_ADV_FLAG_GEN_DISC | ESP_BLE_ADV_FLAG_BREDR_NOT_SPT),
};
// scan response data
static esp_ble_adv_data_t scan_rsp_data = {
    .set_scan_rsp = true,
    .include_name = true,
    .include_txpower = true,
    //.min_interval = 0x0006,
    //.max_interval = 0x0010,
    .appearance = 0x00,
    .manufacturer_len = 0, //TEST_MANUFACTURER_DATA_LEN,
    .p_manufacturer_data =  NULL, //&test_manufacturer[0],
    .service_data_len = 0,
    .p_service_data = NULL,
    .service_uuid_len = sizeof(adv_service_uuid128),
    .p_service_uuid = adv_service_uuid128,
    .flag = (ESP_BLE_ADV_FLAG_GEN_DISC | ESP_BLE_ADV_FLAG_BREDR_NOT_SPT),
};

// #endif 
// 广告参数初始化如下：
static esp_ble_adv_params_t adv_params = {
    .adv_int_min        = 0x20,
    .adv_int_max        = 0x40,
    .adv_type           = ADV_TYPE_IND,
    .own_addr_type      = BLE_ADDR_TYPE_PUBLIC,
    .channel_map        = ADV_CHNL_ALL,
    .adv_filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY,
};

//
static void gap_event_handler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param)
{
    switch (event) {
// #ifdef CONFIG_SET_RAW_ADV_DATA
//     case ESP_GAP_BLE_ADV_DATA_RAW_SET_COMPLETE_EVT:
//         adv_config_done &= (~adv_config_flag);
//         if (adv_config_done==0){
//             esp_ble_gap_start_advertising(&adv_params);
//         }
//         break;
//     case ESP_GAP_BLE_SCAN_RSP_DATA_RAW_SET_COMPLETE_EVT:
//         adv_config_done &= (~scan_rsp_config_flag);
//         if (adv_config_done==0){
//             esp_ble_gap_start_advertising(&adv_params);
//         }
//         break;
// #else
    case ESP_GAP_BLE_ADV_DATA_SET_COMPLETE_EVT:
        adv_config_done &= (~adv_config_flag);
        if (adv_config_done == 0){
            esp_ble_gap_start_advertising(&adv_params);
        }
        break;
    case ESP_GAP_BLE_SCAN_RSP_DATA_SET_COMPLETE_EVT:
        adv_config_done &= (~scan_rsp_config_flag);
        if (adv_config_done == 0){
            esp_ble_gap_start_advertising(&adv_params);
        }
        break;
// #endif
    // 广播开始
    case ESP_GAP_BLE_ADV_START_COMPLETE_EVT:
        //advertising start complete event to indicate advertising start successfully or failed
        if (param->adv_start_cmpl.status != ESP_BT_STATUS_SUCCESS) {
            ESP_LOGE(GATTS_TAG, "Advertising start failed");
        }
        break;
        // 广播暂停
    case ESP_GAP_BLE_ADV_STOP_COMPLETE_EVT:
        if (param->adv_stop_cmpl.status != ESP_BT_STATUS_SUCCESS) {
            ESP_LOGE(GATTS_TAG, "Advertising stop failed");
        } else {
            ESP_LOGI(GATTS_TAG, "Stop adv successfully");
        }
        break;
    // 广播升级
    case ESP_GAP_BLE_UPDATE_CONN_PARAMS_EVT:
         ESP_LOGI(GATTS_TAG, "update connection params status = %d, min_int = %d, max_int = %d,conn_int = %d,latency = %d, timeout = %d",
                  param->update_conn_params.status,
                  param->update_conn_params.min_int,
                  param->update_conn_params.max_int,
                  param->update_conn_params.conn_int,
                  param->update_conn_params.latency,
                  param->update_conn_params.timeout);
        break;
    default:
        break;
    }
}


// int newest_con_id = 0;

static void gatts_profile_a_event_handler(esp_gatts_cb_event_t event, esp_gatt_if_t gatts_if, esp_ble_gatts_cb_param_t *param) {
    // ESP_LOGI(GATTS_TAG,"a服务的事件函数处理");

    switch (event) {
    case ESP_GATTS_REG_EVT:
        ESP_LOGI(GATTS_TAG, "蓝牙配置REGISTER_APP_EVT, status %d, app_id %d", param->reg.status, param->reg.app_id);
        gl_profile_tab[PROFILE_A_APP_ID].service_id.is_primary = true;
        gl_profile_tab[PROFILE_A_APP_ID].service_id.id.inst_id = 0x00;
        gl_profile_tab[PROFILE_A_APP_ID].service_id.id.uuid.len = ESP_UUID_LEN_16;
        gl_profile_tab[PROFILE_A_APP_ID].service_id.id.uuid.uuid.uuid16 = GATTS_SERVICE_UUID_TEST_A;

        esp_err_t set_dev_name_ret = esp_ble_gap_set_device_name(TEST_DEVICE_NAME);
        if (set_dev_name_ret){
            ESP_LOGE(GATTS_TAG, "set device name failed, error code = %x", set_dev_name_ret);
        }
// #ifdef CONFIG_SET_RAW_ADV_DATA  // 自定义广告
//         esp_err_t raw_adv_ret = esp_ble_gap_config_adv_data_raw(raw_adv_data, sizeof(raw_adv_data));
//         if (raw_adv_ret){
//             ESP_LOGE(GATTS_TAG, "config raw adv data failed, error code = %x ", raw_adv_ret);
//         }
//         adv_config_done |= adv_config_flag;
//         esp_err_t raw_scan_ret = esp_ble_gap_config_scan_rsp_data_raw(raw_scan_rsp_data, sizeof(raw_scan_rsp_data));
//         if (raw_scan_ret){
//             ESP_LOGE(GATTS_TAG, "config raw scan rsp data failed, error code = %x", raw_scan_ret);
//         }
//         adv_config_done |= scan_rsp_config_flag;
// #else
        //config adv data
        esp_err_t ret = esp_ble_gap_config_adv_data(&adv_data);
        if (ret){
            ESP_LOGE(GATTS_TAG, "config adv data failed, error code = %x", ret);
        }
        adv_config_done |= adv_config_flag;
        //config scan response data
        ret = esp_ble_gap_config_adv_data(&scan_rsp_data);
        if (ret){
            ESP_LOGE(GATTS_TAG, "config scan response data failed, error code = %x", ret);
        }
        adv_config_done |= scan_rsp_config_flag;

// #endif
        esp_ble_gatts_create_service(gatts_if, &gl_profile_tab[PROFILE_A_APP_ID].service_id, GATTS_NUM_HANDLE_TEST_A);
        break;
    // gatt 读 事件
    case ESP_GATTS_READ_EVT: {
        ESP_LOGI(GATTS_TAG, "GATT_READ_EVT, conn_id %d, trans_id %" PRIu32 ", handle %d", param->read.conn_id, param->read.trans_id, param->read.handle);
        // 虚拟数据
        esp_gatt_rsp_t rsp;
        memset(&rsp, 0, sizeof(esp_gatt_rsp_t));
        rsp.attr_value.handle = param->read.handle;
        rsp.attr_value.len = 4;
        rsp.attr_value.value[0] = 0xde;
        rsp.attr_value.value[1] = 0xed;
        rsp.attr_value.value[2] = 0xbe;
        rsp.attr_value.value[3] = 0xef;
        esp_ble_gatts_send_response(gatts_if, param->read.conn_id, param->read.trans_id,
                                    ESP_GATT_OK, &rsp);
        break;
    }
    case ESP_GATTS_WRITE_EVT: {
        // ESP_LOGI(GATTS_TAG, "蓝牙写入事件 GATT_WRITE_EVT, conn_id %d, trans_id %" PRIu32 ", handle %d", param->write.conn_id, param->write.trans_id, param->write.handle);
        esp_gatt_status_t status = ESP_GATT_OK;

        // ESP_LOGW(GATTS_TAG, "GATT_WRITE_EVT, value len %d, value :", param->write.len);
        esp_log_buffer_hex(GATTS_TAG, param->write.value, param->write.len);

        printf("蓝牙写入数据长度: %d \n", param->write.len);
        // for(int i = 0; i < param->write.len; i++) {
        //   printf("遍历蓝牙%d值: %d", i, param->write.value[i]);
        // }

        // 关键：接收写入数据
        uint8_t *data = param->write.value;
        uint16_t len = param->write.len;


        /// 对接收到的数据进行区别:
        /// 数据长度为1的话，更改模式：[0: 运控模式 1: 位置模式 2: 速度模式 3: 电流/力矩模式], 速度模式暂时用不到
        /// 4. 读取当前电机信息
        if(len == 1) {
          if(param->write.value[0] == 3) {
            printf("进入力矩模式 \n");
            /// 1. 将全局的模式变量设置为电流模式
            MOTOR_RUN_MODE = 3;
            /// 2. 发送使能指令,runmode改为3
            /// 3. 将twai反馈的实时电机信息返回给上位机。 上位机将力矩信息返回回来
            /// 4. 持续获取力矩信息（[3, 六个力矩信息]）
            /// 5. 将力矩信息通过tawi发送电机（设置最大的力矩限额）

            /// 21 ~ 26是电机id
            for(int i = 21; i <= 26; i++) {
              CAN_Frame_t enableCmd = motor_enable(i, 255);
              emitMsg(enableCmd.can_id, enableCmd.data);
              printf("ble 力矩: 使能");
              CAN_Frame_t runModeCmd = motor_set_runmode(i, 25, 3);
              emitMsg(runModeCmd.can_id, runModeCmd.data);
              printf("ble 力矩: runModeCmd");
            }

            start_timer();
          }else {
            stop_timer();
          }
        }

        /// 数组为7 ，第一个为指令区分，2-6是力矩数据
        if(len == 28) {
          float data[len / sizeof(float)];
          bytes_to_float_array(param->write.value, data, len / sizeof(float));
          /// 将蓝牙接收到的unit8数组转为float
          

          printf("len==7, data[0] = %f , data[1] = %f, data[2] = %f, data[3] = %f, data[4] = %f, data[5] = %f, data[6] = %f \n", data[0], data[1], data[2], data[3], data[4], data[5], data[6]);

          if((int)data[0] == 3) {
            printf("设置力矩指令函数 \n");
            for(int i = 21; i <= 26; i++) {
              /// 发送力矩指令
              float iq = 0.0;
              if(i == 20) {
                // iq = -data[i - 20] / 0.522;
                iq = -data[i - 20] / 0.7;
              } else {
                iq = data[i - 20] / 0.7;
              }

              CAN_Frame_t frame_iq = write_param(i, 255, PARAM_IQ_REF, iq);
              emitMsg(frame_iq.can_id, frame_iq.data); 
            }
            printf("---设置力矩完成--- \n");
          }
             

        }


        if(len == 48) { // 48字节数据 发送的数组（float数组是12个长度），六个关节的位置和速度，
          // 计算 float 个数
          int float_count = len / sizeof(float);

          // printf("Received %d float(s):\n", float_count);
          float *floats = (float *)data;  // 直接转换为 float 指针

          for (int i = 0; i < float_count; i+=2) {
             
              float location = floats[i];       // 位置，弧度
              float speed = floats[i + 1];      // 速度，弧度每秒
              // int run_mode = 1;
              int motorId = i / 2 + 21;          // 电机ID，从22开始

              // printf("蓝牙接收到的数组 motorId[%d] joint[%d] 位置= %f _ _ 速度%f \n", motorId, i/2 + 1, floats[i], floats[i+1]);


              if (speed == 0) {
                  continue;
              }
              
              unsigned int frameId = 0x12 << 24 | 0x00 << 16 | 0xfd << 8 | motorId;

              // runModeCmd
              // uint8_t runModeCmd[12] = {0x12, 0x00, 0xfd, motorId, 0x05, 0x70, 0x00, 0x00, run_mode, 0x00, 0x00, 0x00};
              uint8_t runModeCmd[8] = {0x05, 0x70, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00};


              // speedCmd
              // uint8_t speedCmd[12] = {0x12, 0x00, 0xfd, motorId, 0x17, 0x70, 0x00, 0x00};
              uint8_t speedCmd[8] = {0x17, 0x70, 0x00, 0x00};
              uint8_t speedArr[4];
              numToUint8Array(speed, speedArr);
              memcpy(&speedCmd[4], speedArr, 4);

              // callbackFunc(speedCmd, 12);

              // locRefCmd
              // uint8_t locRefCmd[12] = {0x12, 0x00, 0xfd, motorId, 0x16, 0x70, 0x00, 0x00};
              uint8_t locRefCmd[8] = {0x16, 0x70, 0x00, 0x00};

              uint8_t locArr[4];
              numToUint8Array(location, locArr);
              memcpy(&locRefCmd[4], locArr, 4);
              // callbackFunc(locRefCmd, 12);
            
              emitMsg(frameId, runModeCmd);
              // 🌟 关键：加一点延时，避免总线过载
              vTaskDelay(pdMS_TO_TICKS(1)); // 延时 1ms，安全！
              emitMsg(frameId, speedCmd);
              // 🌟 关键：加一点延时，避免总线过载
              vTaskDelay(pdMS_TO_TICKS(1)); // 延时 1ms，安全！
              emitMsg(frameId, locRefCmd);
              // 🌟 关键：加一点延时，避免总线过载
              vTaskDelay(pdMS_TO_TICKS(1)); // 延时 1ms，安全！

          }
        }else if(len == 12) { // 发送的是单条指令（暂时如此）
          // 将接收到的蓝牙数据做处理，提取出想要格式的帧id和帧数据
          unsigned int frameId = 0;
          uint8_t frameData[8];
          for(int i = 0; i < param->write.len; i++) {
            // printf("遍历蓝牙%d值: %d", i, param->write.value[i]);
            if(i < 4) {
              frameId = frameId * 16 * 16 + param->write.value[i];
              // ESP_LOGI(GATTS_TAG, "----蓝牙 16进制 转换帧id:  %u", frameId);
            }else {
              frameData[i - 4] = param->write.value[i];
            }
          }
          printf("frameId%u值: %hhu, --- %hhu  \n", frameId, frameData[0], frameData[7]);

          // printf("in app_main the min free stack size is %ld \r\n", (int32_t)uxTaskGetStackHighWaterMark(NULL));
          ESP_LOGI(EXAMPLE_TAG, "-----发送can数据指令------");
          // unsigned int testId = 0x0300FD15;
          // int testArr[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
          emitMsg(frameId, frameData);
          ESP_LOGI(EXAMPLE_TAG, "-----发送can数据指令结束-----");
         }
        

        // // 测试通知
        // uint8_t notify_data[8];
        // for (int i = 0; i < 8; ++i) {
        //     notify_data[i] = frameData[i];
        // }

        // esp_ble_gatts_send_indicate(gl_profile_tab[PROFILE_A_APP_ID].gatts_if, gl_profile_tab[PROFILE_A_APP_ID].conn_id, gl_profile_tab[PROFILE_A_APP_ID].char_handle,
        //                     sizeof(notify_data), notify_data, false);



        // 客户端的请求是需要需要回复时候
        if(param->write.need_rsp) {
          // 向 GATT 客户端发送指示或通知。将参数 need_confirm 设置为 false 将发送通知，否则为指示。注意：指示或通知数据的大小需要小于 MTU 大小，请参阅“esp_ble_gattc_send_mtu_req”。
          // 参数
          // gatts_if -- [输入] GATT 服务器访问接口
          // conn_id -- [输入] - 要指示的连接 id。
          // attr_handle —— [输入] ——需要指示的属性句柄。
          // value_len —— [输入] ——表示值的长度。
          // value —— [输入]要指示的值。
          // need_confirm -- [输入] - 是否需要确认。false 发送 GATT 通知，true 发送 GATT 指示。
          // 返回
          // ESP_OK ：成功
          // 其他：失败
          // esp_ble_gatts_send_indicate(gatts_if, param->write.conn_id, gl_profile_tab[PROFILE_A_APP_ID].char_handle,
          //                         sizeof(notify_data), notify_data, false);
          esp_ble_gatts_send_response(gatts_if, param->write.conn_id, param->write.trans_id, status, NULL);
          // esp_ble_gatts_send_response(gatts_if, gl_profile_tab[PROFILE_A_APP_ID].conn_id, gl_profile_tab[PROFILE_A_APP_ID].char_handle, status, NULL);
        }
        
        // if (!param->write.is_prep){
            
        //     // receiveBleMsg(param);
        //     ESP_LOGI(GATTS_TAG, "GATT_WRITE_EVT, value len %d, value :", param->write.len);
        //     esp_log_buffer_hex(GATTS_TAG, param->write.value, param->write.len);
        //     ESP_LOGI(GATTS_TAG, "a服务的写入十六进制结束%d", param->write.len);

        //     // 将接收到的蓝牙数据做处理，提取出想要格式的帧id和帧数据
        //     unsigned int frameId = 0;
        //     int frameData[8];
        //     for(int i = 0; i < param->write.len; i++) {
        //       printf("遍历蓝牙%d值: %d", i, param->write.value[i]);
        //       if(i < 4) {
        //         frameId = frameId * 16 * 16 + param->write.value[i];
        //         ESP_LOGI(GATTS_TAG, "----蓝牙 16进制 转换帧id:  %u", frameId);
        //       }else {
        //         frameData[i - 4] = param->write.value[i];
        //       }
        //     }
        //     printf("frameId%u值: %d, --- %d", frameId, frameData[0], frameData[7]);

        //     // printf("in app_main the min free stack size is %ld \r\n", (int32_t)uxTaskGetStackHighWaterMark(NULL));
        //     ESP_LOGI(EXAMPLE_TAG, "-----发送can数据指令------");
        //     // unsigned int testId = 0x0300FD15;
        //     // int testArr[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
        //     emitMsg(frameId, frameData);
        //     ESP_LOGI(EXAMPLE_TAG, "-----发送can数据指令结束-----");

        //     // // 发送通知
        //     // uint8_t notify_data[15];
        //     // for (int i = 0; i < sizeof(notify_data); ++i)
        //     // {
        //     //     notify_data[i] = i%0xff;
        //     // }
        //     // //the size of notify_data[] need less than MTU size

        //     // // 向 GATT 客户端发送指示或通知。将参数 need_confirm 设置为 false 将发送通知，否则为指示。注意：指示或通知数据的大小需要小于 MTU 大小，请参阅“esp_ble_gattc_send_mtu_req”。
        //     // // 参数
        //     // // gatts_if -- [输入] GATT 服务器访问接口
        //     // // conn_id -- [输入] - 要指示的连接 id。
        //     // // attr_handle —— [输入] ——需要指示的属性句柄。
        //     // // value_len —— [输入] ——表示值的长度。
        //     // // value —— [输入]要指示的值。
        //     // // need_confirm -- [输入] - 是否需要确认。false 发送 GATT 通知，true 发送 GATT 指示。
        //     // // 返回
        //     // // ESP_OK ：成功
        //     // // 其他：失败
        //     // esp_ble_gatts_send_indicate(gatts_if, param->write.conn_id, gl_profile_tab[PROFILE_A_APP_ID].char_handle,
        //     //                         sizeof(notify_data), notify_data, false);

        // }
        // 长特征值时候才会调用
        // // example_write_event_env(gatts_if, &a_prepare_write_env, param);
        // esp_ble_gatts_send_response(gatts_if, param->write.conn_id, param->write.trans_id, ESP_GATT_OK, NULL);
        break;
    }
    case ESP_GATTS_EXEC_WRITE_EVT:
        // ESP_LOGI(GATTS_TAG,"蓝牙执行写入ESP_GATTS_EXEC_WRITE_EVT");
        // esp_ble_gatts_send_response(gatts_if, param->write.conn_id, param->write.trans_id, ESP_GATT_OK, NULL);
        // example_exec_write_event_env(&a_prepare_write_env, param);
        ESP_LOGI(GATTS_TAG,"蓝牙执行写入事件 ESP_GATTS_EXEC_WRITE_EVT");
        break;
    case ESP_GATTS_MTU_EVT:
        ESP_LOGI(GATTS_TAG, "蓝牙MTU事件 ESP_GATTS_MTU_EVT, MTU %d", param->mtu.mtu);
        break;
    case ESP_GATTS_UNREG_EVT:
        ESP_LOGI(GATTS_TAG, "ESP_GATTS_UNREG_EVT");
        break;
    case ESP_GATTS_CREATE_EVT:
        ESP_LOGI(GATTS_TAG, "蓝牙GATTS创建  CREATE_SERVICE_EVT, status %d,  service_handle %d", param->create.status, param->create.service_handle);
        gl_profile_tab[PROFILE_A_APP_ID].service_handle = param->create.service_handle;
        gl_profile_tab[PROFILE_A_APP_ID].char_uuid.len = ESP_UUID_LEN_16;
        gl_profile_tab[PROFILE_A_APP_ID].char_uuid.uuid.uuid16 = GATTS_CHAR_UUID_TEST_A;

        esp_ble_gatts_start_service(gl_profile_tab[PROFILE_A_APP_ID].service_handle);
        a_property = ESP_GATT_CHAR_PROP_BIT_READ | ESP_GATT_CHAR_PROP_BIT_WRITE | ESP_GATT_CHAR_PROP_BIT_NOTIFY;
        esp_err_t add_char_ret = esp_ble_gatts_add_char(gl_profile_tab[PROFILE_A_APP_ID].service_handle, &gl_profile_tab[PROFILE_A_APP_ID].char_uuid,
                                                        ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE,
                                                        a_property,
                                                        &gatts_demo_char1_val, NULL);
        if (add_char_ret){
            ESP_LOGE(GATTS_TAG, "蓝牙 add char failed, error code =%x",add_char_ret);
        }
        break;
    case ESP_GATTS_ADD_INCL_SRVC_EVT:
        ESP_LOGI(GATTS_TAG,"蓝牙ESP_GATTS_ADD_INCL_SRVC_EVT");
        break;
    // service添加character
    case ESP_GATTS_ADD_CHAR_EVT: {
        uint16_t length = 0;
        const uint8_t *prf_char;

        ESP_LOGI(GATTS_TAG, "services添加character事件  ADD_CHAR_EVT, status %d,  attr_handle %d, service_handle %d",
                param->add_char.status, param->add_char.attr_handle, param->add_char.service_handle);
        gl_profile_tab[PROFILE_A_APP_ID].char_handle = param->add_char.attr_handle;
        gl_profile_tab[PROFILE_A_APP_ID].descr_uuid.len = ESP_UUID_LEN_16;
        gl_profile_tab[PROFILE_A_APP_ID].descr_uuid.uuid.uuid16 = ESP_GATT_UUID_CHAR_CLIENT_CONFIG;
        esp_err_t get_attr_ret = esp_ble_gatts_get_attr_value(param->add_char.attr_handle,  &length, &prf_char);
        if (get_attr_ret == ESP_FAIL){
            ESP_LOGE(GATTS_TAG, "services添加character失败  ILLEGAL HANDLE");
        }

        ESP_LOGI(GATTS_TAG, "services添加character成功 the gatts demo char length = %x", length);
        for(int i = 0; i < length; i++){
            ESP_LOGI(GATTS_TAG, "prf_char[%x] =%x",i,prf_char[i]);
        }
        // 添加character描述符，比如hadle，uuid， permit权限等
        esp_err_t add_descr_ret = esp_ble_gatts_add_char_descr(gl_profile_tab[PROFILE_A_APP_ID].service_handle, &gl_profile_tab[PROFILE_A_APP_ID].descr_uuid,
                                                                ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE, NULL, NULL);
        if (add_descr_ret){
            ESP_LOGE(GATTS_TAG, "services添加character失败 add char descr failed, error code =%x", add_descr_ret);
        }
        break;
    }
    // 添加character描述符
    case ESP_GATTS_ADD_CHAR_DESCR_EVT:
        gl_profile_tab[PROFILE_A_APP_ID].descr_handle = param->add_char_descr.attr_handle;
        ESP_LOGI(GATTS_TAG, "ADD_DESCR_EVT, status %d, attr_handle %d, service_handle %d",
                 param->add_char_descr.status, param->add_char_descr.attr_handle, param->add_char_descr.service_handle);
        break;
    // 删除事件
    case ESP_GATTS_DELETE_EVT:
        ESP_LOGI(GATTS_TAG, "ESP_GATTS_DELETE_EVT");
        break;
    // 服务开始事件
    case ESP_GATTS_START_EVT:
        ESP_LOGI(GATTS_TAG, "服务开始的回调事件 SERVICE_START_EVT, status %d, service_handle %d",
                 param->start.status, param->start.service_handle);
        break;
    // 服务暂停事件
    case ESP_GATTS_STOP_EVT:
        ESP_LOGI(GATTS_TAG, "ESP_GATTS_STOP_EVT");
        break;
     // 服务连接事件
    case ESP_GATTS_CONNECT_EVT: {
        // 
        esp_ble_conn_update_params_t conn_params = {0};
        memcpy(conn_params.bda, param->connect.remote_bda, sizeof(esp_bd_addr_t));
        /* For the IOS system, please reference the apple official documents about the ble connection parameters restrictions. */
        conn_params.latency = 0;
        conn_params.max_int = 0x20;    // max_int = 0x20*1.25ms = 40ms
        conn_params.min_int = 0x10;    // min_int = 0x10*1.25ms = 20ms
        conn_params.timeout = 400;    // timeout = 400*10ms = 4000ms
        ESP_LOGI(GATTS_TAG, "ESP_GATTS_CONNECT_EVT, conn_id %d, remote %02x:%02x:%02x:%02x:%02x:%02x:",
                 param->connect.conn_id,
                 param->connect.remote_bda[0], param->connect.remote_bda[1], param->connect.remote_bda[2],
                 param->connect.remote_bda[3], param->connect.remote_bda[4], param->connect.remote_bda[5]);
        gl_profile_tab[PROFILE_A_APP_ID].conn_id = param->connect.conn_id;
        //start sent the update connection parameters to the peer device.
        esp_ble_gap_update_conn_params(&conn_params);
        break;
    }
    // 服务断开连接的回调事件
    case ESP_GATTS_DISCONNECT_EVT:
        // ESP_LOGI(GATTS_TAG, "ESP_GATTS_DISCONNECT_EVT, disconnect reason 0x%x", param->disconnect.reason);
        ESP_LOGI(GATTS_TAG, "ESP_GATTS_DISCONNECT_EVT, 断开连接， 原因: 0x%x", param->disconnect.reason);
        esp_ble_gap_start_advertising(&adv_params);
        /// 清掉定时器
        stop_timer();
        break;
    // profile配置事件
    case ESP_GATTS_CONF_EVT:
        // ESP_LOGI(GATTS_TAG, "gatts配置事件 ESP_GATTS_CONF_EVT, status %d attr_handle %d", param->conf.status, param->conf.handle);
        if (param->conf.status != ESP_GATT_OK){
            esp_log_buffer_hex(GATTS_TAG, param->conf.value, param->conf.len);
        }
        break;
    case ESP_GATTS_OPEN_EVT:
      ESP_LOGI(GATTS_TAG, "ESP_GATTS_OPEN_EVT");
      break;
    case ESP_GATTS_CANCEL_OPEN_EVT:
      ESP_LOGI(GATTS_TAG, "ESP_GATTS_CANCEL_OPEN_EVT");
      break;
    case ESP_GATTS_CLOSE_EVT:
      ESP_LOGI(GATTS_TAG, "ESP_GATTS_CLOSE_EVT");
      break;
    case ESP_GATTS_LISTEN_EVT:
      ESP_LOGI(GATTS_TAG, "ESP_GATTS_LISTEN_EVT");
      break;
    case ESP_GATTS_CONGEST_EVT:
      ESP_LOGI(GATTS_TAG, "ESP_GATTS_CONGEST_EVT");
      break;
    default:
        break;
    }
}


void initBle() {
    esp_err_t ret;

    // Initialize NVS. 初始化持久性存储
    ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    // 控制器初始化 
    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ret = esp_bt_controller_init(&bt_cfg);
    if (ret) {
        // ESP_LOGE(GATTS_TAG, "%s initialize controller failed", __func__);
        ESP_LOGE(GATTS_TAG, "%s 蓝牙控制器初始化失败", __func__);
        return;
    }else {
      ESP_LOGI(GATTS_TAG, "%s 蓝牙初始化成功", __func__);
    }

  /** 启用控制器
   * ESP_BT_MODE_BTDM支持四种蓝牙模式：
        ESP_BT_MODE_IDLE：蓝牙未运行
        ESP_BT_MODE_BLE：BLE 模式  低功耗蓝牙
        ESP_BT_MODE_CLASSIC_BT：BT 经典模式
        ESP_BT_MODE_BTDM：双模式（BLE + BT Classic）
    */  
    ret = esp_bt_controller_enable(ESP_BT_MODE_BLE);
    if (ret) {
        ESP_LOGE(GATTS_TAG, "%s enable controller failed", __func__);
        return;
    }


    /**
     * 初始化和启动蓝牙（面向服务的那一层）
     * 
     */
    ret = esp_bluedroid_init();
    if (ret) {
        ESP_LOGE(GATTS_TAG, "%s init bluetooth failed 初始化蓝牙失败: ", __func__);
        return;
    }
    ret = esp_bluedroid_enable();
    if (ret) {
        ESP_LOGE(GATTS_TAG, "%s enable bluetooth failed 使能蓝牙失败： ", __func__);
        return;
    }

    /**
     * 注册 描述文件（profile）的启动函数
     */
    ret = esp_ble_gatts_register_callback(gatts_event_handler);
    if (ret){
        ESP_LOGE(GATTS_TAG, "gatts register error, error code = %x", ret);
        return;
    }
    /**
     * 蓝牙连接的事件回调
     * GAP（Generic Access Profile）  通用访问配置文件  
     * 用来控制设备连接和广播。GAP 使你的设备被其他设备可见，并决定了你的设备是否可以或者怎样与合同设备进行交互。
     * 例如 Beacon 设备就只是向外广播，不支持连接，小米手环就等设备就可以与中心设备连接
     */
    ret = esp_ble_gap_register_callback(gap_event_handler);
    if (ret){
        ESP_LOGE(GATTS_TAG, "gap register error, error code = %x", ret);
        return;
    }

    /**
     * 注册gatts-app
     */
    ret = esp_ble_gatts_app_register(PROFILE_A_APP_ID);
    if (ret){
        ESP_LOGE(GATTS_TAG, "gatts app register error, error code = %x", ret);
        return;
    }
    // 注册其他profile往下加
    // ret = esp_ble_gatts_app_register(PROFILE_B_APP_ID);
    // if (ret){
    //     ESP_LOGE(GATTS_TAG, "gatts app register error, error code = %x", ret);
    //     return;
    // }
    esp_err_t local_mtu_ret = esp_ble_gatt_set_local_mtu(512);
    if (local_mtu_ret){
        ESP_LOGE(GATTS_TAG, "set local  MTU failed, error code = %x", local_mtu_ret);
    }
    return;
}

void ble_notify_data(uint8_t *data, uint16_t len) {
    if (gl_profile_tab[PROFILE_A_APP_ID].gatts_if == ESP_GATT_IF_NONE) {
        return;
    }
    if (gl_profile_tab[PROFILE_A_APP_ID].char_handle == 0) {
        return;
    }
    esp_err_t ret = esp_ble_gatts_send_indicate(gl_profile_tab[PROFILE_A_APP_ID].gatts_if,
                                               gl_profile_tab[PROFILE_A_APP_ID].conn_id,
                                               gl_profile_tab[PROFILE_A_APP_ID].char_handle,
                                               len, data, false);
    if (ret != ESP_OK) {
        ESP_LOGE(GATTS_TAG, "ble_notify_data failed, error code = %x", ret);
    }
}


