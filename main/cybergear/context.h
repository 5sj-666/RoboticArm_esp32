

#define P_MIN -12.5f 
#define P_MAX 12.5f 
#define V_MIN -30.0f 
#define V_MAX 30.0f 
#define KP_MIN 0.0f 
#define KP_MAX 500.0f 
#define KD_MIN 0.0f 
#define KD_MAX 5.0f 
#define T_MIN -12.0f 
#define T_MAX 12.0f
#define TEMP_MIN -40.0f
#define TEMP_MAX 150.0f


//  参数写入 和 读取
#define PARAM_RUN_MODE 0X7005       // 运控模式  1: 位置模式  2: 速度模式  3: 电流模式 uint8 1 W/R 
#define PARAM_IQ_REF 0X7006         // 电流模式 Iq 指令 float 4 -23~23A W/R 
#define PARAM_SPD_REF 0X700A        // 转速模式转速指令 float 4 -30~30rad/s W/R 
#define PARAM_IMIT_TORQUE 0X700B    // 转矩限制 float 4 0~12Nm W/R 
#define PARAM_CUR_KP 0X7010         // 电流的 Kp float 4 默认值 0.125 W/R 
#define PARAM_CUR_KI 0X7011         // 电流的 Ki float 4 默认值 0.0158 W/R 
#define PARAM_CUR_FILT_GAIN 0X7014  // 电流滤波系数 filt_gain float 4 0~1.0，默认值 0.1 W/R 
#define PARAM_LOC_REF 0X7016        // 位置模式角度指令 float 4 rad W/R 
#define PARAM_LIMIT_SPD 0X7017      // 位置模式速度限制 float 4 0~30rad/s W/R 
#define PARAM_LIMIT_CUR 0X7018      // 速度位置模式电流限制 float 4 0~23A W/R
#define PARAM_MECH_POS 0X7019       // 负载端计圈机械角度 float 4 rad R
#define PARAM_IQF 0X701A            // iq 滤波值 float 4 -23~23A R
#define PARAM_MECH_VEL 0X701B       // 负载端转速 float 4 -30~30rad/s R
#define PARAM_VBUS 0X701C           // 母线电压 float 4 V R
#define PARAM_ROTATION 0X701D       // 圈数 int16 2 圈数 W/R
#define PARAM_LOC_KP 0X701E         // 位置的 kp float 4 默认值 30 W/R
#define PARAM_SPD_KP 0X701F         // 速度的 kp float 4 默认值 1 W/R
#define PARAM_SPD_KI 0X7020         // 速度的 ki float 4 默认值 0.002 W/R 

