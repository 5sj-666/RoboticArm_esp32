/// @file quinticCoeffs.c
/// @brief 五次多项式 轨迹计算函数


#include <stdint.h>
#include "quinticCoeffs.h"

// typedef struct {
//     float a0, a1, a2, a3, a4, a5;
//     float duration;
// } QuinticTrajectory;

// typedef struct {
//     float pos;   // 位置 (rad)
//     float vel;   // 速度 (rad/s)
//     float torque; // 前馈扭矩 (Nm)
//     float kp;    // 位置的比例增益
//     float kd;    // 速度的比例增益
// } control_mode_params;

/**
 * 五次多项式计算函数
 * @param q0, q1 : 起始/终点位置 (rad)
 * @param v0, v1 : 起始/终点速度 (rad/s)
 * @param acc0, acc1: 起始/终点加速度 (rad/s^2)
 * @param T: 运动总时间 (s)
 */
void plan_quintic_rad(QuinticTrajectory* trj, float q0, float q1, float v0, float v1, float acc0, float acc1, float T) {
    trj->duration = T;
    float T2 = T * T;
    float T3 = T2 * T;
    float T4 = T3 * T;
    float T5 = T4 * T;

    trj->a0 = q0;
    trj->a1 = v0;
    trj->a2 = acc0 * 0.5f;

    // 针对起始/终止状态（如静止到静止）的通用求解方程
    trj->a3 = (20.0f * (q1 - q0) - (8.0f * v1 + 12.0f * v0) * T - (3.0f * acc0 - acc1) * T2) / (2.0f * T3);
    trj->a4 = (30.0f * (q0 - q1) + (14.0f * v1 + 16.0f * v0) * T + (3.0f * acc0 - 2.0f * acc1) * T2) / (2.0f * T4);
    trj->a5 = (12.0f * (q1 - q0) - (6.0f * (v1 + v0)) * T - (acc0 - acc1) * T2) / (2.0f * T5);
}

/**
 * 计算运控模式所需的位置、速度、加速度
 */
void evaluate_quintic(QuinticTrajectory* trj, float t, float* p_target, float* v_target, float* a_target) {
    if (t > trj->duration) t = trj->duration;
    
    float t2 = t * t;
    float t3 = t2 * t;
    float t4 = t3 * t;
    float t5 = t4 * t;

    // 位置 (rad) -> 发送给 CyberGear 的 position
    *p_target = trj->a0 + trj->a1 * t + trj->a2 * t2 + trj->a3 * t3 + trj->a4 * t4 + trj->a5 * t5;
    
    // 速度 (rad/s) -> 发送给 CyberGear 的 velocity
    *v_target = trj->a1 + 2.0f * trj->a2 * t + 3.0f * trj->a3 * t2 + 4.0f * trj->a4 * t3 + 5.0f * trj->a5 * t4;
    
    // 加速度 (rad/s^2) -> 用于计算 tau_ff = I * acc
    *a_target = 2.0f * trj->a2 + 6.0f * trj->a3 * t + 12.0f * trj->a4 * t2 + 20.0f * trj->a5 * t3;
}


// 计算得出 需要的运控模式指令
// void compute_control_cmd(float duration,double pos_start, double pos_end, double vel_start, double vel_end, double acc_start, double acc_end) {
//   QuinticTrajectory trj;

//   control_mode_params ctrl_params;

//   plan_quintic_rad(&trj, pos_start, pos_end, vel_start, vel_end, acc_start, acc_end, duration);

//   evaluate_quintic(&trj, 0.5f * duration, &ctrl_params.pos, &ctrl_params.vel, &ctrl_params.torque);

// }