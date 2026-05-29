#ifndef CYBERGEAR_QUINTIC_COEFFS_H
#define CYBERGEAR_QUINTIC_COEFFS_H

#include <stdint.h>

typedef struct {
    float a0, a1, a2, a3, a4, a5;
    float duration;
} QuinticTrajectory;


/**
 * 计算系数
 * @param q0, q1 : 起始/终点位置 (rad)
 * @param v0, v1 : 起始/终点速度 (rad/s)
 * @param acc0, acc1: 起始/终点加速度 (rad/s^2)
 */
void plan_quintic_rad(QuinticTrajectory* trj, float q0, float q1, float v0, float v1, float acc0, float acc1, float T);

/**
 * 计算运控模式所需的位置、速度、加速度
 */
void evaluate_quintic(QuinticTrajectory* trj, float t, float* p_target, float* v_target, float* a_target);

#endif