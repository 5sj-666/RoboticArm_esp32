#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "../cybergear/quinticCoeffs.h"

void test_quintic_boundaries() {
    printf("----测试开始\n");
    QuinticTrajectory trj;
    float start_pos = 0.0f;    // 0 rad
    float end_pos = 1.5708f;   // PI/2 rad (90 deg)
    float T = 2.0f;            // 2 seconds
    
    plan_quintic_rad(&trj, start_pos, end_pos, 0.0f, 0.0f, 0.0f, 0.0f, T);

    float p, v, a;
    
    // 测试起点 (t = 0)
    evaluate_quintic(&trj, 0.0f, &p, &v, &a);
    assert(fabs(p - start_pos) < 1e-5);
    assert(fabs(v - 0.0f) < 1e-5);
    assert(fabs(a - 0.0f) < 1e-5);

    // 测试终点 (t = T)
    evaluate_quintic(&trj, T, &p, &v, &a);
    assert(fabs(p - end_pos) < 1e-5);
    assert(fabs(v - 0.0f) < 1e-5);
    assert(fabs(a - 0.0f) < 1e-5);
    
    printf("Test Boundaries: PASSED\n");
}


// void test_quintic_midpoint() {
//     QuinticTrajectory trj;
//     float start_pos = 0.0f;
//     float end_pos = 1.0f; // 1 rad
//     float T = 1.0f;       // 1 sec
    
//     plan_quintic_rad(&trj, start_pos, end_pos, 0, 0, 0, 0, T);

//     float p, v, a;
//     evaluate_quintic(&trj, T/2.0f, &p, &v, &a);

//     // 对于静止到静止的对称规划：
//     // 1. 中点位置应该是位移的一半
//     assert(fabs(p - 0.5f) < 1e-5);
//     // 2. 中点速度应该是正值
//     assert(v > 0.0f);
//     // 3. 中点加速度对于对称路径理论上应接近 0（由正转负的交界）
//     assert(fabs(a - 0.0f) < 1e-5);

//     printf("Test Midpoint Smoothness: PASSED\n");
// }

// void test_nonzero_initial_state() {
//     QuinticTrajectory trj;
//     float q0 = 0.0f, q1 = 1.0f;
//     float v0 = 0.5f; // 初始已有速度
//     float T = 1.0f;
    
//     plan_quintic_rad(&trj, q0, q1, v0, 0, 0, 0, T);

//     float p, v, a;
//     evaluate_quintic(&trj, 0, &p, &v, &a);

//     // 验证初始速度是否被正确合并到轨迹中
//     assert(fabs(v - v0) < 1e-5);
    
//     printf("Test Non-zero Initial State: PASSED\n");
// }