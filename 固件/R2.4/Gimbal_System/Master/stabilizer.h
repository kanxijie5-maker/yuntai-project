/* 姿态与角速度均用负载 IMU 的右手坐标。机械关节的顺序由外至内为航向、横滚、俯仰。 */
#ifndef STABILIZER_H
#define STABILIZER_H
#include <stdbool.h>

typedef struct
{
    float x, y, z;
} vec3;

typedef struct
{
    float w;
    vec3 v;
} quat;

typedef struct
{
    vec3 accel, gyro;
} imu_t; /* g、rad/s。 */

typedef struct
{
    quat attitude, target; /* 负载坐标到世界坐标的旋转，以及 hold 时锁定的参考姿态。 */
    quat level_goal; /* 板面朝上且保留启动航向的最终姿态。target 是逐拍移动的参考。 */
    bool level;
    vec3 motor[3]; /* 机械中位时三个正关节轴在负载 IMU 中的单位向量。 */
    vec3 integral, error, rate_ref;
    vec3 handle_gravity; /* 滤波后的底座重力方向，单位 g。 */
    float angle_kp, rate_kp, rate_ki, limit; /* rad/s 每 rad，A 每 rad/s，积分系数，A。 */
    float iq[3]; /* 往三台驱动板下发的转矩电流。 */
} stabilizer_t;

vec3 vadd(vec3 a, vec3 b);
vec3 vscale(vec3 a, float s);
float vnorm(vec3 a);
void stab_init(stabilizer_t* s, vec3 gravity);
void stab_observe(stabilizer_t* s, imu_t load, float dt);
void stab_hold(stabilizer_t* s);
bool stab_level(stabilizer_t* s);
bool stab_geometry(const stabilizer_t* s);
bool stab_within_travel(unsigned axis, float angle);
bool stab_control(stabilizer_t* s, vec3 rate, const float joint[3], const imu_t* handle, float dt);
#endif
