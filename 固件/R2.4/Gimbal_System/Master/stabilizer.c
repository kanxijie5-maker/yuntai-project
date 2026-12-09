/* 姿态控制。stab_observe 根据负载 IMU 更新手机朝向；stab_level 建立水平目标；
 * stab_control 结合姿态误差、手柄运动和三根轴的方向，输出各电机的转矩电流给定。 */
#include "stabilizer.h"
#include "../Common/gimbal_bus.h"
#include <math.h>

vec3 vadd(vec3 a, vec3 b)
{
    return (vec3){a.x + b.x, a.y + b.y, a.z + b.z};
}

vec3 vscale(vec3 a, float s)
{
    return (vec3){a.x * s, a.y * s, a.z * s};
}

static float dot(vec3 a, vec3 b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

float vnorm(vec3 a)
{
    return sqrtf(dot(a, a));
}

static vec3 cross(vec3 a, vec3 b)
{
    return (vec3){a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

static quat product(quat a, quat b)
{
    return (quat){a.w * b.w - dot(a.v, b.v), vadd(cross(a.v, b.v), vadd(vscale(a.v, b.w), vscale(b.v, a.w)))};
}

static quat conjugate(quat q)
{
    return (quat){q.w, vscale(q.v, -1)};
}

static quat normalized(quat q)
{
    float scale = 1.0f / sqrtf(q.w * q.w + dot(q.v, q.v));
    return (quat){q.w * scale, vscale(q.v, scale)};
}

/* 用罗德里格斯公式把外侧轴方向转到当前负载坐标系，可处理倾斜安装的中间轴。 */
static vec3 rotate(vec3 v, vec3 axis, float angle)
{
    float c = cosf(angle);
    return vadd(
        vscale(v, c), vadd(vscale(cross(axis, v), sinf(angle)), vscale(axis, dot(axis, v) * (1 - c))));
}

void stab_init(stabilizer_t* s, vec3 gravity)
{
    *s = (stabilizer_t){.angle_kp = 4.0f, .rate_kp = 0.08f, .rate_ki = 0.12f, .limit = GIMBAL_IQ_MAX_A};
    vec3 up = {0, 0, 1}, measured = vscale(gravity, 1.0f / vnorm(gravity));
    s->attitude = measured.z < -0.99999f ? (quat){0, {1, 0, 0}}
                                         : normalized((quat){1 + measured.z, cross(measured, up)});
}

void stab_observe(stabilizer_t* s, imu_t load, float dt)
{
    quat q = s->attitude;
    vec3 rate = load.gyro;
    float g = vnorm(load.accel);
    if(g > 0.90f && g < 1.10f)
    {
        vec3 up = product(product(conjugate(q), (quat){0, {0, 0, 1}}), q).v;
        /* 加速度模长接近 1 g 时缓慢修正倾角，绕重力的航向只由陀螺积分。 */
        rate = vadd(rate, vscale(cross(vscale(load.accel, 1 / g), up), 0.8f));
    }
    quat dq = product(q, (quat){0, rate});
    s->attitude = normalized((quat){q.w + 0.5f * dt * dq.w, vadd(q.v, vscale(dq.v, 0.5f * dt))});
}

void stab_hold(stabilizer_t* s)
{
    s->level = false;
    s->target = s->attitude;
    s->integral = (vec3){0};
    s->handle_gravity = (vec3){0,0,1};
}

bool stab_level(stabilizer_t* s)
{
    quat q = s->attitude;
    /* 负载板安装面与 P02 平行、芯片朝上。倒置、侧立或无有效姿态时拒绝自动翻转。 */
    float up_z = 1.0f - 2.0f * (q.v.x * q.v.x + q.v.y * q.v.y);
    float norm = q.w * q.w + dot(q.v, q.v);
    if(!(up_z > 0.05f && fabsf(norm - 1.0f) < 0.002f)) return false;
    float yaw = atan2f(2.0f * (q.w * q.v.z + q.v.x * q.v.y),
        1.0f - 2.0f * (q.v.y * q.v.y + q.v.z * q.v.z));
    stab_hold(s);
    s->level_goal = (quat){cosf(yaw * 0.5f), {0, 0, sinf(yaw * 0.5f)}};
    s->level = true;
    return true;
}

static void advance_level(stabilizer_t* s, float dt)
{
    /* 参考沿最短旋转方向以 5°/s 前进。如果实际负载落后超过约 3°，先等它跟上。 */
    quat lag = product(conjugate(s->attitude), s->target);
    if(vnorm(lag.v) > 0.02618f) return;
    quat e = product(conjugate(s->target), s->level_goal);
    float n = vnorm(e.v), half_step = 0.04363323f * dt;
    if(n <= half_step)
    {
        s->target = s->level_goal;
        return;
    }
    quat step = {1.0f, vscale(e.v, (e.w >= 0 ? half_step : -half_step) / n)};
    s->target = normalized(product(s->target, step));
}

bool stab_geometry(const stabilizer_t* s)
{
    for(unsigned i = 0; i < 3; ++i)
    {
        if(fabsf(vnorm(s->motor[i]) - 1) > 0.01f)
        {
            return false;
        }
    }
    return fabsf(dot(s->motor[0], cross(s->motor[1], s->motor[2]))) > 0.35f;
}

static vec3 bound_norm(vec3 v, float bound)
{
    float n = vnorm(v);
    return n > bound ? vscale(v, bound / n) : v;
}

bool stab_within_travel(unsigned axis, float angle)
{
    /* 手柄 30° 保平模型：航向 ±80°、斜置横滚 ±45°、俯仰 ±30°。 */
    static const float travel[3] = {1.39626340f, 0.785398163f, 0.523598776f};
    return axis < 3 && fabsf(angle) <= travel[axis];
}

/* 此横屏装配的底座陀螺到中位负载坐标旋转，由双 IMU 和编码器运动拟合。 */
static vec3 handle_at_home(vec3 b)
{
    return (vec3){-0.022f*b.x - 0.999f*b.y + 0.037f*b.z,
                  0.999f*b.x - 0.024f*b.y - 0.047f*b.z,
                  0.048f*b.x + 0.036f*b.y + 0.998f*b.z};
}

bool stab_control(stabilizer_t* s, vec3 rate, const float joint[3], const imu_t* handle, float dt)
{
    for(unsigned i = 0; i < 3; ++i)
    {
        if(!stab_within_travel(i, joint[i]))
        {
            return false;
        }
    }
    vec3 axis[3];
    axis[2] = s->motor[2];
    axis[1] = rotate(s->motor[1], axis[2], -joint[2]);
    axis[0] = rotate(rotate(s->motor[0], s->motor[1], -joint[1]), axis[2], -joint[2]);
    vec3 yz = cross(axis[1], axis[2]);
    float det = dot(axis[0], yz);
    if(fabsf(det) < 0.25f)
    {
        return false;
    }
    if(s->level) advance_level(s, dt);
    quat e = product(conjugate(s->attitude), s->target);
    s->error = vscale(e.v, e.w >= 0 ? 2.0f : -2.0f);
    /* 先由姿态偏差算期望转速，再比较负载陀螺实测转速。
     * diff 参与比例和积分反馈；下方的 feed 则来自手柄运动和重力。 */
    s->rate_ref = bound_norm(vscale(s->error, s->angle_kp), 1.5f);
    vec3 diff = vadd(s->rate_ref, vscale(rate, -1));
    vec3 candidate = bound_norm(vadd(s->integral, vscale(diff, s->rate_ki * dt)), s->limit);
    vec3 torque = vadd(vscale(diff, s->rate_kp), candidate);
    float feed[3] = {0};
    if(handle)
    {
        /* J * qdot = -ω底座。按各关节所需相对速度补偿拖曳，只在输出端相加。 */
        vec3 counter = handle_at_home(handle->gyro);
        for(unsigned i = 0; i < 3; ++i) counter = rotate(counter, s->motor[i], -joint[i]);
        counter = vscale(counter, -1.0f/det);
        float speed[] = {dot(counter, yz), dot(counter, cross(axis[2], axis[0])),
                         dot(counter, cross(axis[0], axis[1]))};
        for(unsigned i = 0; i < 3; ++i)
        {
            float moving = fmaxf(0, fabsf(speed[i]) - 0.015f);
            feed[i] = copysignf(fminf(0.18f, 0.60f * moving), speed[i]);
        }
        /* M1 静置电流随其转架坐标中的横向重力分量而变；水平底座为零基准。
         * 过滤短时平动加速度，补偿只覆盖已实测的带载电流范围。 */
        float norm = vnorm(handle->accel);
        if(norm > 0.90f && norm < 1.10f)
        {
            vec3 change = vadd(vscale(handle->accel, 1.0f/norm), vscale(s->handle_gravity, -1));
            s->handle_gravity = vadd(s->handle_gravity, vscale(change, dt/(0.10f+dt)));
        }
        vec3 delta_g = handle_at_home(vadd(s->handle_gravity, (vec3){0,0,-1}));
        vec3 yaw_gravity = rotate(delta_g, s->motor[0], -joint[0]);
        feed[0] += fmaxf(-0.62f, fminf(0.62f, 1.50f * yaw_gravity.y));
    }
    float peak = 0;
    for(unsigned i = 0; i < 3; ++i)
    {
        /* 虚功关系 τ关节 = Jᵀ τ负载；三台相同 GL40 共用转矩常数，增益已折算为 A。 */
        s->iq[i] = dot(axis[i], torque) + feed[i];
        if(!isfinite(s->iq[i]))
        {
            return false;
        }
        peak = fmaxf(peak, fabsf(s->iq[i]));
    }
    if(peak <= s->limit)
    {
        s->integral = candidate;
    }
    else
    {
        for(unsigned i = 0; i < 3; ++i)
        {
            s->iq[i] *= s->limit / peak;
        }
    }
    return true;
}
