/* 本轴电流环：align_step 用编码器建立电角零点；axis_step 根据电角度和三相
 * 实测电流算出 Id/Iq，再按主控的 Iq 给定计算三相占空比，交给板级模块提交 PWM。 */
#include "foc.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define DT (1.0f / CONTROL_HZ)
#define RAD_PER_COUNT (TAU_F / 16384.0f)
#define ALIGN_QUIET_COUNTS 12

/* 电流环的输出是电压。积分按实际控制周期累加，达到电压极限时只允许积分回退。 */
static float current_pi(current_pi_t* pi, float reference, float measured, float bound)
{
    float error = reference - measured;
    float proportional = 0.7f * error;
    float addition = 180.0f * error * DT;
    float proposed = proportional + pi->integral + addition;
    if((proposed <= bound || addition < 0) && (proposed >= -bound || addition > 0))
        pi->integral = fmaxf(-bound, fminf(pi->integral + addition, bound));
    return fmaxf(-bound, fminf(proportional + pi->integral, bound));
}

/* 三相比较值回中点，同时清除上次出力留下的积分和电流给定。 */
static void neutral(axis_t* a)
{
    a->target = a->iq_ref = a->vd = a->vq = 0;
    a->pid[D_LOOP].integral = a->pid[Q_LOOP].integral = 0;
    for(unsigned i = 0; i < 3; ++i)
        a->duty[i] = 0.5f;
}

void axis_init(axis_t* a)
{
    memset(a, 0, sizeof(*a));
    a->direction = 1;
    neutral(a);
}

/* 锁存故障原因并使原电角标定失效，调用方在本次中断内关断功率桥。 */
void axis_trip(axis_t* a, unsigned reason)
{
    neutral(a);
    a->faults |= reason;
    a->mode = FAULT;
    a->aligned = false;
}

/* 只有 STOP、对齐和 Iq 三种命令；故障只能由复位清除。 */
void axis_command(axis_t* a, const command_t* c, bool ready)
{
    a->command_result = 3;
    if(c->op == STOP)
    {
        neutral(a);
        if(a->mode != FAULT)
            a->mode = IDLE;
    }
    else if(!ready || a->mode == FAULT)
    {
        a->command_result = 2;
        return;
    }
    else if(c->op == START_ALIGN && a->mode == IDLE)
    {
        neutral(a);
        a->elapsed = 0;
        a->align_clock = 0;
        a->yaw_trace = (yaw_trace_t){.attempt = (uint8_t)(a->yaw_trace.attempt + 1u),
                                     .entry = a->last_count};
        a->aligned = false;
        a->mode = ALIGN;
    }
    else if(c->op == SET_IQ && a->aligned && (a->mode == IDLE || a->mode == CURRENT) &&
        fabsf(c->value[0]) <= IQ_LIMIT)
    {
        if(a->mode == IDLE)
        {
            neutral(a);
            a->elapsed = 0;
        }
        a->mode = CURRENT;
        a->target = c->value[0];
    }
    else
        return;
    a->command_result = 1;
}

/* 反 Park 得到三相电压。减去最大、最小相的中点等效于对称 SVPWM 的零序注入。 */
static void modulate(axis_t* a, float cs, float sn, float bus)
{
    float alpha = a->vd * cs - a->vq * sn;
    float beta = a->vd * sn + a->vq * cs;
    float v[3] = {alpha, -0.5f * alpha + 0.8660254f * beta, -0.5f * alpha - 0.8660254f * beta};
    /* mid 是三相共用的电压偏移量。各相减去它以后线间电压差相同，三相占空比居中分布。 */
    float mid = 0.5f * (fmaxf(v[0], fmaxf(v[1], v[2])) + fminf(v[0], fminf(v[1], v[2])));
    for(unsigned i = 0; i < 3; ++i)
    {
        a->duty[i] = 0.5f + (v[i] - mid) / bus;
    }
}

/* 在每个恒定磁场平台观察编码器，连续 120 ms 峰峰值不超过 12 计数（0.264°）。 */
static bool align_settled(axis_t* a, bool first)
{
    if(first || a->elapsed % (CONTROL_HZ / 1000u) == 0)
    {
        if(first || a->counts - a->quiet_min > ALIGN_QUIET_COUNTS ||
           a->quiet_max - a->counts > ALIGN_QUIET_COUNTS)
        {
            a->quiet_min = a->quiet_max = a->counts;
            a->quiet_since = a->elapsed;
        }
        else
        {
            if(a->counts < a->quiet_min) a->quiet_min = a->counts;
            if(a->counts > a->quiet_max) a->quiet_max = a->counts;
        }
    }
    return a->elapsed - a->quiet_since >= 120u * (CONTROL_HZ / 1000u);
}

static void align_point(axis_t* a, unsigned point, unsigned result)
{
    a->yaw_trace.point[point] = (align_point_t){
        (uint16_t)(a->elapsed / (CONTROL_HZ / 1000u)), a->last_count, (uint8_t)result};
}

static bool align_returned(const axis_t* a)
{
    int end = (int)(a->counts - a->align_start);
    int sweep = a->sweep_counts;
    /* 必须看到与正扫相反的实际回程，且终点回到起点附近。 */
    int back = a->direction * (sweep - end);
    return back > ALIGN_QUIET_COUNTS && abs(end) < abs(sweep) &&
           fabsf((float)end * RAD_PER_COUNT * POLE_PAIRS) <= ALIGN_RETURN_LIMIT_RAD;
}

/* 给定静止磁场，再正扫 90 电角度并回到原点。检查机械位移、回程和相电流极性。 */
static void align_step(axis_t* a, const sample_t* s)
{
    /* 固定场可等待负载停稳。驱动按实际通电时间独立截止。 */
    if(a->wait_for_settle && a->elapsed >= (CONTROL_HZ / 1000u) * LOADED_ALIGN_TIMEOUT_MS)
    {
        unsigned point = a->align_clock < 5000 ? 0u : (a->align_clock < 8500 ? 1u : 2u);
        align_point(a, point, ALIGN_TIMEOUT);
        axis_trip(a, ALIGNMENT);
        return;
    }
    unsigned n = ++a->align_clock;
    bool settled = !a->wait_for_settle;
    if(a->wait_for_settle && ((n >= 3700 && n <= 5000) || (n >= 7200 && n <= 8500) || n >= 10700))
        settled = align_settled(a, n == 3700 || n == 7200 || n == 10700);
    /* 带载回程摆动可在容差外短暂停住。等待连续在容差内停稳，仍受原总时限约束。 */
    if(a->wait_for_settle && n == ALIGN_RETURN_STEP && !align_returned(a))
    {
        settled = false;
        a->quiet_min = a->quiet_max = a->counts;
        a->quiet_since = a->elapsed;
    }
    if(!settled && (n == 5000 || n == 8500 || n == ALIGN_RETURN_STEP))
        --a->align_clock;
    float field = 0.0f;
    a->vd = 0.65f * fminf(n / 1500.0f, 1.0f);
    a->vq = 0;
    /* 初始参考和末次回程都从 +90° 电角沿同一方向进入，降低齿槽造成的两侧静止位置差。 */
    if(n <= 1500)
        field = 0.5f * PI_F;
    else if(n < 3700)
        field = 0.5f * PI_F * (1.0f - (n - 1500) / 2200.0f);
    /* 平台停稳后记录起点；磁场沿 A 相轴，预期 A 相流出、B/C 相流回。 */
    if(n == 5000 && settled)
    {
        if(s->phase[0] < 0.055f || s->phase[1] > -0.012f || s->phase[2] > -0.012f)
        {
            align_point(a, 0, ALIGN_POLARITY);
            axis_trip(a, ALIGNMENT);
            return;
        }
        a->align_start = a->counts;
        align_point(a, 0, ALIGN_OK);
    }
    if(n > 5000 && n <= 8500)
    {
        field = 0.5f * PI_F * fminf((n - 5000) / 2200.0f, 1.0f);
    }
    if(n == 8500 && settled)
    {
        /* 只用超出停稳波动带的净运动判方向，无固定正扫角度窗口。 */
        a->sweep_counts = (int)(a->counts - a->align_start);
        if(abs(a->sweep_counts) <= ALIGN_QUIET_COUNTS)
        {
            align_point(a, 1, ALIGN_RANGE);
            axis_trip(a, ALIGNMENT);
            return;
        }
        a->direction = a->sweep_counts > 0 ? 1 : -1;
        align_point(a, 1, ALIGN_OK);
    }
    if(n > 8500)
    {
        field = 0.5f * PI_F * fmaxf(0, 1.0f - (n - 8500) / 2200.0f);
    }
    if(n == ALIGN_RETURN_STEP && settled)
    {
        if(!align_returned(a))
        {
            align_point(a, 2, ALIGN_RANGE);
            axis_trip(a, ALIGNMENT);
            return;
        }
        a->origin = a->counts;
        align_point(a, 2, ALIGN_OK);
        a->position = 0;
        a->aligned = true;
        a->mode = IDLE;
        neutral(a);
        return;
    }
    modulate(a, cosf(field), sinf(field), s->bus);
}


/* 每次 PWM 同步采样执行一次。正相电流从桥流向电机，正 Iq 对应辨识后的正机械转向。 */
void axis_step(axis_t* a, const sample_t* s)
{
    ++a->tick;
    bool active = a->mode > IDLE && a->mode < FAULT;
    unsigned errors = s->errors;
    if(!(s->bus >= 8 && s->bus <= 15))
    {
        errors |= SUPPLY;
    }
    for(unsigned i = 0; i < 3; ++i)
    {
        if(!(fabsf(s->phase[i]) < axis_phase_trip_limit(a->mode)))
        {
            errors |= OVERCURRENT;
        }
    }
    if(active && errors)
    {
        axis_trip(a, errors);
        return;
    }
    if(errors & ENCODER)
    {
        a->encoder_seen = false;
        a->aligned = false;
        return;
    }
    /* jump 取相邻两帧的最短有符号位移。例如从 16383 到 0 为正向 1 个计数。 */
    int jump = (int)s->encoder - (int)a->last_count;
    if(jump > 8192)
    {
        jump -= 16384;
    }
    if(jump < -8192)
    {
        jump += 16384;
    }
    if(a->encoder_seen && abs(jump) > 100)
    {
        a->aligned = false;
        if(active)
        {
            axis_trip(a, ENCODER);
        }
    }
    if(a->encoder_seen)
        a->counts += jump;
    a->last_count = s->encoder;
    a->position = a->direction * (float)(a->counts - a->origin) * RAD_PER_COUNT;
    a->encoder_seen = true;
    /* 机械位置保留累计圈数。电角度每转一对磁极就重复，乘极对数后按 16384 取模即可。 */
    uint32_t raw_electric = (uint32_t)(a->counts - a->origin) * (uint32_t)(a->direction * POLE_PAIRS);
    int32_t wrapped = (int32_t)((raw_electric + 8192u) & 16383u) - 8192;
    a->angle = wrapped * RAD_PER_COUNT;
    float cs = cosf(a->angle), sn = sinf(a->angle);
    /* Clarke 将 A/B/C 三相投影到定子静止的 α/β 轴。这里的 0.57735027 为 1/√3。 */
    float alpha = (2 * s->phase[0] - s->phase[1] - s->phase[2]) / 3.0f;
    float beta = (s->phase[1] - s->phase[2]) * 0.57735027f;
    /* Park 按转子电角度旋转坐标。id 表示沿磁链的电流，iq 表示与磁链正交、产生转矩的电流。 */
    a->id = cs * alpha + sn * beta;
    a->iq = -sn * alpha + cs * beta;
    if(a->mode == IDLE || a->mode == FAULT)
    {
        return;
    }
    ++a->elapsed;
    if(a->mode == ALIGN)
    {
        align_step(a, s);
        return;
    }
    /* 只有通过本轴对齐并持续收到有效 CAN 给定后才进入电流环。 */
    a->iq_ref = a->target;
    /* 保留共同低侧导通窗口，d/q 电压向量的模限在 2 V 及 17% 母线内。 */
    float vmax = fminf(2.0f, 0.17f * s->bus);
    a->vd = current_pi(&a->pid[D_LOOP], 0, a->id, vmax);
    float qmax = sqrtf(fmaxf(0, vmax * vmax - a->vd * a->vd));
    a->vq = current_pi(&a->pid[Q_LOOP], a->iq_ref, a->iq, qmax);
    modulate(a, cs, sn, s->bus);
}

/* 两种 SPI 芯片都采用偶校验，校验位在各自协议中的位置不同。 */
uint16_t spi_even_parity(uint16_t word, uint16_t parity_bit)
{
    uint16_t p = word;
    p ^= p >> 8;
    p ^= p >> 4;
    p ^= p >> 2;
    p ^= p >> 1;
    return word ^ ((p & 1u) ? parity_bit : 0u);
}

/* 错误标志和偶校验均通过时，低 14 位才可作为编码器数据。 */
bool encoder_frame_ok(uint16_t word)
{
    return !(word & 0x4000u) && spi_even_parity(word, 0x8000u) == word;
}
