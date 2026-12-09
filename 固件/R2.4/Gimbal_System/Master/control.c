/* 三轴状态机。master_feedback 保存驱动回执；master_command 受理串口命令；
 * master_step 每 2 ms 依据 IMU、轴状态和行程决定停桥、逐轴对齐或发送三个 Iq。 */
#include "control.h"
#include "decimal.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

enum
{
    F_IMU = 1,
    F_CAN = 2,
    F_TIME = 4,
    F_AXIS = 8,
    F_TRAVEL = 16,
    F_LEARN = 32,
    F_ALIGN = 64, F_POSE = 128
};

enum { MAX_ACK_LAG = 5 };
static const float dt = 0.002f, tau = 6.283185307f;

/* AS5048A 的 16383→0 只跨一个计数。编码器速度与承载接管都按单圈最短方向计算。 */
static int code_delta(int a, int b)
{
    int delta = a - b;
    if(delta > 8191) delta -= 16384;
    if(delta < -8192) delta += 16384;
    return delta;
}

static void absolute_feedback(master_t* m, unsigned i, const uint8_t data[8])
{
    pose_axis_t* p = &m->pose[i];
    int raw = bus_i16(data + 2), dir = bus_i16(data + 4);
    if(data[0] != 1 || data[1] != 1 || raw < 0 || raw >= 16384 || dir < -1 || dir > 1)
    {
        p->valid = false;
        if(m->mode >= M_SUPPORT_ARM) master_stop(m, F_POSE);
        return;
    }
    unsigned elapsed = m->tick - p->seen;
    if(m->mode >= M_SUPPORT_ARM && (elapsed >= 12 ||
       (m->mode == M_SUPPORT && p->direction != dir))) master_stop(m, F_POSE);
    int step = code_delta(raw, p->raw);
    if(!p->valid || elapsed >= 12)
    {
        p->velocity = 0;
        p->anchor = (uint16_t)raw;
        p->still_since = m->tick;
    }
    else if(elapsed)
    {
        if(abs(step) > (int)(65 * elapsed))
        {
            /* 运动中突跳立即停机；待机则重新累计连续有效采样。 */
            p->valid = false;
            if(m->mode >= M_SUPPORT_ARM) master_stop(m, F_POSE);
            return;
        }
        float seconds = elapsed * dt;
        float speed = step * (tau / 16384.0f) / seconds;
        p->velocity += seconds / (0.030f + seconds) * (speed - p->velocity);
    }
    if(abs(code_delta(raw, p->anchor)) > 8)
    {
        p->anchor = (uint16_t)raw;
        p->still_since = m->tick;
    }
    p->raw = (uint16_t)raw;
    p->direction = dir;
    p->seen = m->tick;
    p->valid = true;
}

/* 额外的 18 路依次为九相 A、三轴窗口峰值 A、接收年龄 ms、四位窗口序号。 */
void master_phase_channels(const master_t* m, float out[PHASE_CHANNELS])
{
    for(unsigned i = 0; i < AXES; ++i)
    {
        unsigned age = m->tick - m->phases[i].seen;
        bool received = m->phases[i].received;
        bool valid = received && age < 15 && m->phases[i].peak != PHASE_INVALID;
        for(unsigned j = 0; j < 3; ++j) out[3*i+j] = valid ? m->phases[i].ma[j]*0.001f : NAN;
        out[9+i] = valid ? m->phases[i].peak*0.001f : NAN;
        out[12+i] = received ? (float)age*2 : -1;
        out[15+i] = received ? (float)m->phases[i].sequence : -1;
    }
}

void master_feedback(master_t* m, const bus_frame_t* f)
{
    if(f->id >= PHASE_ID && f->id < PHASE_ID + AXES)
    {
        unsigned i = f->id-PHASE_ID;
        unsigned tag = (uint16_t)bus_i16(f->data+6), peak = tag & 0xfffu;
        for(unsigned j = 0; j < 3; ++j)
        {
            int value = bus_i16(f->data+2*j);
            m->phases[i].ma[j] = (int16_t)value;
            if((unsigned)abs(value) > peak) peak = PHASE_INVALID;
        }
        m->phases[i].peak = (uint16_t)peak;
        m->phases[i].sequence = tag >> 12;
        m->phases[i].seen = m->tick;
        m->phases[i].received = true;
        return;
    }
    if(f->id == YAW_TRACE_ID)
    {
        const uint8_t* d = f->data;
        unsigned index = d[1] & 15u, result = d[1] >> 4;
        int entry = bus_i16(d+2), ms = bus_i16(d+4), raw = bus_i16(d+6);
        if(index >= 3 || result > ALIGN_POLARITY || (unsigned)entry >= 16384u ||
           (unsigned)raw >= 16384u || (unsigned)ms > LOADED_ALIGN_TIMEOUT_MS) return;
        if(!m->has_yaw_trace || m->yaw_trace.attempt != d[0] || m->yaw_trace.entry != entry)
            m->yaw_trace = (yaw_trace_t){.attempt = d[0], .entry = (uint16_t)entry};
        m->yaw_trace.point[index] = (align_point_t){(uint16_t)ms, (uint16_t)raw, (uint8_t)result};
        m->has_yaw_trace = true;
        m->yaw_trace_seen = m->tick;
        return;
    }
    if(f->id >= ABS_ID && f->id < ABS_ID + AXES)
    {
        absolute_feedback(m, f->id - ABS_ID, f->data);
        return;
    }
    unsigned i = f->id - STATUS_ID;
    if(i >= 3)
    {
        return;
    }
    m->flags[i] = f->data[0];
    m->ack[i] = f->data[1];
    m->pos[i] = bus_i16(f->data + 2) * 0.001f;
    m->measured_iq[i] = bus_i16(f->data + 4) * 0.001f;
    m->axis_faults[i] = (uint16_t)bus_i16(f->data + 6);
    m->seen[i] = m->tick;
    m->axes_seen |= 1u << i;
}

/* stop 发出到三个节点确认停桥之间有 CAN 往返延迟。此时仍禁止记录中位或启动另一轴。 */
static bool bridges_stopped(const master_t* m)
{
    for(unsigned i = 0; i < 3; ++i)
    {
        if((m->flags[i] & (AX_RUNNING | AX_ALIGNING)) || (uint8_t)(m->seq - m->ack[i]) >= m->stop_frames)
        {
            return false;
        }
    }
    return true;
}

void master_stop(master_t* m, unsigned reason)
{
    if(reason) m->level_pending = false;
    m->mode = M_IDLE;
    m->powered_learn = false;
    m->fault = reason;
    m->s.integral = (vec3){0};
    memset(m->s.iq, 0, sizeof(m->s.iq));
}

static bool axes_ready(const master_t* m, bool aligned)
{
    if(m->axes_seen != 7)
    {
        return false;
    }
    for(unsigned i = 0; i < 3; ++i)
    {
        if(!(m->flags[i] & AX_READY) || (m->flags[i] & AX_FAULT) ||
            (aligned && !(m->flags[i] & AX_ALIGNED)) || m->tick - m->seen[i] >= 5 ||
            (uint8_t)(m->seq - m->ack[i]) > MAX_ACK_LAG)
        {
            return false;
        }
    }
    return true;
}

static bool available(const master_t* m, bool aligned)
{
    return m->imu_ready && axes_ready(m, aligned);
}

static bool absolute_ready(const master_t* m)
{
    for(unsigned i = 0; i < AXES; ++i)
        if(!m->pose[i].valid || m->tick - m->pose[i].seen >= 12) return false;
    return true;
}

static bool support_ready(const master_t* m)
{
    if(m->mode != M_IDLE || m->fault || !m->transport_ok || !available(m, true) ||
       !bridges_stopped(m) || !absolute_ready(m)) return false;
    for(unsigned i = 0; i < AXES; ++i)
        if(!m->pose[i].direction || m->tick - m->pose[i].still_since < 150) return false;
    return true;
}

static float pose_error(const pose_axis_t* p)
{
    return code_delta(p->run_target, p->raw) * (tau / 16384.0f);
}

/* 串口恢复这台装配体实测的三轴方向和绝对角基准。分段接收，apply 前不影响控制器。 */
static bool mount_row(master_t* m, const char* p)
{
    long v[6];
    for(unsigned j = 0; j < 6; ++j)
    {
        char* end;
        if(*p != ' ') return false;
        ++p;
        v[j] = strtol(p, &end, 10);
        if(end == p || end-p > 6) return false;
        p = end;
    }
    if(*p || v[0] < 0 || v[0] > 2 || v[1] < 0 || v[1] >= 16384 ||
       (v[2] != -1 && v[2] != 1)) return false;
    unsigned i = (unsigned)v[0];
    if(i && i != m->mount.count) return false;
    for(unsigned j = 3; j < 6; ++j) if(v[j] < -1000 || v[j] > 1000) return false;
    vec3 axis = {(float)v[3]*0.001f, (float)v[4]*0.001f, (float)v[5]*0.001f};
    if(fabsf(vnorm(axis)-1) > 0.002f) return false;
    m->mount.raw[i] = (uint16_t)v[1];
    m->mount.dir[i] = (int)v[2];
    m->mount.axis[i] = vscale(axis, 1/vnorm(axis));
    m->mount.count = i + 1;
    return true;
}

static bool apply_mount(master_t* m)
{
    if(!support_ready(m) || m->mount.base_still < 250 || m->mount.count != 3 ||
       vnorm(m->load.gyro) > 0.04f) return false;
    stabilizer_t check = m->s;
    memcpy(check.motor, m->mount.axis, sizeof(check.motor));
    if(!stab_geometry(&check)) return false;
    float q[3];
    for(unsigned i = 0; i < 3; ++i)
    {
        if(m->pose[i].direction != m->mount.dir[i]) return false;
        q[i] = m->mount.dir[i] * code_delta(m->pose[i].raw, m->mount.raw[i]) * (tau/16384.0f);
        if(!stab_within_travel(i, q[i])) return false;
    }
    for(unsigned i = 0; i < 3; ++i) m->zero[i] = m->pos[i] - q[i];
    memcpy(m->joint, q, sizeof(q));
    memcpy(m->s.motor, check.motor, sizeof(check.motor));
    m->homed = m->mount.active = true;
    m->mount.handle_gyro_calibrated = false;
    m->learned = 0;
    return true;
}

static float clamp_current(float x)
{
    return fminf(0.12f, fmaxf(-0.12f, x));
}

/* 两段扫动分别核对编码器位移与陀螺积分，保留原手动辨识的行程和幅值比门限。 */
static bool measured_axis(vec3 rotation, float angle, vec3* axis)
{
    float motion = vnorm(rotation);
    if(!(fabsf(angle) >= 0.13f && fabsf(angle) <= 0.30f &&
       fabsf(motion / fabsf(angle) - 1) <= 0.15f)) return false;
    *axis = vscale(rotation, (angle > 0 ? 1.0f : -1.0f) / motion);
    return true;
}

static bool identify_step(master_t* m)
{
    unsigned k = m->tick - m->since, sel = m->selected;
    if(!absolute_ready(m) || vnorm(m->load.gyro) > 1.0f) return false;
    bool returning = m->identify_turn != 0;
    unsigned phase_tick = returning ? k - m->identify_turn : k;
    if((!returning && k >= 2500u) || k >= 6500u) return false;
    /* 航向带手机回程用 2.4 s 平滑轨迹，两端参考速度均为零。 */
    bool yaw_return = returning && sel == 0;
    unsigned motion_ticks = yaw_return ? 1200u : 600u;
    float ramp = fminf(1, (float)phase_tick / motion_ticks);
    if(yaw_return) ramp = ramp * ramp * (3 - 2*ramp);
    if(returning) ramp = 1 - ramp;
    for(unsigned i = 0; i < AXES; ++i)
    {
        float position = m->joint[i] - m->start[i];
        pose_axis_t* p = &m->pose[i];
        if(!p->direction || (m->flags[i] & AX_ALIGNING) || (k >= 5 && !(m->flags[i] & AX_RUNNING)) ||
           fabsf(position) > (i == sel ? 0.25f : 0.025f)) return false;
        float error = (i == sel ? 0.19f * ramp : 0) - position;
        bool brake_yaw = yaw_return && i == sel;
        float damping = brake_yaw ? 0.24f : 0.075f;
        float feedback = 0.85f * error - damping * p->direction * p->velocity;
        float total = feedback + p->integral;
        if((!brake_yaw || phase_tick >= motion_ticks) &&
           (total < 0.12f || error < 0) && (total > -0.12f || error > 0))
            p->integral = clamp_current(p->integral + 0.45f * error * dt);
        m->s.iq[i] = clamp_current(feedback + p->integral);
    }
    float moved = m->joint[sel] - m->start[sel];
    bool position_ok = returning ? fabsf(moved) <= 0.025f : moved >= 0.13f;
    if(phase_tick >= motion_ticks && position_ok && vnorm(m->load.gyro) <= 0.08f)
        ++m->identify_still;
    else m->identify_still = 0;
    if(phase_tick < motion_ticks + 1000u || m->identify_still < 60u) return true;
    if(!returning)
    {
        if(!measured_axis(m->rotation, moved, &m->learn_forward)) return false;
        m->learn_peak = moved;
        m->identify_turn = k;
        m->identify_still = 0;
        if(sel == 0) m->pose[sel].integral = 0;
        m->rotation = (vec3){0};
    }
    else
    {
        vec3 back;
        if(!measured_axis(m->rotation, moved - m->learn_peak, &back) ||
           vnorm(vadd(m->learn_forward, vscale(back, -1))) > 0.24f) return false;
        vec3 both = vadd(m->learn_forward, back);
        m->s.motor[sel] = vscale(both, 1.0f / vnorm(both));
        m->learned |= 1u << sel;
        master_stop(m, 0);
    }
    return true;
}

/* 仅在双 IMU 就绪且三轴已对齐时接管当前角，等待三轴关桥回执后闭环。 */
static void support_step(master_t* m)
{
    const float travel[] = {1.3963f, 0.3142f, 0.38397f};
    for(unsigned i = 0; i < AXES; ++i)
    {
        if(fabsf(pose_error(&m->pose[i])) >= travel[i])
        {
            master_stop(m, F_TRAVEL);
            return;
        }
        if(m->mode == M_SUPPORT_ARM && (m->flags[i] & (AX_RUNNING | AX_ALIGNING)))
        {
            master_stop(m, F_AXIS);
            return;
        }
    }
    if(m->mode == M_SUPPORT_ARM)
    {
        if(m->tick - m->since > 100) { master_stop(m, F_AXIS); return; }
        if(!bridges_stopped(m)) return;
        for(unsigned i = 0; i < AXES; ++i)
        {
            m->pose[i].ref_error = pose_error(&m->pose[i]);
            m->pose[i].integral = 0;
            m->pose[i].tracking_ticks = 0;
        }
        m->mode = M_SUPPORT;
        m->since = m->tick;
    }
    for(unsigned i = 0; i < AXES; ++i)
    {
        pose_axis_t* p = &m->pose[i];
        if(!p->direction || !(m->flags[i] & AX_ALIGNED) || (m->flags[i] & AX_ALIGNING) ||
           (m->tick - m->since >= 5 && !(m->flags[i] & AX_RUNNING)))
        {
            master_stop(m, F_AXIS);
            return;
        }
        /* 从实际位置以最多 12°/s 收敛至本次接管点；阻尼来自编码器速度。 */
        const float advance = 0.20944f * dt;
        p->ref_error -= fmaxf(-advance, fminf(advance, p->ref_error));
        float error = pose_error(p) - p->ref_error;
        float proportional = 0.85f * error - 0.075f * p->velocity;
        float sum = proportional + p->integral;
        if((sum < 0.12f || error < 0) && (sum > -0.12f || error > 0))
            p->integral = clamp_current(p->integral + 0.45f * error * dt);
        m->s.iq[i] = p->direction * clamp_current(proportional + p->integral);
        p->tracking_ticks = fabsf(error) > 0.05236f ? p->tracking_ticks + 1 : 0;
        if(p->tracking_ticks >= 1000) { master_stop(m, F_POSE); return; }
    }
}

/* 静止 1 s 后估计两颗陀螺的零偏，用负载重力初始化倾角。运动或失样即重新累计。 */
static void observe(master_t* m, imu_t base, imu_t load)
{
    if(!m->imu_ready)
    {
        if(vnorm(base.gyro) > 0.045f || vnorm(load.gyro) > 0.045f || fabsf(vnorm(base.accel) - 1) > 0.06f ||
            fabsf(vnorm(load.accel) - 1) > 0.06f)
        {
            m->calibration = 0;
            return;
        }
        if(!m->calibration)
        {
            m->bias_sum[0] = m->bias_sum[1] = m->gravity_sum = (vec3){0};
        }
        m->bias_sum[0] = vadd(m->bias_sum[0], base.gyro);
        m->bias_sum[1] = vadd(m->bias_sum[1], load.gyro);
        m->gravity_sum = vadd(m->gravity_sum, load.accel);
        if(++m->calibration < 500)
        {
            return;
        }
        m->bias[0] = vscale(m->bias_sum[0], 1.0f / 500);
        m->bias[1] = vscale(m->bias_sum[1], 1.0f / 500);
        stab_init(&m->s, m->gravity_sum);
        m->learned = 0;
        m->imu_ready = true;
    }
    base.gyro = vadd(base.gyro, vscale(m->bias[0], -1));
    load.gyro = vadd(load.gyro, vscale(m->bias[1], -1));
    m->base = base;
    m->load = load;
    if(vnorm(base.gyro) < 0.03f && fabsf(vnorm(base.accel)-1) < 0.06f &&
       base.accel.z > 0 && hypotf(base.accel.x, base.accel.y) < 0.03492f * base.accel.z)
    {
        if(m->mount.base_still < 250) ++m->mount.base_still;
    }
    else m->mount.base_still = 0;
    stab_observe(&m->s, load, dt);
}

static int name_index(const char* arg)
{
    const char* names[] = {"yaw", "roll", "pitch"};
    for(int i = 0; i < 3; ++i)
    {
        if(!strcmp(arg, names[i]))
        {
            return i;
        }
    }
    return -1;
}

/* 均在主循环执行。result=1 接受、2 条件不满足、3 语法错误。 */
static void control_command(master_t* m, const char* line)
{
    m->result = 2;
    if(!strcmp(line, "stop"))
    {
        master_stop(m, 0);
    }
    else if(!strcmp(line, "takeover"))
    {
        if(!support_ready(m)) return;
        for(unsigned i = 0; i < AXES; ++i)
            m->pose[i].run_target = m->pose[i].raw;
        m->mode = M_SUPPORT_ARM;
        m->since = m->tick;
    }
    else if(!strcmp(line, "save"))
    {
        if(m->mode != M_LEARN || m->powered_learn)
        {
            return;
        }
        unsigned i = m->selected;
        if(!measured_axis(m->rotation, m->joint[i] - m->start[i], &m->s.motor[i]))
        {
            master_stop(m, F_LEARN);
            return;
        }
        m->learned |= 1u << i;
        master_stop(m, 0);
    }
    else if(m->mode != M_IDLE || !available(m, false) || !bridges_stopped(m) || m->fault)
    {
        return;
    }
    else if(!strcmp(line, "level start"))
    {
        if(!m->transport_ok || !absolute_ready(m) || m->mount.base_still < 250 ||
           vnorm(m->load.gyro) > 0.04f) return;
        m->level_pending = true;
    }
    else if(!strncmp(line, "align ", 6))
    {
        int i = name_index(line + 6);
        if(i < 0)
        {
            m->result = 3;
            return;
        }
        if(m->flags[i] & AX_ALIGNED)
        {
            return;
        }
        m->selected = (unsigned)i;
        m->mode = M_ALIGN;
        m->since = m->tick;
        m->homed = false;
        m->learned = 0;
    }
    else if(!available(m, true))
    {
        return;
    }
    else if(!strcmp(line, "home"))
    {
        if(vnorm(m->load.gyro) > 0.06f || vnorm(m->base.gyro) > 0.06f)
        {
            return;
        }
        memcpy(m->zero, m->pos, sizeof(m->zero));
        memset(m->joint, 0, sizeof(m->joint));
        m->homed = true;
        m->mount.active = false;
        m->learned = 0;
    }
    else if(!strcmp(line, "mount apply"))
    {
        if(!apply_mount(m)) return;
    }
    else if(!strncmp(line, "mount ", 6))
    {
        m->mount.active = false;
        if(!mount_row(m, line+5)) { m->mount.count = 0; return; }
    }
    else if(!strncmp(line, "learn ", 6) || !strncmp(line, "identify ", 9))
    {
        bool powered = line[0] == 'i';
        int i = name_index(line + (powered ? 9 : 6));
        if(i < 0)
        {
            m->result = 3;
            return;
        }
        if(!m->homed || (powered && (!absolute_ready(m) || vnorm(m->load.gyro) > 0.08f ||
           vnorm(m->base.gyro) > 0.08f)))
        {
            return;
        }
        for(unsigned j = 0; j < 3; ++j)
        {
            if(fabsf(m->joint[j]) > 0.025f || (powered && !m->pose[j].direction))
            {
                return;
            }
        }
        m->powered_learn = powered;
        m->mount.active = false;
        m->identify_turn = m->identify_still = 0;
        if(powered)
            for(unsigned j = 0; j < AXES; ++j) m->pose[j].integral = 0;
        m->selected = (unsigned)i;
        m->learned &= ~(1u << i);
        m->rotation = (vec3){0};
        memcpy(m->start, m->joint, sizeof(m->joint));
        m->since = m->tick;
        m->mode = M_LEARN;
    }
    else if(!strcmp(line, "hold") || !strcmp(line, "level"))
    {
        bool installed = m->mount.active && !strcmp(line, "level");
        if(installed && (!support_ready(m) || m->mount.base_still < 250)) return;
        if(!m->homed || (!installed && m->learned != 7) || !stab_geometry(&m->s) || vnorm(m->load.gyro) > 0.1f)
        {
            return;
        }
        for(unsigned i = 0; i < 3; ++i)
        {
            if(installed ? !stab_within_travel(i, m->joint[i]) : fabsf(m->joint[i]) > 0.05f)
            {
                return;
            }
        }
        if(!strcmp(line, "level"))
        {
            if(!stab_level(&m->s)) return;
            m->level_progress_tilt = -1;
            m->mount.level_still = 0;
            m->mount.work_valid = false;
        }
        else stab_hold(&m->s);
        m->since = m->tick;
        m->mode = M_HOLD;
    }
    else if(!strncmp(line, "gain ", 5))
    {
        /* 台架可调姿态 P、角速度 P/I 和最大电流。解析成功才同时更新四个参数。 */
        const char* p = line + 5;
        float v[4];
        const float high[] = {12.0f, 0.8f, 3.0f, GIMBAL_IQ_MAX_A};
        for(unsigned i = 0; i < 4; ++i)
        {
            p += strspn(p, " ");
            size_t len = strcspn(p, " ");
            char value[16];
            if(!len || len >= sizeof(value))
            {
                m->result = 3;
                return;
            }
            memcpy(value, p, len);
            value[len] = 0;
            if(!decimal_value(value, &v[i]) || v[i] < 0 || v[i] > high[i] || (i != 2 && v[i] == 0))
            {
                m->result = 3;
                return;
            }
            p += len;
        }
        if(*p)
        {
            m->result = 3;
            return;
        }
        m->s.angle_kp = v[0];
        m->s.rate_kp = v[1];
        m->s.rate_ki = v[2];
        m->s.limit = v[3];
    }
    else
    {
        m->result = 3;
        return;
    }
    m->result = 1;
}

void master_command(master_t* m, const char* line)
{
    if(m->level_pending && !strcmp(line, "level start")) { m->result = 1; return; }
    /* 后续手动控制取消待执行的串口调平序列。 */
    m->level_pending = false;
    control_command(m, line);
}

/* 本台横屏装配的实测原码、方向和 IMU 轴向。收到 level start 后加载。 */
static void requested_level_step(master_t* m)
{
    static const uint16_t raw[AXES] = {13550, 13352, 8164};
    static const vec3 motor[AXES] = {{0.017f,-0.061f,0.998f}, {0.725f,-0.021f,0.689f}, {-0.026f,0.999f,0.033f}};
    static const char* const align[AXES] = {"align yaw", "align roll", "align pitch"};
    for(unsigned i=0; i<AXES; ++i)
        if(m->flags[i] & AX_FAULT) { master_stop(m, F_AXIS); return; }
    if(m->mode == M_ALIGN && !absolute_ready(m)) { master_stop(m, F_POSE); return; }
    if(!m->transport_ok || !available(m, false) || !absolute_ready(m)) return;
    for(unsigned i=0; i<AXES; ++i)
    {
        float angle = code_delta(m->pose[i].raw, raw[i]) * (tau/16384.0f);
        if(!stab_within_travel(i, angle)) { master_stop(m, F_TRAVEL); return; }
    }
    if(m->mode != M_IDLE || !bridges_stopped(m) || m->mount.base_still < 250 ||
       vnorm(m->load.gyro) > 0.04f) return;
    for(unsigned i=0; i<AXES; ++i)
        if(m->tick - m->pose[i].still_since < 150) return;
    /* 内轴优先；已对齐的轴（如仅主控重启）保持关桥，跳过开环扫描。 */
    for(int i=AXES-1; i>=0; --i)
        if(!(m->flags[i] & AX_ALIGNED)) { control_command(m, align[i]); return; }
    for(unsigned i=0; i<AXES; ++i)
    {
        /* 状态帧可能早于对齐完成后的第一帧绝对角。 */
        if(!m->pose[i].direction) return;
        m->mount.raw[i] = raw[i];
        m->mount.dir[i] = 1;
        m->mount.axis[i] = vscale(motor[i], 1.0f/vnorm(motor[i]));
    }
    m->mount.count = AXES;
    m->level_pending = false;
    if(!apply_mount(m)) { master_stop(m, F_POSE); return; }
    m->mount.handle_gyro_calibrated = true;
    m->s.angle_kp = 5.0f;
    m->s.rate_kp = 0.45f;
    m->s.rate_ki = 0.48f;
    control_command(m, "level");
    if(m->mode != M_HOLD) master_stop(m, F_POSE);
}

bus_frame_t master_step(master_t* m, imu_t base, imu_t load, bool fresh, bool bus_ok, bool on_time)
{
    ++m->tick;
    m->transport_ok = bus_ok && on_time;
    if(fresh && on_time)
    {
        observe(m, base, load);
    }
    else
    {
        m->imu_ready = false;
        m->mount.base_still = 0;
        m->calibration = 0;
        m->homed = false;
        m->learned = 0;
    }
    for(unsigned i = 0; i < 3; ++i)
    {
        m->joint[i] = remainderf(m->pos[i] - m->zero[i], tau);
    }
    bool aligned = available(m, true);
    if(!aligned || !m->homed) m->mount.active = false;
    if(m->homed && !aligned)
    {
        m->homed = false;
        m->learned = 0;
    }
    if(m->mode != M_IDLE)
    {
        if(!on_time)
        {
            master_stop(m, F_TIME);
        }
        else if(!fresh)
        {
            master_stop(m, F_IMU);
        }
        else if(!bus_ok)
        {
            master_stop(m, F_CAN);
        }
        else if(!available(m, m->mode != M_ALIGN) || (m->mode >= M_SUPPORT_ARM && !absolute_ready(m)))
        {
            master_stop(m, F_AXIS);
        }
    }
    if(m->level_pending) requested_level_step(m);
    if(m->mode == M_ALIGN)
    {
        /* 电角对齐期间只能有选中的轴处在 ALIGN；任何轴进入电流运行均撤销命令。 */
        for(unsigned i = 0; i < 3; ++i)
        {
            if((m->flags[i] & AX_RUNNING) || (i != m->selected && (m->flags[i] & AX_ALIGNING)))
            {
                master_stop(m, F_AXIS);
                break;
            }
        }
        if(m->mode == M_ALIGN && (m->flags[m->selected] & AX_ALIGNED))
        {
            master_stop(m, 0);
        }
        else if(m->mode == M_ALIGN)
        {
            bool loaded_yaw = m->selected == 0 && m->has_yaw_trace && m->tick - m->yaw_trace_seen < 75;
            bool loaded_roll = m->selected == 1 && (m->flags[1] & AX_ALIGNING);
            unsigned timeout = (loaded_yaw || loaded_roll) ? (LOADED_ALIGN_TIMEOUT_MS + 200u) / 2u : 1000u;
            if(m->tick - m->since > timeout) master_stop(m, F_ALIGN);
        }
    }
    if(m->mode == M_LEARN)
    {
        m->rotation = vadd(m->rotation, vscale(m->load.gyro, dt));
        if(vnorm(m->base.gyro) > 0.08f || m->tick - m->since > 7500 ||
           (m->powered_learn ? !identify_step(m) : !bridges_stopped(m)))
        {
            master_stop(m, F_LEARN);
        }
        for(unsigned i = 0; i < 3; ++i)
        {
            if(i != m->selected && fabsf(m->joint[i] - m->start[i]) > 0.025f)
            {
                master_stop(m, F_LEARN);
            }
        }
    }
    if(m->mode == M_HOLD)
    {
        if(m->mount.active)
        {
            /* 无上位机时也执行相对竖直方向 80° 的手柄倾角保护。 */
            vec3 g = m->base.accel;
            float norm = vnorm(g);
            if(norm > 0.75f && norm < 1.25f && g.z < 0.17364818f * norm) master_stop(m, F_TRAVEL);
            if(!absolute_ready(m)) master_stop(m, F_POSE);
            for(unsigned i = 0; i < 3; ++i)
            {
                float absolute = m->mount.dir[i] * code_delta(m->pose[i].raw, m->mount.raw[i]) * (tau/16384.0f);
                if(m->pose[i].direction != m->mount.dir[i] || fabsf(absolute - m->joint[i]) > 0.025f)
                    master_stop(m, F_POSE);
                if(!stab_within_travel(i, absolute)) master_stop(m, F_TRAVEL);
            }
        }
        for(unsigned i = 0; i < 3; ++i)
        {
            if((m->flags[i] & AX_ALIGNING) || (m->tick - m->since >= 5 && !(m->flags[i] & AX_RUNNING)))
            {
                master_stop(m, F_AXIS);
            }
        }
        const imu_t* handle = m->mount.active && m->mount.handle_gyro_calibrated && m->s.level
                            ? &m->base : NULL;
        if(m->mode == M_HOLD && !stab_control(&m->s, m->load.gyro, m->joint, handle, dt))
        {
            master_stop(m, F_TRAVEL);
        }
        if(m->mode == M_HOLD && m->s.level && !m->mount.work_valid)
        {
            vec3 v = m->s.attitude.v;
            if(m->mount.base_still >= 250 && v.x*v.x + v.y*v.y <= 0.00007615f &&
               vnorm(m->load.gyro) < 0.02618f && absolute_ready(m))
            {
                if(++m->mount.level_still == 500)
                {
                    for(unsigned i = 0; i < 3; ++i) m->mount.work[i] = m->pose[i].raw;
                    m->mount.work_valid = true;
                }
            }
            else m->mount.level_still = 0;
        }
        /* 每拍检查底座是否运动，允许斜置停稳。运动期间不累计调平超时。 */
        if(m->mode == M_HOLD && m->s.level)
        {
            if(vnorm(m->base.gyro) >= 0.02618f || fabsf(vnorm(m->base.accel) - 1) >= 0.06f)
            {
                m->level_progress_tilt = -1;
            }
            else if((m->tick - m->since) % 50u == 0)
            {
                quat q = m->s.attitude;
                float tilt = acosf(fmaxf(-1, fminf(1, 1 - 2 * (q.v.x*q.v.x + q.v.y*q.v.y))));
                if(tilt <= 0.03491f) m->level_progress_tilt = -1;
                /* 小误差按剩余倾角的 10% 判断进展，超过约 5° 后沿用 0.5° 标准。 */
                else if(m->level_progress_tilt < 0 || m->level_progress_tilt - tilt >=
                        fminf(0.00873f, 0.10f*m->level_progress_tilt))
                {
                    m->level_progress_tilt = tilt;
                    m->level_progress_tick = m->tick;
                }
                else if(m->tick - m->level_progress_tick >= 1000) master_stop(m, F_POSE);
            }
        }
    }
    if(m->mode >= M_SUPPORT_ARM) support_step(m);
    bus_frame_t f = {.id = CMD_ID};
    f.data[1] = ++m->seq;
    if(m->mode == M_ALIGN)
    {
        f.data[0] = (uint8_t)(BUS_ALIGN_YAW + m->selected);
    }
    if(m->mode == M_HOLD || m->mode == M_SUPPORT || (m->mode == M_LEARN && m->powered_learn))
    {
        f.data[0] = BUS_RUN;
        for(unsigned i = 0; i < 3; ++i)
        {
            bus_put(f.data + 2 + 2 * i, (int)roundf(m->s.iq[i] * 1000));
        }
    }
    if(f.data[0] != BUS_STOP)
    {
        m->stop_frames = 0;
    }
    else if(m->stop_frames < MAX_ACK_LAG + 1)
    {
        ++m->stop_frames;
    }
    return f;
}
