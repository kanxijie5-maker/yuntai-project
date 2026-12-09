/* 驱动侧 CAN：校验命令序号，从三轴给定中取出本轴的值，再向主控回报状态、
 * 编码器和电流。链路超时会让本轴退出出力，即使主控已无法发来停机命令。 */
#include "network.h"
#include <math.h>

/* STOP 是重新同步的起点。重复帧或乱序给定均不能给链路看门狗续期。 */
bool axis_net_receive(axis_link_t* link, axis_t* a, const bus_frame_t* f, unsigned node, bool ready)
{
    if(f->id != CMD_ID || node >= AXES)
    {
        return false;
    }
    unsigned op = f->data[0];
    uint8_t seq = f->data[1], advance = (uint8_t)(seq - link->seq);
    command_t cmd = {.op = STOP};
    if(op == BUS_STOP)
    {
        if(a->mode != IDLE && a->mode != FAULT)
        {
            axis_command(a, &cmd, false);
        }
        link->synchronized = true;
    }
    else
    {
        if(!link->synchronized || !advance || advance > 8 || op > BUS_ALIGN_PITCH)
        {
            return false;
        }
        if(op == BUS_RUN)
        {
            int ma = bus_i16(&f->data[2 + 2 * node]);
            if(ma < -GIMBAL_IQ_MAX_MA || ma > GIMBAL_IQ_MAX_MA || !ready || !a->aligned)
            {
                return false;
            }
            cmd.op = SET_IQ;
            cmd.value[0] = ma / 1000.0f;
            axis_command(a, &cmd, ready);
            if(a->command_result != 1)
            {
                return false;
            }
        }
        else if(op == BUS_ALIGN_YAW + node && link->op != op)
        {
            cmd.op = START_ALIGN;
            axis_command(a, &cmd, ready);
            if(a->command_result != 1)
            {
                return false;
            }
        }
        else if(op != BUS_ALIGN_YAW + node && a->mode != IDLE && a->mode != FAULT)
        {
            axis_command(a, &cmd, false);
        }
    }
    link->seq = seq;
    link->op = (uint8_t)op;
    link->last_tick = a->tick;
    return true;
}

void axis_net_watch(axis_link_t* link, axis_t* a, bool offline)
{
    if(offline || a->tick - link->last_tick >= CONTROL_HZ / 100u)
    {
        if(a->mode > IDLE && a->mode < FAULT)
        {
            axis_trip(a, LINK_TIMEOUT);
        }
        link->synchronized = false;
    }
}

/* 每 2 ms 回传一次。节点号同时决定反馈 ID 和 0x180 给定帧内的电流槽。 */
bus_frame_t axis_net_feedback(const axis_link_t* link, const axis_t* a, unsigned node, bool ready)
{
    bus_frame_t f = {.id = STATUS_ID + node};
    f.data[0] = (ready && a->mode != FAULT ? AX_READY : 0) | (a->aligned ? AX_ALIGNED : 0) |
        (a->mode == CURRENT ? AX_RUNNING : 0) | (a->mode == ALIGN ? AX_ALIGNING : 0) |
        (a->mode == FAULT ? AX_FAULT : 0);
    f.data[1] = link->seq;
    bus_put(&f.data[2], (int)roundf(1000.0f * remainderf(a->position, TAU_F)));
    bus_put(&f.data[4], (int)roundf(1000.0f * a->iq));
    bus_put(&f.data[6], (int)a->faults);
    return f;
}

/* 每 10 ms 回传一次 14 位单圈原码。方向在电角对齐成功后才有效。 */
bus_frame_t axis_net_absolute(const axis_t* a, unsigned node)
{
    bus_frame_t f = {.id = ABS_ID + node};
    f.data[0] = 1; /* 报文格式版本 */
    f.data[1] = a->encoder_seen ? 1u : 0u;
    bus_put(f.data + 2, a->last_count);
    bus_put(f.data + 4, a->aligned ? a->direction : 0);
    return f;
}

/* 高四位为窗口序号，低十二位为全部三相在这个窗口的最大绝对值（mA）。 */
bus_frame_t axis_net_phase(const sample_t* sample, unsigned node, unsigned sequence, float peak, bool valid)
{
    bus_frame_t f = {.id = PHASE_ID + node};
    unsigned magnitude = PHASE_INVALID;
    if(valid && peak >= 0 && peak < 4.0945f)
    {
        magnitude = (unsigned)roundf(1000.0f * peak);
        for(unsigned i = 0; i < 3; ++i)
            bus_put(f.data+2*i, (int)roundf(1000.0f * sample->phase[i]));
    }
    bus_put(f.data+6, (int)(((sequence & 15u) << 12) | magnitude));
    return f;
}

bus_frame_t axis_net_yaw_trace(const axis_t* a, unsigned index)
{
    const align_point_t* p = &a->yaw_trace.point[index];
    bus_frame_t f = {.id = YAW_TRACE_ID};
    f.data[0] = a->yaw_trace.attempt;
    f.data[1] = (uint8_t)((p->result << 4) | index);
    bus_put(f.data + 2, a->yaw_trace.entry);
    bus_put(f.data + 4, p->ms);
    bus_put(f.data + 6, p->raw);
    return f;
}
