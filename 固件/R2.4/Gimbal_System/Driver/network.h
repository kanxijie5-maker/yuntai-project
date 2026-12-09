/* 该接口仅由 ADC 中断调用；返回 true 代表接收了一条有效的主控帧。 */
#ifndef AXIS_NETWORK_H
#define AXIS_NETWORK_H
#include "foc.h"
#include "../Common/gimbal_bus.h"

typedef struct
{
    unsigned last_tick;
    uint8_t seq, op;
    bool synchronized;
} axis_link_t;

bool axis_net_receive(axis_link_t* link, axis_t* a, const bus_frame_t* frame, unsigned node, bool ready);
void axis_net_watch(axis_link_t* link, axis_t* a, bool offline);
bus_frame_t axis_net_feedback(const axis_link_t* link, const axis_t* axis, unsigned node, bool ready);
bus_frame_t axis_net_absolute(const axis_t* axis, unsigned node);
bus_frame_t axis_net_phase(const sample_t* sample, unsigned node, unsigned sequence, float peak, bool valid);
bus_frame_t axis_net_yaw_trace(const axis_t* axis, unsigned point);
#endif
