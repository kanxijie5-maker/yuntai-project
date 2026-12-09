/* 三轴共用经典 CAN 标准数据帧。电流用 mA，反馈的机械角用 mrad，低字节在前。 */
#ifndef GIMBAL_BUS_H
#define GIMBAL_BUS_H
#include <stdbool.h>
#include <stdint.h>

enum
{
    CMD_ID = 0x180,
    STATUS_ID = 0x190,
    ABS_ID = 0x198, /* 0x198～19A：原始绝对角，独立于对齐后的相对角反馈。 */
    YAW_TRACE_ID = 0x19c,
    PHASE_ID = 0x1a0, /* 0x1a0～1a2：三个有符号相电流 mA、窗口序号和 10 ms 峰值。 */
    PHASE_INVALID = 0xfff,
    PHASE_CHANNELS = 18,
    GIMBAL_IQ_MAX_MA = 1000, /* 调平/保持每轴允许的最大有符号给定幅值。 */
    LOADED_ALIGN_TIMEOUT_MS = 4800,
    AXES = 3
};

#define GIMBAL_IQ_MAX_A (GIMBAL_IQ_MAX_MA / 1000.0f)

/* 航向对齐记录独立于控制反馈。三个位置按起点、正扫终点、回程终点排列。 */
enum { ALIGN_PENDING, ALIGN_OK, ALIGN_RANGE, ALIGN_TIMEOUT, ALIGN_POLARITY };
typedef struct { uint16_t ms, raw; uint8_t result; } align_point_t;
typedef struct
{
    uint8_t attempt;
    uint16_t entry;
    align_point_t point[3];
} yaw_trace_t;

enum
{
    BUS_STOP,
    BUS_RUN,
    BUS_ALIGN_YAW,
    BUS_ALIGN_ROLL,
    BUS_ALIGN_PITCH
};

enum
{
    AX_READY = 1,
    AX_ALIGNED = 2,
    AX_RUNNING = 4,
    AX_FAULT = 8,
    AX_ALIGNING = 16
};

/* 0x180 的字节依次为操作、序号和三组 int16 电流。0x190～192 回传状态、收到的序号、
 * 相对电角标定原点的机械角、实测 Iq 和轴级故障位。 */
typedef struct
{
    unsigned id;
    uint8_t data[8];
} bus_frame_t;

static inline int bus_i16(const uint8_t* p)
{
    unsigned v = p[0] | ((unsigned)p[1] << 8);
    return v >= 32768u ? (int)v - 65536 : (int)v;
}

static inline void bus_put(uint8_t* p, int v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)((uint16_t)v >> 8);
}

bool bus_init(unsigned filter_id, unsigned mask);
void bus_add_filter(unsigned number, unsigned id, unsigned mask);
bool bus_send(const bus_frame_t* frame);
bool bus_read(bus_frame_t* frame);
bool bus_offline(void);
#endif
