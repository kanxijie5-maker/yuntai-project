/* 单轴驱动与 CAN 适配层共用的状态、物理量和保护位。 */
#ifndef AXIS_FOC_H
#define AXIS_FOC_H
#include <stdbool.h>
#include <stdint.h>
#include "timing.h"
#include "../Common/gimbal_bus.h"

#define POLE_PAIRS 14
#define PI_F 3.14159265359f
#define TAU_F (2.0f * PI_F)
#define IQ_LIMIT GIMBAL_IQ_MAX_A
#define ALIGN_RETURN_STEP 13000u
#define ALIGN_RETURN_LIMIT_RAD 0.4f /* 扫动回程相对起点容差，单位为电弧度。 */

enum mode { IDLE = 0, ALIGN = 1, CURRENT = 3, FAULT = 6 };

/* 当前模式决定原始单相跳闸线，独立于主控可调的 Iq 给定。 */
static inline float axis_phase_trip_limit(enum mode mode)
{
    return mode == CURRENT ? 1.00f : 0.65f;
}
enum trip
{
    DRIVER = 1, ENCODER = 2, SUPPLY = 4, OVERCURRENT = 8, SAMPLING = 16,
    ALIGNMENT = 32, LINK_TIMEOUT = 64, DEADLINE = 128, CONFIG = 256, LOCAL_STOP = 512
};
enum operation { STOP, START_ALIGN, SET_IQ };
enum loop_id { D_LOOP, Q_LOOP };

typedef struct
{
    enum operation op;
    float value[1]; /* SET_IQ 的给定电流，单位 A。 */
} command_t;

typedef struct
{
    float phase[3], bus; /* 相电流 A，桥母线 V。 */
    uint16_t encoder; /* AS5048A 的 14 位单圈码。 */
    unsigned errors; /* 本组采样的异常原因，对应 enum trip。 */
} sample_t;

typedef struct { float integral; } current_pi_t;
typedef struct
{
    enum mode mode;
    unsigned faults, elapsed, tick, command_result;
    bool aligned, encoder_seen;
    int direction; /* 电角正向转动对应编码器计数增加或减少。 */
    uint16_t last_count;
    int64_t counts, origin, align_start; /* 分别是累计计数、电角对齐原点和扫动起点。 */
    unsigned align_clock, quiet_since;
    int64_t quiet_min, quiet_max;
    bool wait_for_settle;
    yaw_trace_t yaw_trace;
    int sweep_counts; /* 正扫的有符号编码器位移；回程用它确认转动方向相反。 */
    float position, angle; /* 连续机械角和回绕电角，单位 rad。 */
    float target, iq_ref, id, iq; /* 指令、执行给定及反馈，单位 A。 */
    float vd, vq, duty[3]; /* 电流环输出的 d/q 电压，以及供定时器提交的 A/B/C 占空比。 */
    current_pi_t pid[2];
} axis_t;

void axis_init(axis_t* a);
void axis_trip(axis_t* a, unsigned reason);
void axis_command(axis_t* a, const command_t* c, bool ready);
void axis_step(axis_t* a, const sample_t* s);
bool encoder_frame_ok(uint16_t word);
uint16_t spi_even_parity(uint16_t word, uint16_t parity_bit);
#endif
