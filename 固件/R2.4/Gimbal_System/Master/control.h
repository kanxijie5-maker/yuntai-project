#ifndef MASTER_CONTROL_H
#define MASTER_CONTROL_H
#include "gimbal_bus.h"
#include "stabilizer.h"

enum
{
    M_IDLE,
    M_ALIGN,
    M_LEARN,
    M_HOLD,
    M_SUPPORT_ARM,
    M_SUPPORT = 6 /* 保留实测波形使用的模式编号。 */
};

typedef struct
{
    uint16_t raw, anchor, run_target; /* 编码器原码、静止检测起点、接管瞬间的 RAM 目标。 */
    unsigned seen, still_since, tracking_ticks; /* 时间单位为主控 2 ms 拍。 */
    int direction;
    bool valid;
    float velocity, ref_error, integral; /* 原码正向速度 rad/s；目标与轨迹之差 rad；积分电流 A。 */
} pose_axis_t;

typedef struct
{
    stabilizer_t s;
    unsigned tick, mode, fault, result; /* 2 ms 拍数、运行状态、停机原因、串口命令结果。 */
    unsigned selected, since; /* 当前辨识或对齐的轴号，进入该状态时的拍数。 */
    unsigned level_progress_tick; /* 最近一次确认真实平台朝水平靠近的 2 ms 节拍。 */
    float level_progress_tilt; /* rad；负值表示在水平附近或等待第一次检查。 */
    unsigned calibration, learned; /* 连续静止样本计数，及已完成安装轴向辨识的三位标志。 */
    uint8_t seq, flags[3], ack[3]; /* 主控发出的序号、轴板状态、各轴回显的最后有效序号。 */
    uint8_t stop_frames; /* 最近连续发出的 STOP 帧数，饱和到最大允许应答延迟再加一。 */
    uint16_t axis_faults[3]; /* 驱动板反馈的原始故障位，对应 status 中 Y/R/P 的 fault。 */
    unsigned seen[3], axes_seen; /* 每轴最后一帧的到达拍数，及上电后已见节点位图。 */
    float pos[3], zero[3], joint[3]; /* 轴板机械角、home 记录的中位、当前相对中位的角度，单位 rad。 */
    float measured_iq[3], start[3]; /* 轴板反馈的 Iq（A），以及 learn 开始时的关节角（rad）。 */
    vec3 bias_sum[2], bias[2]; /* 底座、负载陀螺静止时的采样和及平均零偏，零偏单位 rad/s。 */
    vec3 gravity_sum, rotation; /* 初始重力向量的采样和，以及辨识期间的负载角速度积分（rad）。 */
    bool powered_learn;
    unsigned identify_turn, identify_still; /* 去程确认的拍号，以及本段连续停稳拍数。 */
    float learn_peak; /* 正向停稳时的编码器位移 rad，用于独立检查回程。 */
    vec3 learn_forward; /* 正程由负载陀螺积分得到的单位轴向。 */
    imu_t base, load;
    struct {
        int16_t ma[3];
        uint16_t peak;
        unsigned seen, sequence;
        bool received;
    } phases[3];
    bool homed, imu_ready, level_pending;
    pose_axis_t pose[3];
    struct {
        unsigned count, base_still, level_still;
        uint16_t raw[3], work[3];
        int dir[3];
        vec3 axis[3];
        bool active, work_valid, handle_gyro_calibrated;
    } mount;
    bool transport_ok;
    yaw_trace_t yaw_trace;
    unsigned yaw_trace_seen;
    bool has_yaw_trace;
} master_t;

void master_feedback(master_t* m, const bus_frame_t* f);
void master_phase_channels(const master_t* m, float out[PHASE_CHANNELS]);
void master_stop(master_t* m, unsigned reason);
void master_command(master_t* m, const char* line);
bus_frame_t master_step(master_t* m, imu_t base, imu_t load, bool fresh, bool bus_ok, bool on_time);
#endif
