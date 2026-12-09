/* 2 ms 节拍由 SysTick 产生。SPI、CAN 和命令解析在前台串行执行，主控不抢占三块轴板的电流环。 */
#include "board.h"
#include "control.h"
#include "fw_gateway.h"
#include "master_layout.h"
#include "gd32f4xx.h"
#include <stdio.h>
#include <string.h>

static volatile unsigned ticks;
static master_t master;
static fw_gateway_t gateway;
static bool wave_mode, wave_gravity, wave_phase;
/* 普通命令和状态变化只报摘要；人工查询和电脑验板需要完整的逐轴回执。 */
static enum { REPORT_NONE, REPORT_BRIEF, REPORT_DETAIL } pending_report = REPORT_BRIEF;

__attribute__((used, section("IMAGE_TAG"))) const uint8_t master_identity[8] = {
    'G', 'M', 'A', '1', MASTER_NODE, 1, 0, 0
};

void SysTick_Handler(void)
{
    ++ticks;
}

/* 通道顺序见整机调试说明。角度 rad，角速度 rad/s，电流 A。 */
static void telemetry(unsigned boot, unsigned flags)
{
    const stabilizer_t* s = &master.s;
    float values[MASTER_CHANNELS + PHASE_CHANNELS] = {(master.tick % 5000000u) * 0.002f, master.mode, master.fault,
        master.result, boot, flags, master.calibration, master.homed, master.learned, master.selected,
        s->attitude.w, s->attitude.v.x, s->attitude.v.y, s->attitude.v.z, s->error.x, s->error.y, s->error.z,
        master.load.gyro.x, master.load.gyro.y, master.load.gyro.z, master.joint[0], master.joint[1],
        master.joint[2], s->iq[0], s->iq[1], s->iq[2], master.measured_iq[0], master.measured_iq[1],
        master.measured_iq[2], master.flags[0], master.flags[1], master.flags[2], master.base.gyro.x,
        master.base.gyro.y, master.base.gyro.z, s->rate_ref.x, s->rate_ref.y, s->rate_ref.z, s->limit,
        master.seq};
    if(wave_gravity)
    {
        values[35] = master.base.accel.x;
        values[36] = master.base.accel.y;
        values[37] = master.base.accel.z;
    }
    if(wave_phase) master_phase_channels(&master, values+MASTER_CHANNELS);
    master_wave(values, wave_phase ? MASTER_CHANNELS + PHASE_CHANNELS : MASTER_CHANNELS);
}

/* 将显式 status 查询的诊断字段接在摘要之后。AGE_MS 和 ACK 供升级工具核对三轴回执。 */
static void status_detail(char* message, size_t capacity, unsigned boot, unsigned flags)
{
    static const char* const names[] = {"YAW", "ROLL", "PITCH"};
    snprintf(message, capacity,
        " BOOT=0x%X BASE=%u LOAD=%u CAN=%u TIME=%u "
        "CAL=%u/500 HOME=%u LEARN=0x%X SEQ=%u MOUNT=%u LEVEL_PENDING=%u\r\n",
        boot, flags & 1u,
        (flags >> 1) & 1u, (flags >> 2) & 1u, (flags >> 3) & 1u, master.calibration,
        (unsigned)master.homed, master.learned, (unsigned)master.seq, (unsigned)master.mount.active,
        (unsigned)master.level_pending);
    if(master.mount.work_valid)
    {
        size_t used = strlen(message);
        snprintf(message+used, capacity-used, "WORK ABS=%u/%u/%u\r\n",
            (unsigned)master.mount.work[0], (unsigned)master.mount.work[1], (unsigned)master.mount.work[2]);
    }
    for(unsigned i = 0; i < 3; ++i)
    {
        size_t used = strlen(message);
        if(!(master.axes_seen & (1u << i)))
        {
            snprintf(message + used, capacity - used, "%s NO_FRAME\r\n", names[i]);
            continue;
        }
        snprintf(message + used, capacity - used,
            "%s FLAGS=0x%02X FAULT=0x%04X AGE_MS=%u ACK=%u JOINT_mrad=%d IQ_mA=%d ABS=%d\r\n",
            names[i], (unsigned)master.flags[i], (unsigned)master.axis_faults[i],
            2u * (master.tick - master.seen[i]), (unsigned)master.ack[i],
            (int)(master.joint[i] * 1000), (int)(master.measured_iq[i] * 1000),
            master.pose[i].valid && master.tick - master.pose[i].seen < 12 ? (int)master.pose[i].raw : -1);
    }
    if(master.has_yaw_trace && master.tick - master.yaw_trace_seen < 75)
    {
        const yaw_trace_t* tr = &master.yaw_trace;
        const align_point_t* p = tr->point;
        size_t used = strlen(message);
        snprintf(message + used, capacity - used,
            "YAW_CAL TRY=%u ENTRY=%u START=%u/%u/%u SWEEP=%u/%u/%u RETURN=%u/%u/%u\r\n",
            (unsigned)tr->attempt, (unsigned)tr->entry,
            (unsigned)p[0].result,(unsigned)p[0].ms,(unsigned)p[0].raw,
            (unsigned)p[1].result,(unsigned)p[1].ms,(unsigned)p[1].raw,
            (unsigned)p[2].result,(unsigned)p[2].ms,(unsigned)p[2].raw);
    }
}

/* 文本经 DMA 发出；仅在上一帧发送结束后复用静态缓冲区。 */
static void send_status(unsigned boot, unsigned flags)
{
    static const char* const modes[] = {"IDLE", "ALIGN", "LEARN", "HOLD", "SUPPORT_ARM", "", "SUPPORT"};
    static const char* const results[] = {"NONE", "OK", "REJECT", "SYNTAX"};
    static char message[720];
    const char* mode = master.powered_learn ? "IDENTIFY" :
        (master.mode == M_HOLD && master.s.level ? "LEVEL" : modes[master.mode]);
    snprintf(message, sizeof(message), "MASTER %s CMD=%s FAULT=0x%02X", mode, results[master.result], master.fault);
    size_t used = strlen(message);
    if(pending_report == REPORT_DETAIL)
        status_detail(message + used, sizeof(message) - used, boot, flags);
    else
        memcpy(message + used, "\r\n", 3);
    master_uart_send(message, (unsigned)strlen(message));
    pending_report = REPORT_NONE;
}

static void uart_poll(void)
{
    static char line[72];
    static unsigned len;
    static bool discard;
    int ch = master_uart();
    if(ch == -1)
    {
        return;
    }
    if(ch == '\r' || ch == '\n')
    {
        if(discard)
        {
            if(gateway.phase != FW_NORMAL)
                memcpy(gateway.reply, "FW ERROR SYNTAX\r\n", sizeof("FW ERROR SYNTAX\r\n"));
            else
            {
                master.result = 3;
                if(pending_report == REPORT_NONE) pending_report = REPORT_BRIEF;
            }
        }
        else if(len)
        {
            line[len] = 0;
            bool was_updating = gateway.phase != FW_NORMAL;
            if(!was_updating && !strcmp(line, "fw id"))
            {
                const volatile uint32_t* meta = (const volatile uint32_t*)MASTER_META_BASE;
                snprintf(gateway.reply, sizeof(gateway.reply), "FW MASTER APP %u %08X\r\n", meta[1], meta[2]);
                wave_mode = false;
                pending_report = REPORT_NONE;
            }
            else if(fw_gateway_line(&gateway, line, master.mode == M_IDLE, ticks))
            {
                wave_mode = false;
                pending_report = REPORT_NONE;
                if(was_updating && gateway.phase == FW_NORMAL)
                {
                    /* 驱动可能已换镜像或复位。所有反馈、IMU 静止校准、中位和轴向从头建立。 */
                    memset(&master, 0, sizeof(master));
                }
            }
            else if(!strcmp(line, "wave") || !strcmp(line, "wave level") || !strcmp(line, "wave phase"))
            {
                wave_gravity = line[4] != 0;
                wave_phase = !strcmp(line, "wave phase");
                wave_mode = true;
            }
            else
            {
                if(!strcmp(line, "text") || !strcmp(line, "status"))
                {
                    wave_mode = false;
                    pending_report = REPORT_DETAIL;
                }
                else
                {
                    master_command(&master, line);
                    if(pending_report == REPORT_NONE) pending_report = REPORT_BRIEF;
                }
            }
        }
        discard = false;
        len = 0;
    }
    else if(ch < 32 || ch > 126 || len == sizeof(line) - 1)
    {
        discard = true;
    }
    else if(!discard)
    {
        line[len++] = (char)ch;
    }
}

/* 从这里跟一拍主控程序：收三轴反馈和串口指令，读两颗 IMU，
 * master_step 决定三轴下一拍的命令，再通过 CAN 送到驱动板。 */
int main(void)
{
    unsigned boot = master_init(), previous = 0;
    uint32_t last = 0;
    unsigned last_mode = M_IDLE, last_fault = 0, flags = 0;
    SysTick_Config(SystemCoreClock / 500u);
    for(;;)
    {
        bus_frame_t rx;
        if(bus_read(&rx))
        {
            if(gateway.phase == FW_NORMAL)
                master_feedback(&master, &rx);
            else
                fw_gateway_ack(&gateway, &rx);
        }
        uart_poll();
        unsigned tick = ticks;
        fw_gateway_tick(&gateway, tick);
        if(gateway.phase == FW_MASTER_RESET)
        {
            MASTER_COOKIE = MASTER_ENTER_BOOT;
            __DSB();
            NVIC_SystemReset();
        }
        if(gateway.reply[0] && master_uart_idle())
        {
            /* DMA 工作时仍可解析下一条串口输入，发送缓冲必须和解析状态分开。 */
            static char tx_line[sizeof(gateway.reply)];
            memcpy(tx_line, gateway.reply, sizeof(tx_line));
            master_uart_send(tx_line, (unsigned)strlen(tx_line));
            gateway.reply[0] = 0;
        }
        if(gateway.phase != FW_NORMAL)
        {
            /* 维护模式独占 CAN，不调用姿态状态机或发送周期给定。 */
            previous = tick;
            last = 0;
            continue;
        }
        if(tick == previous)
        {
            continue;
        }
        uint32_t now = DWT->CYCCNT, period = now - last;
        bool on_time = tick - previous == 1 && (!last || (period > 216000u && period < 264000u));
        previous = tick;
        last = now;
        imu_t base = {0}, load = {0};
        bool b = !(boot & 2) && imu_sample(0, &base);
        bool l = !(boot & 4) && imu_sample(1, &load);
        bool can_ok = !(boot & 1) && !bus_offline();
        bus_frame_t cmd = master_step(&master, base, load, b && l, can_ok, on_time);
        /* 本拍若已超出运算预算，在请求新电流前改发 STOP。轴板也独立检查报文年龄。 */
        if(DWT->CYCCNT - now >= 180000u)
        {
            master_stop(&master, 4);
            cmd.data[0] = BUS_STOP;
        }
        if(!bus_send(&cmd) && master.mode != M_IDLE)
        {
            master_stop(&master, 2);
        }
        flags = (b ? 1u : 0u) | (l ? 2u : 0u) | (can_ok ? 4u : 0u) | (on_time ? 8u : 0u);
        if(master.mode != last_mode || master.fault != last_fault)
        {
            if(pending_report == REPORT_NONE) pending_report = REPORT_BRIEF;
            last_mode = master.mode;
            last_fault = master.fault;
        }
        if(wave_mode && master.tick % 5 == 0)
        {
            telemetry(boot, flags);
        }
        else if(!wave_mode && pending_report != REPORT_NONE && master_uart_idle())
        {
            send_status(boot, flags);
        }
        gpio_bit_write(GPIOB, GPIO_PIN_1, master.mode == M_HOLD ? RESET : SET);
    }
}
