/* 三轴共用的驱动入口。三个 Keil 目标用 GIMBAL_NODE 选择航向、横滚或俯仰。
 * 采样中断负责执行主控给定和及时关桥；前台负责上电准备和 J6 的人工查询、停机。 */
#include "board.h"
#include "network.h"
#include "../Common/update_protocol.h"
#include "gd32f30x.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#if !defined(GIMBAL_NODE) || GIMBAL_NODE < 0 || GIMBAL_NODE > 2
#error "Select Driver_Yaw, Driver_Roll or Driver_Pitch"
#endif

/* Bootloader 和打包工具用固定地址的签名核对硬件代际与轴号。 */
__attribute__((used, section("IMAGE_TAG"))) const uint8_t app_identity[8] = {
    'G', 'A', 'X', '1', GIMBAL_NODE, FW_VERSION, 0, 0
};

static axis_t axis;
static axis_link_t link;
static raw_t raw;
static sample_t sample;
static unsigned live, offsets[3], zero_count, cal_start;
static unsigned phase_samples, phase_sequence;
static float phase_peak;
static uint32_t last_adc_cycle;
static bool hiz, calibrated;
static volatile bool settled, local_stop;
static const char* volatile trip_site; /* 中断记录首次故障，前台据此提示一次。 */

/* 进入高阻待机后，连续 256 组同步电流全接近 PA4 中点才允许主控对齐或给 Iq。 */
static void read_currents(void)
{
    memset(sample.phase, 0, sizeof(sample.phase));
    if(!hiz)
        return;
    if(board_is_off())
    {
        sample.errors |= DRIVER;
        return;
    }
    if(!calibrated)
    {
        bool eligible = !(sample.errors & (CONFIG | DRIVER | SAMPLING | DEADLINE)) &&
            sample.bus >= 8 && sample.bus <= 15;
        calibrated = board_zero_sample(&raw, eligible, offsets, &zero_count);
        if(!calibrated)
            return;
    }
    for(unsigned i = 0; i < 3; ++i)
    {
        float offset = offsets[i] / 256.0f;
        sample.phase[i] = (raw.adc[i] - offset) * (3.3f / (4095.0f * 0.30f));
        if(raw.adc[i] < 10 || raw.adc[i] > 4085 || fabsf(offset - raw.mid) > 100)
            sample.errors |= SAMPLING;
        if(fabsf(sample.phase[i]) >= axis_phase_trip_limit(axis.mode))
            sample.errors |= OVERCURRENT;
    }
    if(fabsf(sample.phase[0] + sample.phase[1] + sample.phase[2]) > 0.16f)
        sample.errors |= SAMPLING;
}

static bool ready(void)
{
    return hiz && calibrated && !live && axis.encoder_seen && axis.mode != FAULT;
}

/* 所有命令和占空比都在同一采样上下文消费。主循环只置串口停机标志或复制状态。 */
void ADC0_1_IRQHandler(void)
{
    uint32_t now = DWT->CYCCNT;
    adc_interrupt_flag_clear(ADC0, ADC_INT_EOIC);
    sample.errors = 0;
    uint32_t count = TIMER_CNT(TIMER0);
    if(TIMER_CH3CV(TIMER0) != TOP - TRIGGER_LEAD || !(TIMER_CTL0(TIMER0) & TIMER_CTL0_DIR) ||
        TIMER_CNT(TIMER1) != 0 || count < 1550u || count > 2400u ||
        (last_adc_cycle && (now - last_adc_cycle < 10500u || now - last_adc_cycle > 13500u)))
        sample.errors |= DEADLINE;
    last_adc_cycle = now;
    board_sample(&raw, &sample, axis.tick % 100u == 0);
    read_currents();
    if(!(sample.bus >= 8 && sample.bus <= 15))
        sample.errors |= SUPPLY;
    live = sample.errors;
    bool phase_valid = calibrated && hiz && !board_is_off() && !(live & ~OVERCURRENT);
    if(hiz && axis.mode == IDLE)
    {
        if(live)
            axis.aligned = false;
        unsigned reason = live & ~ENCODER;
        if(!calibrated && axis.tick - cal_start >= CONTROL_HZ / 10u)
            reason |= SAMPLING;
        if(reason)
            axis_trip(&axis, reason);
    }
    if(local_stop)
    {
        local_stop = false;
        axis_trip(&axis, LOCAL_STOP);
    }
    bool offline = bus_offline();
    axis_net_watch(&link, &axis, offline);
    bus_frame_t frame;
    if(!offline && bus_read(&frame))
    {
        /* 只在停机态且硬件 PWM 已关闭时处理本轴的升级握手。复位后由引导程序应答。 */
        if(frame.id == FW_REQ_ID + GIMBAL_NODE && frame.data[0] == FW_HELLO &&
            fw_get24(frame.data + 1) == 0 && fw_get32(frame.data + 4) == FW_HELLO_MAGIC &&
            (axis.mode == IDLE || axis.mode == FAULT) && !(TIMER_CCHP(TIMER0) & TIMER_CCHP_POEN))
        {
            bridge_off();
            if(board_is_off())
                NVIC_SystemReset();
        }
        else
            axis_net_receive(&link, &axis, &frame, GIMBAL_NODE, ready());
    }

    /* sample 是这一轴的实测值。axis_step 算出三相 PWM 占空比，
     * 下方的 bridge_set 在对齐或电流闭环时把它们交给本轴功率桥。 */
    axis_step(&axis, &sample);
    bool active = axis.mode == ALIGN || axis.mode == CURRENT;
    if(active && DWT->CYCCNT - now >= COMMIT_BUDGET)
        axis_trip(&axis, DEADLINE);
    else if(active && !bridge_set(true, axis.duty))
        axis_trip(&axis, DRIVER);
    else if(hiz && axis.mode == IDLE && !board_hiz_idle())
        axis_trip(&axis, DRIVER);
    if(axis.mode == FAULT)
    {
        if(!trip_site)
            trip_site = board_note_trip("CONTROL")->site;
        bridge_off();
        hiz = calibrated = false;
    }
    /* 在提交 PWM 后统计绝对峰值。无效采样使本窗口作废，不用零补齐。 */
    if(phase_valid)
    {
        ++phase_samples;
        for(unsigned i = 0; i < 3; ++i)
            if(fabsf(sample.phase[i]) > phase_peak) phase_peak = fabsf(sample.phase[i]);
    }
    /* 诊断只用空闲邮箱，错过发送也结束窗口。序号让主控能识别缺口。 */
    if(axis.tick % 100u == 5u + GIMBAL_NODE * 4u)
    {
        if(link.synchronized && (CAN_TSTAT(CAN0) & CAN_TSTAT_TME0))
        {
            bus_frame_t currents = axis_net_phase(&sample, GIMBAL_NODE, phase_sequence, phase_peak, phase_samples==100);
            bus_send(&currents);
        }
        ++phase_sequence;
        phase_samples = 0;
        phase_peak = 0;
    }
    /* 主控开机发 STOP 做发现。三轴在不同拍排队反馈，免去没有主控时持续占用发件箱。 */
    if(link.synchronized && axis.tick % 20u == GIMBAL_NODE * 4u)
    {
        bus_frame_t feedback = axis_net_feedback(&link, &axis, GIMBAL_NODE, ready());
        bus_send(&feedback);
    }
    else if(link.synchronized && axis.tick % 100u == 12u + GIMBAL_NODE * 4u &&
            (CAN_TSTAT(CAN0) & CAN_TSTAT_TME0))
    {
        /* 低优先级绝对角帧只用空闲邮箱，不能撤销原有 2 ms 状态反馈。 */
        bus_frame_t angle = axis_net_absolute(&axis, GIMBAL_NODE);
        bus_send(&angle);
    }
#if GIMBAL_NODE == 0
    else if(link.synchronized && axis.tick % 200u == 32u && (CAN_TSTAT(CAN0) & CAN_TSTAT_TME0))
    {
        static unsigned index;
        bus_frame_t trace = axis_net_yaw_trace(&axis, index);
        if(bus_send(&trace)) index = (index + 1u) % 3u;
    }
#endif
    if(active && DWT->CYCCNT - now >= 11500u)
    {
        if(!trip_site)
            trip_site = board_note_trip("ISR_TIME")->site;
        bridge_off();
        axis_trip(&axis, DEADLINE);
        hiz = calibrated = false;
    }
    gpio_bit_write(GPIOA, GPIO_PIN_12, axis.mode == FAULT || live ? SET : RESET);
    gpio_bit_write(GPIOA, GPIO_PIN_5, axis.tick % CONTROL_HZ < CONTROL_HZ / 2 ? SET : RESET);
    if(axis.tick == 100u)
        settled = true;
    FWDGT_CTL = FWDGT_KEY_RELOAD;
}

/* 上电静置 10 ms 后，在 PWM 主输出关闭时独占 ADC/SPI 约 2 ms 验证六输入高阻。 */
static void prepare_idle(void)
{
    NVIC_DisableIRQ(ADC0_1_IRQn);
    __DSB();
    __ISB();
    if(axis.mode == IDLE)
    {
        hiz = board_prepare_hiz(&raw);
        if(!hiz)
            axis_trip(&axis, DRIVER | (live & (SUPPLY | CONFIG | SAMPLING | DEADLINE)));
        cal_start = axis.tick;
    }
    /* 丢弃探测期间的转换；从下一组新触发重新计时。 */
    last_adc_cycle = 0;
    adc_interrupt_flag_clear(ADC0, ADC_INT_EOIC);
    NVIC_ClearPendingIRQ(ADC0_1_IRQn);
    NVIC_EnableIRQ(ADC0_1_IRQn);
}

/* J6 查询只取一个采样时刻的快照。先恢复中断，再格式化和发送文本。 */
static void report_status(void)
{
    __disable_irq();
    unsigned mode = axis.mode, fault = axis.faults, errors = live, seq = link.seq;
    unsigned sync = link.synchronized, board_ready = ready(), ok = axis.aligned;
    unsigned pwm = (TIMER_CCHP(TIMER0) & TIMER_CCHP_POEN) != 0;
    float iq = axis.iq, bus = sample.bus;
    const char* site = trip_site;
    __enable_irq();
    char text[160];
    snprintf(text, sizeof(text),
        "AXIS=%u SYNC=%u SEQ=%u READY=%u ALIGNED=%u RUN=%u PWM=%u "
        "VM_mV=%d IQ_mA=%d LIVE=0x%03X FAULT=0x%03X SRC=%s\r\n",
        (unsigned)GIMBAL_NODE, sync, seq, board_ready, ok, mode, pwm,
        (int)roundf(bus * 1000.0f), (int)roundf(iq * 1000.0f),
        errors, fault, site ? site : "-");
    uart_text(text);
}

int main(void)
{
    axis_init(&axis);
    axis.wait_for_settle = GIMBAL_NODE != 2;
    if(!board_init(&raw))
        axis_trip(&axis, CONFIG);
    rcu_osci_on(RCU_IRC40K);
    fwdgt_config(500, FWDGT_PSC_DIV4);
    fwdgt_counter_reload();
    fwdgt_enable();
    board_start_sampling();
    while(!settled)
    {
        /* 若没有 PWM 同步中断，看门狗复位且硬件保持禁能。 */
    }
    prepare_idle();
    bool fault_reported = false;
    char line[16];
    unsigned len = 0;
    bool discard = false;
    for(;;)
    {
        if(trip_site && !fault_reported)
        {
            report_status();
            fault_reported = true;
        }
        int c = uart_receive();
        if(c == -1)
            continue;
        if(c == '\r' || c == '\n')
        {
            if(len || discard)
            {
                line[len] = 0;
                if(!discard && !strcmp(line, "status"))
                    report_status();
                else if(!discard && !strcmp(line, "stop"))
                    local_stop = true;
                else
                    uart_text("ERR COMMAND\r\n");
            }
            len = 0;
            discard = false;
        }
        else if(c < 32 || c > 126 || len == sizeof(line) - 1)
            discard = true;
        else if(!discard)
            line[len++] = (char)c;
    }
}
