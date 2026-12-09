/* 上电待机检查：比较功率桥禁能、释放后的两组读数，确认桥处于高阻且电流
 * 采样接近零点。通过后，main.c 才开始累计三相电流的零偏。 */
#include "board.h"
#include <string.h>

/* 允许检查已知的关桥总故障和失真的空闲电流，但具体驱动故障、配置和供电仍须逐项检查。 */
static bool hiz_valid(const hiz_reading_t* s)
{
    const raw_t* r = &s->raw;
    float bus = r->adc[3] * (3.3f * 11.0f / 4095.0f);
    return s->valid && s->guard && (r->drv_ctrl2 & 0x7eu) == 0x70u && (r->drv_ctrl5 & 3u) == 1u &&
        board_drv_detail_ok(r) && bus >= 8 && bus <= 15 && r->mid >= 1750 && r->mid <= 2350;
}

/* 校准前先验证真实高阻状态。这里只允许 ADC 开始累计，PWM 仍由运动命令单独使能。 */
bool board_prepare_hiz(raw_t* raw)
{
    hiz_reading_t reading = {0};
    board_hiz_sample(&reading);
    if(hiz_valid(&reading) && reading.off && board_hiz_release())
    {
        board_hiz_sample(&reading);
        if(hiz_valid(&reading) && !reading.off && !reading.fault_h && !(reading.raw.drv_status[0] & 1u) &&
            board_currents_at_mid(&reading.raw) && board_hiz_arm_break())
        {
            memcpy(raw->drv_status, reading.raw.drv_status, sizeof(raw->drv_status));
            raw->drv_ctrl2 = reading.raw.drv_ctrl2;
            raw->drv_ctrl5 = reading.raw.drv_ctrl5;
            raw->drv_read_failed = 0; /* 五项刚已全部实读，丢弃关桥阶段的旧错误。 */
            return true;
        }
    }
    bridge_off();
    return false;
}
