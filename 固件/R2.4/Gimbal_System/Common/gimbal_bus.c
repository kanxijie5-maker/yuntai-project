/* CAN0 基于兆易创新外设库。接收只放行本板关心的标准数据帧，过期给定不自动重发。 */
#include "gimbal_bus.h"
#include <string.h>
#ifdef GD32F405
#include "gd32f4xx.h"
typedef can_trasnmit_message_struct tx_message_t;
#else
#include "gd32f30x.h"
typedef can_transmit_message_struct tx_message_t;
#endif
bool bus_init(unsigned filter_id, unsigned mask)
{
    rcu_periph_clock_enable(RCU_CAN0);
    unsigned apb = rcu_clock_freq_get(CK_APB1);
    /* 位速率 1 Mbit/s，15 个时间份额，采样点 80%。轴板 APB1=60 MHz，主控=30 MHz。 */
    if(apb != 60000000u && apb != 30000000u)
    {
        return false;
    }
    can_parameter_struct settings = {0};
    settings.working_mode = CAN_NORMAL_MODE;
    settings.resync_jump_width = CAN_BT_SJW_1TQ;
    settings.time_segment_1 = CAN_BT_BS1_11TQ;
    settings.time_segment_2 = CAN_BT_BS2_3TQ;
    settings.prescaler = apb / 15000000u;
    /* 插头接回后允许 CAN 外设恢复收发；电机能否重新使能由轴板状态机判定。 */
    settings.auto_bus_off_recovery = ENABLE;
#ifndef GD32F405
    /* 三个反馈 ID 同时竞争时，由硬件在仲裁后重试。下一份反馈到来时撤销上一份积压。 */
    settings.auto_retrans = ENABLE;
#endif
    if(can_init(CAN0, &settings) != SUCCESS)
    {
        return false;
    }
    bus_add_filter(0, filter_id, mask);
    return true;
}

/* 同一 FIFO 分别接收正常控制帧和升级帧；每条规则占独立过滤器组。 */
void bus_add_filter(unsigned number, unsigned id, unsigned mask)
{
    can_filter_parameter_struct filter = {0};
    filter.filter_number = (uint16_t)number;
    filter.filter_list_high = (uint16_t)(id << 5);
    filter.filter_mask_high = (uint16_t)(mask << 5);
    filter.filter_mask_low = 6; /* IDE 和 RTR 必须为零。 */
    filter.filter_bits = CAN_FILTERBITS_32BIT;
    filter.filter_enable = ENABLE;
    can_filter_init(&filter);
}

bool bus_offline(void)
{
    return (CAN_ERR(CAN0) & CAN_ERR_BOERR) != 0;
}

bool bus_send(const bus_frame_t* frame)
{
    /* 所有发送者只用邮箱 0。旧帧跨到下一拍时请求撤销，直接返回，不等硬件应答。
     * TSTAT 含写 1 清除位，只写 MST0；空闲后外设库会优先选择邮箱 0。 */
    if(!(CAN_TSTAT(CAN0) & CAN_TSTAT_TME0))
    {
        CAN_TSTAT(CAN0) = CAN_TSTAT_MST0;
        return false;
    }
    if(bus_offline())
    {
        return false;
    }
    tx_message_t tx = {0};
    tx.tx_sfid = frame->id;
    tx.tx_dlen = 8;
    memcpy(tx.tx_data, frame->data, 8);
    return can_message_transmit(CAN0, &tx) == 0;
}

bool bus_read(bus_frame_t* frame)
{
    if(!can_receive_message_length_get(CAN0, CAN_FIFO0))
    {
        return false;
    }
    can_receive_message_struct rx;
    can_message_receive(CAN0, CAN_FIFO0, &rx);
    if(rx.rx_ff || rx.rx_ft || rx.rx_dlen != 8)
    {
        return false;
    }
    frame->id = rx.rx_sfid;
    memcpy(frame->data, rx.rx_data, 8);
    return true;
}
