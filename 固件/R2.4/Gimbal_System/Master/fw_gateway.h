/* 主控 J4 串口到三轴 CAN 的停等转发器。时基与姿态环一致，每拍 2 ms。 */
#ifndef MASTER_FW_GATEWAY_H
#define MASTER_FW_GATEWAY_H
#include "gimbal_bus.h"

enum fw_gateway_phase { FW_NORMAL, FW_GUARD, FW_SESSION, FW_WAIT, FW_MASTER_GUARD, FW_MASTER_RESET };

typedef struct
{
    enum fw_gateway_phase phase;
    unsigned since, last_stop; /* 保护窗口或等待应答的起始拍，以及最后一次广播 STOP 的拍数。 */
    bus_frame_t request;       /* 同时只允许一条在途请求，用它核对应答轴、操作和进度。 */
    char reply[48];            /* 待发送的完整串口行，主循环拷贝给 DMA 后清空。 */
} fw_gateway_t;

bool fw_gateway_line(fw_gateway_t* g, const char* line, bool master_idle, unsigned tick);
void fw_gateway_tick(fw_gateway_t* g, unsigned tick);
void fw_gateway_ack(fw_gateway_t* g, const bus_frame_t* frame);
#endif
