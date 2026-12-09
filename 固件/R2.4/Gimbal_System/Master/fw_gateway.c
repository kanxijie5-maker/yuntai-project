/* J4 升级网关。将电脑的升级请求送到指定轴的 CAN 引导程序，并等待其回执；
 * 更新主控自身时转入主控引导程序。维护期间由该模块管理升级通信。 */
#include "fw_gateway.h"
#include "update_protocol.h"
#include "fw_serial.h"
#include <stdio.h>
#include <string.h>

static void reply(fw_gateway_t* g, const char* message)
{
    snprintf(g->reply, sizeof(g->reply), "FW %s\r\n", message);
}

static bool parse_frame(const char* line, bus_frame_t* f)
{
    if(strncmp(line, "fw ", 3) || line[3] < '0' || line[3] > '2')
        return false;
    unsigned node = (unsigned)(line[3] - '0');
    f->id = FW_REQ_ID + node;
    return fw_decode(line, node, f->data);
}

/* CAN 上传协议仅允许固定五种操作。地址参数始终是应用区内的字节偏移。 */
static bool request_valid(const uint8_t* p)
{
    unsigned arg = fw_get24(p + 1);
    if(p[0] == FW_HELLO)
        return arg == 0 && fw_get32(p + 4) == FW_HELLO_MAGIC;
    if(arg & 3u) return false;
    if(p[0] == FW_DATA) return arg <= FW_APP_MAX - 4u;
    return (p[0] == FW_BEGIN || p[0] == FW_END || p[0] == FW_BOOT) &&
        arg > FW_MIN_LENGTH && arg <= FW_APP_MAX;
}

bool fw_gateway_line(fw_gateway_t* g, const char* line, bool master_idle, unsigned tick)
{
    bool self = !strcmp(line, "fw master");
    if(g->phase == FW_MASTER_GUARD || g->phase == FW_MASTER_RESET)
    {
        if(!self) reply(g, "ERROR MAINTENANCE");
        return true;
    }
    if(self || !strcmp(line, "fw start"))
    {
        if(g->phase == FW_NORMAL && !master_idle)
            reply(g, "ERROR REQUIRE_IDLE");
        else if(self && g->phase != FW_NORMAL)
            reply(g, "ERROR MAINTENANCE");
        else if(g->phase == FW_SESSION)
            reply(g, "READY");
        else if(g->phase != FW_GUARD)
        {
            g->phase = self ? FW_MASTER_GUARD : FW_GUARD;
            g->since = tick;
            g->last_stop = tick - 1u;
            g->reply[0] = 0;
        }
        return true;
    }
    if(g->phase == FW_NORMAL && strncmp(line, "fw ", 3) && strcmp(line, "fw"))
        return false;
    /* 退出应答在 USB 上丢失时可安全重发。主循环仅在实际退出维护模式时清除标定。 */
    if(!strcmp(line, "fw end"))
    {
        if(g->phase == FW_NORMAL && !master_idle)
            reply(g, "ERROR REQUIRE_IDLE");
        else
        {
            g->phase = FW_NORMAL;
            reply(g, "END");
        }
    }
    else if(strncmp(line, "fw ", 3))
        reply(g, "ERROR MAINTENANCE");
    else if(g->phase == FW_NORMAL || g->phase == FW_GUARD)
        reply(g, "ERROR NOT_READY");
    else if(g->phase == FW_WAIT)
        reply(g, "ERROR BUSY");
    else if(!parse_frame(line, &g->request))
        reply(g, "ERROR SYNTAX");
    else if(!request_valid(g->request.data))
        reply(g, "ERROR REQUEST");
    else if(!bus_send(&g->request))
        reply(g, "ERROR CAN");
    else
    {
        g->phase = FW_WAIT;
        g->since = tick;
    }
    return true;
}

void fw_gateway_tick(fw_gateway_t* g, unsigned tick)
{
    unsigned elapsed = tick - g->since;
    if(g->phase == FW_GUARD || g->phase == FW_MASTER_GUARD)
    {
        /* 32 ms 内没有 RUN；即使某个节点收不到 STOP，轴板的 10 ms 看门狗也已到期。
         * 第一帧 STOP 会取代发送邮箱内积压的旧给定。总线未接齐时仍允许维护单个节点。 */
        if(elapsed >= 16u)
        {
            if(g->phase == FW_MASTER_GUARD)
                g->phase = FW_MASTER_RESET;
            else
            {
                g->phase = FW_SESSION;
                reply(g, "READY");
            }
        }
        else if(tick != g->last_stop)
        {
            bus_frame_t stop = {.id = CMD_ID};
            stop.data[1] = (uint8_t)tick;
            (void)bus_send(&stop);
            g->last_stop = tick;
        }
    }
    else if(g->phase == FW_WAIT)
    {
        unsigned op = g->request.data[0];
        /* 初次 HELLO 使运行应用复位，电脑重试；BEGIN/END 给擦除或整区回读留足时间。 */
        unsigned timeout = op == FW_HELLO ? 90u : (op == FW_BEGIN || op == FW_END ? 6000u : 500u);
        if(elapsed >= timeout)
        {
            g->phase = FW_SESSION;
            reply(g, "ERROR TIMEOUT");
        }
    }
}

void fw_gateway_ack(fw_gateway_t* g, const bus_frame_t* f)
{
    unsigned node = g->request.id - FW_REQ_ID;
    const uint8_t* p = f->data;
    if(g->phase != FW_WAIT || f->id != FW_RSP_ID + node || p[5] != node || p[6] != FW_VERSION ||
        p[0] != g->request.data[0] || p[1] > FW_IMAGE || p[7] > FW_COMMITTED)
        return;
    unsigned next = fw_get24(p + 2), arg = fw_get24(g->request.data + 1);
    if(next > FW_APP_MAX || (next & 3u)) return;
    if(p[1] == FW_OK)
    {
        if(p[0] == FW_DATA && (p[7] != FW_RECEIVING || next != arg + 4u)) return;
        if((p[0] == FW_END || p[0] == FW_BOOT) && (p[7] != FW_COMMITTED || next != arg)) return;
        if(p[0] == FW_BEGIN && (p[7] == FW_IDLE || next > arg)) return;
    }
    fw_encode(g->reply, node, p);
    g->phase = FW_SESSION;
}
