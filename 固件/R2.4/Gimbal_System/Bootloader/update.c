#include "update.h"
#include <string.h>

static bool size_ok(uint32_t length)
{
    return length > FW_MIN_LENGTH && length <= FW_APP_MAX && !(length & 3u);
}

/* 固定的镜像轴标记在向量表之后。检查初始栈顶和 Thumb 复位入口均位于本板合法范围。 */
static bool header_ok(unsigned node, uint32_t length, uint32_t sp, uint32_t entry, uint32_t tag, uint32_t axis)
{
    uint32_t pc = entry & ~1u;
    return BOOT_NODE_OK(node) && size_ok(length) && sp > 0x20000000u && sp <= 0x2000C000u && !(sp & 7u) &&
        (entry & 1u) && pc >= FW_APP_BASE + FW_MIN_LENGTH && pc < FW_APP_BASE + length &&
        tag == BOOT_APP_TAG && axis == (node | (FW_VERSION << 8));
}

/* 与电脑 zlib.crc32 相同，对 Flash 实读，包含链接间隙及末尾的 FF 填充。 */
static uint32_t flash_crc(uint32_t length)
{
    uint32_t crc = UINT32_MAX;
    for(uint32_t i = 0; i < length; i += 4)
    {
        uint32_t word = boot_read(FW_APP_BASE + i);
        for(unsigned j = 0; j < 32; ++j)
        {
            uint32_t bit = (crc ^ word) & 1u;
            crc = (crc >> 1) ^ (bit ? 0xEDB88320u : 0u);
            word >>= 1;
        }
    }
    return ~crc;
}

/* 每次冷启动均独立读回元数据、入口和整幅 CRC，掉电残留的镜像无法被执行。 */
void boot_open(boot_session_t* s, unsigned node)
{
    s->length = s->crc = s->next = 0;
    s->state = FW_IDLE;
    s->hello = false;
    if(boot_read(FW_META_BASE) != FW_META_MAGIC || boot_read(FW_META_BASE + 12) != node)
        return;
    uint32_t length = boot_read(FW_META_BASE + 4), crc = boot_read(FW_META_BASE + 8);
    if(!header_ok(node, length, boot_read(FW_APP_BASE), boot_read(FW_APP_BASE + 4),
        boot_read(FW_APP_BASE + FW_TAG_OFFSET), boot_read(FW_APP_BASE + FW_TAG_OFFSET + 4)))
        return;
    if(flash_crc(length) == crc)
    {
        s->state = FW_COMMITTED;
        s->length = s->next = length;
        s->crc = crc;
    }
}

static enum fw_status receive_word(boot_session_t* s, unsigned node, uint32_t offset, uint32_t value)
{
    if(s->state != FW_RECEIVING)
        return FW_BAD_STATE;
    if((offset & 3u) || offset >= s->length || offset > s->next)
        return FW_RANGE;
    if(offset < s->next)
    {
        uint32_t old = offset < FW_MIN_LENGTH ? s->prefix[offset / 4] : boot_read(FW_APP_BASE + offset);
        return old == value ? FW_OK : FW_IMAGE;
    }
    if(offset < FW_MIN_LENGTH)
    {
        s->prefix[offset / 4] = value;
        if(offset + 4 == FW_MIN_LENGTH)
        {
            if(!header_ok(node, s->length, s->prefix[0], s->prefix[1],
                s->prefix[FW_TAG_OFFSET / 4], s->prefix[FW_TAG_OFFSET / 4 + 1]))
                return FW_IMAGE;
            /* 先让旧提交记录失效，确认擦除成功后才能触碰原应用页。 */
            if(!boot_erase(FW_META_BASE) || boot_read(FW_META_BASE) != UINT32_MAX || !boot_erase(FW_APP_BASE))
                return FW_FLASH;
            for(unsigned i = 0; i < FW_MIN_LENGTH / 4; ++i)
            {
                if(!boot_program(FW_APP_BASE + 4u * i, s->prefix[i]))
                    return FW_FLASH;
            }
        }
    }
    else
    {
        uint32_t address = FW_APP_BASE + offset;
        if(BOOT_SECTOR_START(offset) && !boot_erase(address))
            return FW_FLASH;
        if(!boot_program(address, value))
            return FW_FLASH;
    }
    s->next += 4;
    return FW_OK;
}

static enum fw_status process(boot_session_t* s, unsigned node, unsigned op, uint32_t arg, uint32_t value)
{
    if(op == FW_HELLO)
    {
        if(arg || value != FW_HELLO_MAGIC)
            return FW_BAD_REQUEST;
        s->hello = true;
        return FW_OK;
    }
    if(!s->hello)
        return FW_BAD_STATE;
    switch(op)
    {
    case FW_BEGIN:
        if(!size_ok(arg))
            return FW_RANGE;
        /* 整包重试时，已验证并提交相同映像的轴直接回报完成，避免二次擦写。 */
        if(s->state == FW_COMMITTED && s->length == arg && s->crc == value)
            return FW_OK;
        if(s->state != FW_RECEIVING || s->length != arg || s->crc != value)
        {
            s->length = arg;
            s->crc = value;
            s->next = 0;
            s->state = FW_RECEIVING;
        }
        return FW_OK;
    case FW_DATA:
        return receive_word(s, node, arg, value);
    case FW_END:
    case FW_BOOT:
        if(arg != s->length || value != s->crc)
            return FW_BAD_REQUEST;
        if(s->state == FW_COMMITTED)
            return FW_OK;
        if(op == FW_BOOT || s->state != FW_RECEIVING || s->next != arg)
            return FW_BAD_STATE;
        if(flash_crc(arg) != value)
            return FW_CHECKSUM;
        /* magic 最后写；这四个字任意一次写入中断，都不会启动未验证的固件。 */
        if(!boot_program(FW_META_BASE + 4, arg) || !boot_program(FW_META_BASE + 8, value) ||
            !boot_program(FW_META_BASE + 12, node) || !boot_program(FW_META_BASE, FW_META_MAGIC))
            return FW_FLASH;
        s->state = FW_COMMITTED;
        return FW_OK;
    default:
        return FW_BAD_REQUEST;
    }
}

bool boot_request(boot_session_t* s, unsigned node, const bus_frame_t* request, bus_frame_t* reply)
{
    if(!BOOT_NODE_OK(node) || request->id != FW_REQ_ID + node)
        return false;
    unsigned op = request->data[0];
    enum fw_status status = process(s, node, op, fw_get24(request->data + 1), fw_get32(request->data + 4));
    if(status == FW_IMAGE || status == FW_FLASH || status == FW_CHECKSUM)
    {
        /* 放弃有冲突的会话。开始改写前的旧镜像仍可恢复；其余情形必须从头重发。 */
        boot_open(s, node);
        s->hello = true;
    }
    reply->id = FW_RSP_ID + node;
    reply->data[0] = (uint8_t)op;
    reply->data[1] = (uint8_t)status;
    fw_put24(reply->data + 2, s->next);
    reply->data[5] = (uint8_t)node;
    reply->data[6] = FW_VERSION;
    reply->data[7] = (uint8_t)s->state;
    return true;
}
