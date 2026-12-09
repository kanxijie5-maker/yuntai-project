/* R2.4 驱动升级协议 v1。CAN 标准数据帧固定为 8 字节，所有多字节整数低位在前。 */
#ifndef GIMBAL_UPDATE_PROTOCOL_H
#define GIMBAL_UPDATE_PROTOCOL_H
#include <stdint.h>

#define FW_REQ_ID       0x680u
#define FW_RSP_ID       0x688u
#define FW_VERSION      1u
#define FW_HELLO_MAGIC  0x31505547u
#ifdef MASTER_SERIAL_BOOT
#include "master_layout.h"
#define FW_META_MAGIC   0x31434D47u /* GMC1 */
#define FW_META_BASE    MASTER_META_BASE
#define FW_APP_BASE     MASTER_APP_BASE
#define FW_APP_END      MASTER_APP_END
#else
#define FW_META_MAGIC   0x314D4247u /* GBM1，最后写入，表示整幅应用已验证。 */
#define FW_META_BASE    0x08007800u
#define FW_APP_BASE     0x08008000u
#define FW_APP_END      0x0803F000u /* 末尾两页保留；所有擦写地址都必须低于此地址。 */
#endif
#define FW_APP_MAX      (FW_APP_END - FW_APP_BASE)
#define FW_TAG_OFFSET   0x200u
#define FW_MIN_LENGTH   (FW_TAG_OFFSET + 8u)

enum fw_opcode { FW_HELLO = 1, FW_BEGIN, FW_DATA, FW_END, FW_BOOT };
enum fw_status { FW_OK, FW_BAD_REQUEST, FW_BAD_STATE, FW_RANGE, FW_FLASH, FW_CHECKSUM, FW_IMAGE };
enum fw_state { FW_IDLE, FW_RECEIVING, FW_COMMITTED };

/* 请求：操作 | 长度或字节偏移(3) | 握手常数、整包 CRC32 或 4 字节数据。 */
static inline uint32_t fw_get24(const uint8_t* p)
{
    return p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16);
}
static inline uint32_t fw_get32(const uint8_t* p)
{
    return fw_get24(p) | ((uint32_t)p[3] << 24);
}
/* 应答：原操作 | 状态码 | 下一字节偏移(3) | 轴号 | 协议版本 | 更新阶段。 */
static inline void fw_put24(uint8_t* p, uint32_t value)
{
    p[0] = (uint8_t)value;
    p[1] = (uint8_t)(value >> 8);
    p[2] = (uint8_t)(value >> 16);
}
#endif
