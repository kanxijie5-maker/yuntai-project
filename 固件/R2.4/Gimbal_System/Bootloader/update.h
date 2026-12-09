/* F303 驱动和 F405 主控共用的单槽升级。前 520 字节在验证板型前只存入 SRAM。 */
#ifndef AXIS_UPDATE_H
#define AXIS_UPDATE_H
#include "../Common/gimbal_bus.h"
#include "../Common/update_protocol.h"

#ifdef MASTER_SERIAL_BOOT
#define BOOT_APP_TAG 0x31414D47u /* GMA1 */
#define BOOT_NODE_OK(node) ((node) == MASTER_NODE)
#define BOOT_SECTOR_START(offset) (master_erase_sector(FW_APP_BASE + (offset)) >= 0)
#else
#define BOOT_APP_TAG 0x31584147u /* GAX1 */
#define BOOT_PAGE 2048u
#define BOOT_NODE_OK(node) ((node) < AXES)
#define BOOT_SECTOR_START(offset) (!((offset) % BOOT_PAGE))
#endif
typedef struct
{
    uint32_t length, crc, next; /* 当前会话声明的长度、整包 CRC、下一接收位置。 */
    enum fw_state state;
    bool hello; /* 明确执行 HELLO 后才接受本次会话的写操作。 */
    uint32_t prefix[FW_MIN_LENGTH / 4u];
} boot_session_t;

/* 所有读写使用绝对 Flash 地址，HAL 还独立限制可擦页、可写区和粒度。 */
uint32_t boot_read(uint32_t address);
bool boot_erase(uint32_t page);
bool boot_program(uint32_t address, uint32_t value);
void boot_open(boot_session_t* s, unsigned node);
bool boot_request(boot_session_t* s, unsigned node, const bus_frame_t* request, bus_frame_t* reply);
#endif
