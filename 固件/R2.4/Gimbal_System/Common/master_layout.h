/* R2.4 GD32F405RG，Flash 低 512 KiB 的扇区编号在两种银行配置下相同。 */
#ifndef MASTER_LAYOUT_H
#define MASTER_LAYOUT_H
#include <stdint.h>

#define MASTER_META_BASE  0x0800C000u  /* S3，只使用前 4 个字。 */
#define MASTER_APP_BASE   0x08010000u  /* S4，64 KiB，随后 S5/S6/S7 各 128 KiB。 */
#define MASTER_APP_END    0x08080000u  /* 主控 APP 写入上界（不含）。 */
#define MASTER_NODE       3u           /* 仅在本地 J4 协议中使用，不能转发至 CAN。 */
#define MASTER_COOKIE     (*(volatile uint32_t*)0x2000C000u) /* 紧邻两个工程的栈顶，位于栈外。 */
#define MASTER_ENTER_BOOT 0x314A424Du

/* 只有可擦除扇区的首地址能转换成 FMC 扇区号。 */
static inline int master_erase_sector(uint32_t address)
{
    switch(address)
    {
    case MASTER_META_BASE: return 3;
    case MASTER_APP_BASE:  return 4;
    case 0x08020000u:      return 5;
    case 0x08040000u:      return 6;
    case 0x08060000u:      return 7;
    default:               return -1;
    }
}
#endif
