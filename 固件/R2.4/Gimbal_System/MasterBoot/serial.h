#ifndef MASTER_BOOT_SERIAL_H
#define MASTER_BOOT_SERIAL_H
#include "../Bootloader/update.h"

/* 每次复位重新检查提交和镜像，只有 APP 明确请求的软件复位才覆盖正常启动。 */
bool master_boot_app(boot_session_t* session, bool soft_reset, uint32_t cookie);
/* 接收完整文本行，返回 BOOT 是否成功。调用者必须发完应答再复位。 */
bool master_boot_line(boot_session_t* session, const char* line, char reply[24]);
#endif
