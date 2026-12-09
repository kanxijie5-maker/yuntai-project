/* J4 的固定长度停等帧，驱动用目标 0..2，主控引导单独接收目标 3。 */
#ifndef FW_SERIAL_H
#define FW_SERIAL_H
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

static inline int fw_nibble(char c)
{
    if(c >= '0' && c <= '9') return c - '0';
    if(c >= 'a' && c <= 'f') return c - 'a' + 10;
    if(c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static inline bool fw_decode(const char* line, unsigned node, uint8_t data[8])
{
    if(strlen(line) != 21 || strncmp(line, "fw ", 3) || line[3] != '0' + (int)node || line[4] != ' ')
        return false;
    for(unsigned i = 0; i < 8; ++i)
    {
        int hi = fw_nibble(line[5 + i * 2]), lo = fw_nibble(line[6 + i * 2]);
        if(hi < 0 || lo < 0) return false;
        data[i] = (uint8_t)(hi * 16 + lo);
    }
    return true;
}

static inline void fw_encode(char line[24], unsigned node, const uint8_t data[8])
{
    static const char hex[] = "0123456789ABCDEF";
    memcpy(line, "FW 0 ", 5);
    line[3] = (char)('0' + node);
    for(unsigned i = 0; i < 8; ++i)
    {
        line[5 + i * 2] = hex[data[i] >> 4];
        line[6 + i * 2] = hex[data[i] & 15u];
    }
    memcpy(line + 21, "\r\n", 3);
}
#endif
