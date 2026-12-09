#ifndef MASTER_BOARD_H
#define MASTER_BOARD_H
#include "stabilizer.h"
#include <stdint.h>

enum
{
    MASTER_CHANNELS = 40
};

unsigned master_init(void);
bool imu_sample(unsigned index, imu_t* imu);
void master_wave(const float* values, unsigned count);
int master_uart(void);
bool master_uart_idle(void);
void master_uart_send(const void* data, unsigned size);
#endif
