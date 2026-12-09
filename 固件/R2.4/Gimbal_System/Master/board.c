/* R2.4 主控，SPI0 接底座 IIM-42652，SPI1 接 J6 负载 ICM-42688-P。 */
#include "board.h"
#include "gimbal_bus.h"
#include "update_protocol.h"
#include "gd32f4xx.h"
#include <string.h>
static volatile uint8_t rx[128];

static void delay_us(unsigned us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t cycles = us * (SystemCoreClock / 1000000u);
    while(DWT->CYCCNT - start < cycles)
    {
    }
}

static void af(uint32_t port, uint32_t pins, uint32_t function)
{
    gpio_af_set(port, function, pins);
    gpio_mode_set(port, GPIO_MODE_AF, GPIO_PUPD_PULLUP, pins);
    gpio_output_options_set(port, GPIO_OTYPE_PP, GPIO_OSPEED_50MHZ, pins);
}

/* 8 位模式 0。整帧带超时，CS 在任何退出路径恢复为高。 */
static bool imu_io(unsigned n, unsigned reg, uint8_t* data, unsigned size, bool read)
{
    uint32_t spi = n ? SPI1 : SPI0, port = n ? GPIOB : GPIOA, pin = n ? GPIO_PIN_12 : GPIO_PIN_3;
    uint32_t start = DWT->CYCCNT;
    GPIO_BC(port) = pin;
    for(unsigned i = 0; i <= size; ++i)
    {
        uint8_t tx = i == 0 ? (uint8_t)(reg | (read ? 0x80 : 0)) : read ? 0 : data[i - 1];
        SPI_DATA(spi) = tx;
        while(!(SPI_STAT(spi) & SPI_STAT_RBNE))
        {
            if(DWT->CYCCNT - start > 12000u)
            {
                goto timeout;
            }
        }
        uint8_t value = (uint8_t)SPI_DATA(spi);
        if(i && read)
        {
            data[i - 1] = value;
        }
    }
    while(SPI_STAT(spi) & SPI_STAT_TRANS)
    {
        if(DWT->CYCCNT - start > 12000u)
        {
            goto timeout;
        }
    }
    GPIO_BOP(port) = pin;
    return true;
timeout:
    GPIO_BOP(port) = pin;
    return false;
}

static bool setup_imu(unsigned n)
{
    uint8_t value = 1;
    if(!imu_io(n, 0x11, &value, 1, false))
    {
        return false;
    }
    delay_us(2000);
    if(!imu_io(n, 0x75, &value, 1, true) || value != (n ? 0x47 : 0x6f))
    {
        return false;
    }
    const uint8_t regs[] = {0x4f, 0x50, 0x4e},
                  values[] = {0x46, 0x46, 0x0f}; /* ±500°/s、±4g、1 kHz、低噪声。 */
    for(unsigned i = 0; i < 3; ++i)
    {
        value = values[i];
        if(!imu_io(n, regs[i], &value, 1, false))
        {
            return false;
        }
        delay_us(250);
        if(!imu_io(n, regs[i], &value, 1, true) || value != values[i])
        {
            return false;
        }
    }
    delay_us(50000);
    return true;
}

bool imu_sample(unsigned n, imu_t* imu)
{
    uint8_t status = 0, raw[12];
    if(!imu_io(n, 0x2d, &status, 1, true) || !(status & 8u) || !imu_io(n, 0x1f, raw, 12, true))
    {
        return false;
    }
    int v[6];
    for(unsigned i = 0; i < 6; ++i)
    {
        int code = (raw[2 * i] << 8) | raw[2 * i + 1];
        v[i] = code >= 32768 ? code - 65536 : code;
        if(v[i] <= -32760 || v[i] >= 32760)
        {
            return false; /* 拒绝无效字和饱和读数。 */
        }
    }
    imu->accel = vscale((vec3){v[0], v[1], v[2]}, 1.0f / 8192);
    imu->gyro = vscale((vec3){v[3], v[4], v[5]}, 0.0002663161f);
    return true;
}

/* J3 CAN0 使用 PB8/PB9，J4 USART0 使用 PA9/PA10。收发分配独立 DMA 通道。 */
static void master_io_init(unsigned baud)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    rcu_periph_clock_enable(RCU_GPIOA);
    rcu_periph_clock_enable(RCU_GPIOB);
    GPIO_BOP(GPIOA) = GPIO_PIN_3;
    GPIO_BOP(GPIOB) = GPIO_PIN_12;
    gpio_mode_set(GPIOA, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, GPIO_PIN_3);
    gpio_mode_set(GPIOB, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, GPIO_PIN_12 | GPIO_PIN_1);
    af(GPIOA, GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7, GPIO_AF_5);
    af(GPIOB, GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15, GPIO_AF_5);
    af(GPIOB, GPIO_PIN_8 | GPIO_PIN_9, GPIO_AF_9);
    af(GPIOA, GPIO_PIN_9 | GPIO_PIN_10, GPIO_AF_7);
    rcu_periph_clock_enable(RCU_USART0);
    rcu_periph_clock_enable(RCU_DMA1);
    usart_baudrate_set(USART0, baud);
    usart_receive_config(USART0, USART_RECEIVE_ENABLE);
    usart_transmit_config(USART0, USART_TRANSMIT_ENABLE);
    USART_CTL2(USART0) |= USART_CTL2_DENT | USART_CTL2_DENR;
    DMA_CH2PADDR(DMA1) = (uint32_t)&USART_DATA(USART0);
    DMA_CH2M0ADDR(DMA1) = (uint32_t)rx;
    DMA_CH2CNT(DMA1) = sizeof(rx);
    DMA_CH2CTL(DMA1) = (4u << 25) | DMA_CHXCTL_CMEN | DMA_CHXCTL_MNAGA | DMA_CHXCTL_CHEN;
    DMA_CH7PADDR(DMA1) = (uint32_t)&USART_DATA(USART0);
    usart_enable(USART0);
    rcu_periph_clock_enable(RCU_SPI0);
    rcu_periph_clock_enable(RCU_SPI1);
    SPI_CTL0(SPI0) = SPI_MASTER | SPI_NSS_SOFT | SPI_PSC_16 | SPI_CTL0_SPIEN;
    SPI_CTL0(SPI1) = SPI_MASTER | SPI_NSS_SOFT | SPI_PSC_8 | SPI_CTL0_SPIEN;
    delay_us(10000);
}

unsigned master_init(void)
{
    master_io_init(921600);
    unsigned faults = bus_init(STATUS_ID, 0x7fc) ? 0u : 1u;
    if(!faults)
    {
        bus_add_filter(1, FW_RSP_ID, 0x7fcu);
        bus_add_filter(2, ABS_ID, 0x7fcu);
        bus_add_filter(3, YAW_TRACE_ID, 0x7ffu);
        bus_add_filter(4, PHASE_ID, 0x7fcu);
    }
    if(!setup_imu(0))
    {
        faults |= 2u;
    }
    if(!setup_imu(1))
    {
        faults |= 4u;
    }
    return faults;
}

int master_uart(void)
{
    static unsigned tail, wraps;
    if(dma_flag_get(DMA1, DMA_CH2, DMA_FLAG_FTF))
    {
        dma_flag_clear(DMA1, DMA_CH2, DMA_FLAG_FTF);
        wraps += sizeof(rx);
    }
    unsigned head = wraps + ((sizeof(rx) - DMA_CH2CNT(DMA1)) & 127u);
    if(dma_flag_get(DMA1, DMA_CH2, DMA_FLAG_FTF))
    {
        return -1;
    }
    if(head - tail >= sizeof(rx) || (USART_STAT0(USART0) & 15u))
    {
        (void)USART_DATA(USART0);
        tail = head;
        return -2;
    }
    return head == tail ? -1 : rx[tail++ & 127u];
}

bool master_uart_idle(void)
{
    return !(DMA_CH7CTL(DMA1) & DMA_CHXCTL_CHEN);
}

/* 普通模式 40 路，三相模式追加 18 路。DMA 持有静态缓冲直到发送完成。 */
void master_wave(const float* values, unsigned count)
{
    static uint32_t packet[MASTER_CHANNELS + PHASE_CHANNELS + 1];
    if(!master_uart_idle() || count > MASTER_CHANNELS + PHASE_CHANNELS) return;
    memcpy(packet, values, count*sizeof(float));
    packet[count] = 0x7f800000u;
    master_uart_send(packet, (count+1)*sizeof(uint32_t));
}

/* 调用前确认通道空闲。缓冲区在 DMA 传完之前必须一直有效。 */
void master_uart_send(const void* data, unsigned size)
{
    dma_flag_clear(DMA1, DMA_CH7, DMA_FLAG_FTF | DMA_FLAG_TAE | DMA_FLAG_SDE | DMA_FLAG_FEE);
    DMA_CH7M0ADDR(DMA1) = (uint32_t)data;
    DMA_CH7CNT(DMA1) = size;
    __DMB();
    DMA_CH7CTL(DMA1) = (4u << 25) | DMA_MEMORY_TO_PERIPH | DMA_CHXCTL_MNAGA | DMA_CHXCTL_CHEN;
}
