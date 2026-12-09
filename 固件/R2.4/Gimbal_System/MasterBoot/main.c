/* R2.4 主控常驻引导。只有需要维护时才配置 J4，轮询 USART0，无 DMA、SysTick 或 CAN。 */
#include "serial.h"
#include "gd32f4xx.h"
#include "gd32f4xx_fmc.h"

__attribute__((used, section("IMAGE_TAG"))) const uint8_t boot_identity[8] = {
    'G', 'M', 'B', '1', MASTER_NODE, FW_VERSION, 0, 0
};
static boot_session_t session;
extern void boot_jump(uint32_t vector_base);

uint32_t boot_read(uint32_t address)
{
    return *(volatile const uint32_t*)address;
}

static void flash_unlock(void)
{
    fmc_unlock();
    FMC_STAT = FMC_STAT_END | FMC_STAT_OPERR | FMC_STAT_WPERR | FMC_STAT_PGMERR | FMC_STAT_PGSERR | FMC_STAT_RDDERR;
}

bool boot_erase(uint32_t address)
{
    int sector = master_erase_sector(address);
    if(sector < 0) return false;
    flash_unlock();
    fmc_state_enum result = fmc_sector_erase(CTL_SN((uint32_t)sector));
    fmc_lock();
    return result == FMC_READY;
}

bool boot_program(uint32_t address, uint32_t value)
{
    if((address & 3u) || !((address >= MASTER_META_BASE && address < MASTER_META_BASE + 16u) ||
        (address >= MASTER_APP_BASE && address < MASTER_APP_END)))
        return false;
    uint32_t old = boot_read(address);
    if(old == value) return true;
    if(old != UINT32_MAX) return false;
    flash_unlock();
    fmc_state_enum result = fmc_word_program(address, value);
    fmc_lock();
    return result == FMC_READY && boot_read(address) == value;
}

static void uart_init(void)
{
    SystemInit();
    rcu_periph_clock_enable(RCU_GPIOA);
    rcu_periph_clock_enable(RCU_USART0);
    uint32_t pins = GPIO_PIN_9 | GPIO_PIN_10;
    gpio_af_set(GPIOA, GPIO_AF_7, pins);
    gpio_mode_set(GPIOA, GPIO_MODE_AF, GPIO_PUPD_PULLUP, pins);
    gpio_output_options_set(GPIOA, GPIO_OTYPE_PP, GPIO_OSPEED_50MHZ, pins);
    usart_baudrate_set(USART0, 921600);
    usart_receive_config(USART0, USART_RECEIVE_ENABLE);
    usart_transmit_config(USART0, USART_TRANSMIT_ENABLE);
    usart_enable(USART0);
}

static void uart_reply(const char* text)
{
    while(*text)
    {
        while(!(USART_STAT0(USART0) & USART_STAT0_TBE)) {}
        USART_DATA(USART0) = (uint8_t)*text++;
    }
    while(!(USART_STAT0(USART0) & USART_STAT0_TC)) {}
}

int main(void)
{
    bool soft_reset = (RCU_RSTSCK & RCU_RSTSCK_SWRSTF) != 0;
    uint32_t cookie = MASTER_COOKIE;
    MASTER_COOKIE = 0;
    RCU_RSTSCK |= RCU_RSTSCK_RSTFC;
    if(master_boot_app(&session, soft_reset, cookie))
        boot_jump(MASTER_APP_BASE);

    uart_init();
    uart_reply("FW MASTER READY\r\n");
    char line[22], reply[24];
    unsigned used = 0;
    bool discard = false;
    for(;;)
    {
        uint32_t flags = USART_STAT0(USART0);
        if(!(flags & (USART_STAT0_RBNE | 15u))) continue;
        int ch = USART_DATA(USART0) & 0xFFu;
        if(flags & 15u) discard = true;
        else if(ch == '\r' || ch == '\n')
        {
            line[used] = 0;
            if(discard) uart_reply("FW ERROR SYNTAX\r\n");
            else if(used)
            {
                bool reboot = master_boot_line(&session, line, reply);
                uart_reply(reply);
                if(reboot) NVIC_SystemReset(); /* 冷启动路径重新核对提交、向量和整包 CRC。 */
            }
            used = 0;
            discard = false;
        }
        else if(ch < 32 || ch > 126 || used == sizeof(line) - 1) discard = true;
        else if(!discard) line[used++] = (char)ch;
    }
}
