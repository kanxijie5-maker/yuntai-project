/* GD32F303/CAN0 驻留引导。升级期间 PB11 拉高、PB10 拉低，PWM 定时器保持复位态。 */
#include "update.h"
#include "gd32f30x.h"

#if !defined(GIMBAL_NODE) || GIMBAL_NODE < 0 || GIMBAL_NODE > 2
#error "Select Boot_Yaw, Boot_Roll or Boot_Pitch"
#endif

__attribute__((used, section("IMAGE_TAG"))) const uint8_t boot_identity[8] = {
    'G', 'B', 'L', '1', GIMBAL_NODE, FW_VERSION, 0, 0
};
static boot_session_t session;
extern void boot_jump(uint32_t vector_base);

uint32_t boot_read(uint32_t address)
{
    /* 最长镜像约 220 KiB；即便选项字启用了硬件看门狗，整区 CRC 也每页续期一次。 */
    if(!(address % BOOT_PAGE))
        FWDGT_CTL = FWDGT_KEY_RELOAD;
    return *(volatile const uint32_t*)address;
}

/* 所有擦写只允许本片的提交页和应用槽，末尾校准数据与驻留代码均在边界之外。 */
bool boot_erase(uint32_t page)
{
    if((page % BOOT_PAGE) || (page != FW_META_BASE && (page < FW_APP_BASE || page >= FW_APP_END)))
        return false;
    FWDGT_CTL = FWDGT_KEY_RELOAD;
    fmc_bank0_unlock();
    FMC_STAT0 = FMC_STAT0_ENDF | FMC_STAT0_PGERR | FMC_STAT0_WPERR;
    fmc_state_enum result = fmc_page_erase(page);
    fmc_bank0_lock();
    return result == FMC_READY;
}

bool boot_program(uint32_t address, uint32_t value)
{
    if((address & 3u) || !((address >= FW_META_BASE && address < FW_META_BASE + 16u) ||
        (address >= FW_APP_BASE && address < FW_APP_END)))
        return false;
    if(boot_read(address) == value)
        return true;
    if(boot_read(address) != UINT32_MAX)
        return false;
    fmc_bank0_unlock();
    FMC_STAT0 = FMC_STAT0_ENDF | FMC_STAT0_PGERR | FMC_STAT0_WPERR;
    fmc_state_enum result = fmc_word_program(address, value);
    fmc_bank0_lock();
    return result == FMC_READY && boot_read(address) == value;
}

static void start_app(void)
{
    __disable_irq();
    rcu_periph_reset_enable(RCU_CAN0RST);
    rcu_periph_reset_disable(RCU_CAN0RST);
    /* 此引导只轮询 CAN 和 DWT，未启用 SysTick 或任何外设 IRQ。 */
    SysTick->CTRL = 0;
    for(unsigned i = 0; i < 3; ++i)
    {
        NVIC->ICER[i] = UINT32_MAX;
        NVIC->ICPR[i] = UINT32_MAX;
    }
    FWDGT_CTL = FWDGT_KEY_RELOAD;
    boot_jump(FW_APP_BASE);
}

int main(void)
{
    rcu_periph_clock_enable(RCU_GPIOB);
    GPIO_BOP(GPIOB) = GPIO_PIN_11;
    GPIO_BC(GPIOB) = GPIO_PIN_10;
    gpio_init(GPIOB, GPIO_MODE_OUT_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_11 | GPIO_PIN_10);
    rcu_periph_clock_enable(RCU_AF);
    AFIO_PCF0 = PCF0_CAN_REMAP(2) | PCF0_SWJ_CFG(2);
    gpio_init(GPIOB, GPIO_MODE_IPU, GPIO_OSPEED_50MHZ, GPIO_PIN_8);
    gpio_init(GPIOB, GPIO_MODE_AF_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_9);
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    /* 应用接受升级后执行软件复位，给电脑超时重发首个 HELLO 留出 15 秒。 */
    bool soft_reset = (RCU_RSTSCK & RCU_RSTSCK_SWRSTF) != 0;
    RCU_RSTSCK |= RCU_RSTSCK_RSTFC;
    bool can_ready = bus_init(FW_REQ_ID + GIMBAL_NODE, 0x7FFu);
    boot_open(&session, GIMBAL_NODE);
    uint32_t last = DWT->CYCCNT;
    bool run_after_ack = false;
    for(;;)
    {
        FWDGT_CTL = FWDGT_KEY_RELOAD;
        bus_frame_t req, rsp;
        if(run_after_ack && (CAN_TSTAT(CAN0) & CAN_TSTAT_MTFNERR0))
            start_app();
        if(can_ready && bus_read(&req) && boot_request(&session, GIMBAL_NODE, &req, &rsp))
        {
            /* MTF0 写 1 单独清除旧的 mailbox0 完成标志，再判断本次 BOOT ACK 真正发完。 */
            CAN_TSTAT(CAN0) = CAN_TSTAT_MTF0;
            bool queued = bus_send(&rsp);
            run_after_ack = queued && req.data[0] == FW_BOOT && rsp.data[1] == FW_OK;
            if(rsp.data[1] == FW_OK)
                last = DWT->CYCCNT;
        }
        uint32_t wait = session.hello || soft_reset ? SystemCoreClock * 15u : SystemCoreClock + SystemCoreClock / 2u;
        if(DWT->CYCCNT - last >= wait)
        {
            if(session.state == FW_RECEIVING)
                boot_open(&session, GIMBAL_NODE); /* 半包超时：保留待恢复状态，允许从头重发。 */
            if(session.state == FW_COMMITTED)
                start_app();
            session.hello = false;
            soft_reset = false;
            last = DWT->CYCCNT;
        }
    }
}
