#include "code/bsp/sky_mt9v03x.h"

#if SKY_CAMERA_MODE
#include "Port/Std/IfxPort.h"
#include "Stm/Std/IfxStm.h"

#define CAMERA_SCL 3u
#define CAMERA_SDA 2u
#define CHIP_VERSION 0x00u
#define MT9V034_ID 0x1324u

volatile sky_camera_diagnostics_t g_sky_camera;
static uint32_t ticks_per_us;

static void delay_us(uint32_t us)
{
    uint32_t start = (uint32_t)IfxStm_get(&MODULE_STM0);
    while ((uint32_t)IfxStm_get(&MODULE_STM0) - start < ticks_per_us * us) {}
}

static void pull_low(uint8_t pin)
{
    IfxPort_setPinLow(&MODULE_P02, pin);
}

static void release(uint8_t pin)
{
    IfxPort_setPinHigh(&MODULE_P02, pin);
}

static uint8_t read_pin(uint8_t pin)
{
    return IfxPort_getPinState(&MODULE_P02, pin) != 0;
}

static uint8_t clock_high(void)
{
    release(CAMERA_SCL);
    for (unsigned i = 0; i < 100; ++i)
    {
        if (read_pin(CAMERA_SCL)) { return 1u; }
        delay_us(1);
    }
    return 0u;
}

static uint8_t start(void)
{
    release(CAMERA_SDA);
    delay_us(5);
    if (!clock_high() || !read_pin(CAMERA_SDA)) { return 0u; }
    delay_us(5);
    pull_low(CAMERA_SDA);
    delay_us(5);
    pull_low(CAMERA_SCL);
    return 1u;
}

static void stop(void)
{
    pull_low(CAMERA_SCL);
    pull_low(CAMERA_SDA);
    delay_us(5);
    clock_high();
    delay_us(5);
    release(CAMERA_SDA);
    delay_us(5);
}

/* SDA is released for every 1 bit, including data read from the sensor. */
static uint8_t bit(uint8_t release_data, uint8_t *sample)
{
    if (release_data) { release(CAMERA_SDA); }
    else { pull_low(CAMERA_SDA); }
    delay_us(5);
    if (!clock_high()) { return 0u; }
    delay_us(5);
    *sample = read_pin(CAMERA_SDA);
    pull_low(CAMERA_SCL);
    return 1u;
}

static uint8_t send(uint8_t value)
{
    uint8_t sample;
    for (unsigned i = 0; i < 8; ++i)
    {
        if (!bit(value & 0x80u, &sample)) { return 0u; }
        value <<= 1;
    }
    return bit(1u, &sample) && !sample;
}

static uint8_t read_register(uint8_t address, uint8_t reg, uint16_t *out)
{
    uint16_t result = 0u;
    uint8_t ok = start() && send(address) && send(reg) && start() && send(address | 1u);
    for (unsigned i = 0; ok && i < 16; ++i)
    {
        uint8_t sample = 0u;
        ok = bit(1u, &sample);
        result = (uint16_t)((result << 1) | sample);
        if (ok && (i == 7u || i == 15u)) { ok = bit(i == 15u, &sample); }
    }
    stop();
    if (ok) { *out = result; }
    return ok;
}

#if SKY_CAMERA_MODE == 2
#include "user/isr_config.h"
#include "Cpu/Std/IfxCpu.h"
#include "Dma/Std/IfxDma.h"
#include "Scu/Std/IfxScuEru.h"
#include "Src/Std/IfxSrc.h"
#include "IfxSrc_reg.h"

#include "sky_camera_frame.h"

/* TREL is 14 bits. Reload without pausing, keep DADR bounded even if FV sticks high.
 * The reload period differs from the ring size so TCOUNT detects a ring wrap. */
#define RAW_RING 32768u
#define DMA_CH ((IfxDma_ChannelId)SKY_DMA_CAMERA)
#define FV IfxScuEru_InputChannel_3
#define PCLK IfxScuEru_InputChannel_2
#define GATE IfxScuEru_OutputChannel_0
#define CAMERA_TIMEOUT_US 100000u

#if defined(__TASKING__)
#pragma section farbss "bss_cpu1"
#endif
IFX_ALIGN(32768) static uint8_t camera_raw[RAW_RING];
uint8_t g_sky_camera_pixels[2][FRAME_BYTES + 1u];
sky_camera_stats_t g_sky_camera_stats;
#if defined(__TASKING__)
#pragma section farbss restore
#pragma section farbss "sky_cam1_nc"
IFX_ALIGN(32768) static uint8_t camera_dlmu1[RAW_RING];
#pragma section farbss restore
#pragma section farbss "sky_cam2_nc"
IFX_ALIGN(32768) static uint8_t camera_dlmu2[RAW_RING];
#pragma section farbss restore
#endif
static uint8_t *armed_raw;
static uint32_t armed_us, dst_start;
static uint8_t writing_slot;
static uint8_t armed, seen_fv;

static uint8_t set_register(uint8_t reg, uint16_t value)
{
    uint8_t address = (uint8_t)(g_sky_camera.address_7bit << 1);
    uint16_t readback;
    uint8_t ok = start() && send(address) && send(reg) &&
                 send((uint8_t)(value >> 8)) && send((uint8_t)value);
    stop();
    if (!ok || !read_register(address, reg, &readback) || readback!=value) { return 0u; }
    /* Reuse verified startup reads. No I2C traffic during capture. */
    switch (reg) {
    case 0x0D: g_sky_camera_stats.read_mode_ab=readback; break;
    case 0x0E: g_sky_camera_stats.read_mode_ab|=(uint32_t)readback<<16; break;
    case 0x72: g_sky_camera_stats.pixel_control=readback; break;
    case 0x05: g_sky_camera_stats.hblank_ab=readback; break;
    case 0xCD: g_sky_camera_stats.hblank_ab|=(uint32_t)readback<<16; break;
    default: break;
    }
    return 1u;
}

static uint8_t update_register(uint8_t reg, uint16_t mask, uint16_t bits)
{
    uint16_t current;
    uint8_t address = (uint8_t)(g_sky_camera.address_7bit << 1);
    return read_register(address, reg, &current) &&
           set_register(reg, (uint16_t)((current & ~mask) | bits));
}

static uint8_t configure_sensor(void)
{
    /* 4x bin in both axes. Program both contexts so an active context B is also valid.
     * Use a multiple of four master clocks for deterministic horizontal blanking. */
    return set_register(0x05, CAMERA_HBLANK) && set_register(0xCD, CAMERA_HBLANK) &&
           set_register(0x02, 84u) && set_register(0x03, SKY_CAMERA_HEIGHT * 4u) &&
           set_register(0x04, SKY_CAMERA_WIDTH * 4u) && update_register(0x0D, 0x00CFu, 0x000Au) &&
           set_register(0xCA, 84u) && set_register(0xCB, SKY_CAMERA_HEIGHT * 4u) &&
           set_register(0xCC, SKY_CAMERA_WIDTH * 4u) && update_register(0x0E, 0x000Fu, 0x000Au) &&
           update_register(0x72, 0x001Cu, 0u);
}

static void setup_gate(void)
{
    for (uint8_t i = 0; i < 8; ++i)
    {
        IfxPort_setPinModeInput(&MODULE_P00, i, IfxPort_InputMode_noPullDevice);
    }
    IfxScuEru_clearInputChannelConfiguration(FV);
    IfxScuEru_clearInputChannelConfiguration(PCLK);
    IfxScuEru_clearOutputChannelConfiguration(GATE);
    IfxScuEru_clearEventFlag(FV);
    IfxScuEru_initReqPin(&IfxScu_REQ3C_P02_0_IN, IfxPort_InputMode_pullDown);
    IfxScuEru_initReqPin(&IfxScu_REQ2B_P02_1_IN, IfxPort_InputMode_noPullDevice);
    IfxScuEru_enableRisingEdgeDetection(FV);
    IfxScuEru_enableAutoClear(FV);
    IfxScuEru_setFlagPatternDetection(GATE, FV, TRUE);
    IfxScuEru_setInterruptGatingPattern(GATE, IfxScuEru_InterruptGatingPattern_patternMatch);
    IfxScuEru_connectTrigger(PCLK, IfxScuEru_InputNodePointer_0);
    IfxScuEru_enableRisingEdgeDetection(PCLK);
    IfxScuEru_enableTriggerPulse(PCLK);
    IfxSrc_init(&SRC_SCUERU0, IfxSrc_Tos_dma, SKY_DMA_CAMERA);
}

static void arm(uint32_t now)
{
    /* Reset the address and reload counter between frames. */
    IfxDma_disableChannelTransaction(&MODULE_DMA, DMA_CH);
    IfxDma_resetChannel(&MODULE_DMA, DMA_CH);
    uint32_t start_ticks = (uint32_t)IfxStm_get(&MODULE_STM0);
    while (!IfxDma_isChannelReset(&MODULE_DMA, DMA_CH))
    {
        if ((uint32_t)IfxStm_get(&MODULE_STM0) - start_ticks >= ticks_per_us * 100u)
        {
            g_sky_camera.status = SKY_CAMERA_CONFIG_ERROR;
            return;
        }
    }
    MODULE_DMA.CH[DMA_CH].CHCFGR.U = 0u;
    MODULE_DMA.CH[DMA_CH].ADICR.U = 0u;
    IfxDma_setChannelMoveSize(&MODULE_DMA, DMA_CH, IfxDma_ChannelMoveSize_8bit);
    IfxDma_setChannelSingleTransfer(&MODULE_DMA, DMA_CH);
    IfxDma_enableSourceCircularBuffer(&MODULE_DMA, DMA_CH);
    IfxDma_setCircularBufferSourceLength(&MODULE_DMA, DMA_CH, 0u);
    IfxDma_setChannelDestinationIncrementStep(&MODULE_DMA, DMA_CH, IfxDma_ChannelIncrementStep_1,
        IfxDma_ChannelIncrementDirection_positive, IfxDma_ChannelIncrementCircular_none);
    MODULE_DMA.CH[DMA_CH].CHCFGR.B.CHMODE = 1u;
    IfxDma_enableDestinationCircularBuffer(&MODULE_DMA, DMA_CH);
    IfxDma_setCircularBufferDestinationLength(&MODULE_DMA, DMA_CH, 15u);
    IfxDma_enableChannelTransactionLostError(&MODULE_DMA, DMA_CH);
    writing_slot = (uint8_t)(g_sky_camera.latest_slot ^ 1u);
    armed_us = now;
    seen_fv = 0u;
    IfxDma_clearChannelTransactionRequestLost(&MODULE_DMA, DMA_CH);
    IfxDma_clearChannelInterrupt(&MODULE_DMA, DMA_CH);
    IfxDma_setChannelSourceAddress(&MODULE_DMA, DMA_CH, (const void *)&MODULE_P00.IN.U);
    /* Latch once between frames. A lease change during FV must never
     * redirect the unpacker or DMA partway through an image. */
    armed_raw = camera_raw;
#if defined(__TASKING__)
    if (g_sky_camera_stats.requested_bank==1u) { armed_raw=camera_dlmu1; }
    if (g_sky_camera_stats.requested_bank==2u) { armed_raw=camera_dlmu2; }
#endif
    dst_start = IFXCPU_GLB_ADDR_DSPR(1u, armed_raw);
    IfxDma_setChannelDestinationAddress(&MODULE_DMA, DMA_CH, (void *)dst_start);
    IfxDma_setChannelTransferCount(&MODULE_DMA, DMA_CH, SKY_CAMERA_DMA_PERIOD);
    if (read_pin(0u)) { return; }
    IfxSrc_clearRequest(&SRC_SCUERU0);
    IfxSrc_clearOverrun(&SRC_SCUERU0);
    IfxDma_enableChannelTransaction(&MODULE_DMA, DMA_CH);
    __dsync();
    IfxSrc_enable(&SRC_SCUERU0);
    armed = 1u;
}

uint32_t sky_camera_clock_us(void)
{
    return (uint32_t)(IfxStm_get(&MODULE_STM0) / ticks_per_us);
}

uint8_t sky_mt9v03x_poll(void)
{
    return sky_mt9v03x_poll_at(sky_camera_clock_us());
}

/* FV gates new PCLK requests. Keep the existing final-edge guard, then
 * check both stages before closing them. No wait on a stuck-high FV. */
static sky_camera_tail_t stop_capture(uint8_t frame_end)
{
    sky_camera_tail_t tail={0};
    tail.at_end=IfxDma_getChannelTransactionRequestLost(&MODULE_DMA,DMA_CH);
    if (frame_end) {
        delay_us(1u);
        uint32_t start_ticks=MODULE_STM0.TIM0.U;
        while (IfxSrc_isRequested(&SRC_SCUERU0) ||
               IfxDma_isChannelTransactionPending(&MODULE_DMA,DMA_CH)) {
            tail.busy=1u;
            if (MODULE_STM0.TIM0.U-start_ticks>=4u*ticks_per_us) {
                tail.timeout=1u;
                break;
            }
        }
        tail.after_drain=IfxDma_getChannelTransactionRequestLost(&MODULE_DMA,DMA_CH);
    }
    IfxSrc_disable(&SRC_SCUERU0);
    IfxDma_disableChannelTransaction(&MODULE_DMA,DMA_CH);
    __dsync();
    tail.after_stop=IfxDma_getChannelTransactionRequestLost(&MODULE_DMA,DMA_CH);
    tail.overrun=IfxSrc_isOverrun(&SRC_SCUERU0);
    return tail;
}

uint8_t sky_mt9v03x_poll_at(uint32_t now)
{
    if (g_sky_camera.status < SKY_CAMERA_NO_FRAME) {
        g_sky_camera_stats.lcd_hold=0;
        return 0;
    }
    uint8_t fv = read_pin(0u);
    sky_camera_window(&g_sky_camera_stats,now,fv);
    if (!armed)
    {
        if (!fv) { arm(now); return 1; }
        return 0;
    }
    if (fv) { seen_fv = 1u; }
    uint8_t frame_end = seen_fv && !fv;
    if (!frame_end && now - armed_us < CAMERA_TIMEOUT_US) { return 0; }

    sky_camera_tail_t tail=stop_capture(frame_end);
    uint32_t end_addr = IfxDma_getChannelDestinationAddress(&MODULE_DMA, DMA_CH);
    uint32_t captured = end_addr - dst_start;
    g_sky_camera_stats.last_dma_base = end_addr & ~(RAW_RING-1u);
    uint32_t remaining = IfxDma_getChannelTransferCount(&MODULE_DMA, DMA_CH);
    g_sky_camera.raw_count = (uint16_t)captured;
    g_sky_camera.pixel_count = (uint16_t)captured;
    g_sky_camera.request_lost=sky_camera_tail_record(&g_sky_camera_stats,&tail,captured);
    uint8_t consistent = sky_camera_frame_consistent(&tail,captured,remaining);
    uint8_t accepted = frame_end && !g_sky_camera.request_lost && consistent &&
        sky_camera_unpack(g_sky_camera_pixels[writing_slot], armed_raw, captured);
    sky_camera_record(&g_sky_camera_stats, now, g_sky_camera.t_capture_us,
        g_sky_camera.seq, captured, remaining, now-armed_us, frame_end, fv,
        g_sky_camera.request_lost, consistent, accepted);
    if (accepted)
    {
        g_sky_camera.pixel_count = FRAME_BYTES;
        g_sky_camera.latest_slot = writing_slot;
        g_sky_camera.t_capture_us = now;
        ++g_sky_camera.seq;
        g_sky_camera.status = SKY_CAMERA_FRAME_READY;
    }
    else
    {
        if (tail.at_end) { g_sky_camera_stats.bad_flags |= 32u; }
        if (tail.overrun) { g_sky_camera_stats.bad_flags |= 64u; }
        if (tail.timeout) { g_sky_camera_stats.bad_flags |= 128u; }
        ++g_sky_camera.dropped;
        g_sky_camera.status = frame_end ? SKY_CAMERA_BAD_FRAME : SKY_CAMERA_NO_FRAME;
    }
    armed = 0u;
    return 1;
}
#endif

void sky_mt9v03x_init(void)
{
    static const uint8_t addresses[] = {0x90, 0x98, 0xB0, 0xB8};
    ticks_per_us = (uint32_t)IfxStm_getTicksFromMicroseconds(&MODULE_STM0, 1u);
    if (!ticks_per_us) { g_sky_camera.status = SKY_CAMERA_CONFIG_ERROR; return; }
    release(CAMERA_SCL);
    release(CAMERA_SDA);
    IfxPort_setPinModeOutput(&MODULE_P02, CAMERA_SCL, IfxPort_OutputMode_openDrain, IfxPort_OutputIdx_general);
    IfxPort_setPinModeOutput(&MODULE_P02, CAMERA_SDA, IfxPort_OutputMode_openDrain, IfxPort_OutputIdx_general);
    delay_us(20000u);
    if (!read_pin(CAMERA_SCL) || !read_pin(CAMERA_SDA))
    {
        g_sky_camera.status = SKY_CAMERA_BUS_BUSY;
        return;
    }
    g_sky_camera.status = SKY_CAMERA_NO_ACK;
    for (unsigned i = 0; i < sizeof(addresses); ++i)
    {
        uint16_t chip_id;
        if (read_register(addresses[i], CHIP_VERSION, &chip_id))
        {
            g_sky_camera.chip_id = chip_id;
            g_sky_camera.address_7bit = addresses[i] >> 1;
            g_sky_camera.status = SKY_CAMERA_PROBED;
            break;
        }
    }
#if SKY_CAMERA_MODE == 2
    if (g_sky_camera.status != SKY_CAMERA_PROBED) { return; }
    if (g_sky_camera.chip_id != MT9V034_ID)
    {
        g_sky_camera.status = SKY_CAMERA_UNSUPPORTED;
        return;
    }
    if (!configure_sensor() || MODULE_DMA.CLC.B.DISS)
    {
        g_sky_camera.status = SKY_CAMERA_CONFIG_ERROR;
        return;
    }
    /* No I2C traffic while DMA is armed. */
    sky_camera_read_timing(&g_sky_camera_stats,(uint8_t)(g_sky_camera.address_7bit<<1),
                           read_register,delay_us);
    setup_gate();
    g_sky_camera.status = SKY_CAMERA_NO_FRAME;
#endif
}
#endif
