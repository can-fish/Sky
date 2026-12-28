/* 由 sky_uart.c 包含一次。TC377 DF0 单端模式最后一个 EEPROM 逻辑扇区。
 * 只追加，不擦除。每条占两页，第一页面向数据，第二页为提交标记及校验。
 * 读到未知内容或断电残页时仅恢复此前最后一条，禁止继续写入该扇区。 */
#include "sky_vision_store.h"

#define VSTORE_BASE      0xAF03F000u
#define VSTORE_BYTES     4096u
#define VSTORE_PAGE      8u
#define VSTORE_RECORD    (2u * VSTORE_PAGE)
#define VSTORE_TAG       0x53560100u  /* SV，版本 1，低字节是记录编号 */
#define VSTORE_COMMIT    0x56495331u  /* VIS1 */

#ifndef SKY_VISION_STORE_TEST
#include "Cpu/Std/IfxCpu.h"
#include "Flash/Std/IfxFlash.h"
#include "Scu/Std/IfxScuWdt.h"
#include "Stm/Std/IfxStm.h"

#if IFXFLASH_DFLASH_END != VSTORE_BASE + VSTORE_BYTES - 1u || IFXFLASH_DFLASH_PAGE_LENGTH != VSTORE_PAGE
#error "Check TC377 DF0 EEPROM geometry"
#endif

/* TC37x FLASH_TC.056：启动后不能假设多位 ECC 错误不会触发总线陷阱。
 * 只在读 DF0 期间改 TRAPDIS，保留硬件纠错，逐页检查错误，再恢复原值。 */
static void vstore_set_trap(uint32_t trap)
{
    boolean enabled = IfxCpu_disableInterrupts();
    uint16 password = IfxScuWdt_getCpuWatchdogPassword();
    IfxScuWdt_clearCpuEndinit(password);
    DMU_HF_ECCC.B.TRAPDIS = trap;
    IfxScuWdt_setCpuEndinit(password);
    IfxCpu_restoreInterrupts(enabled);
}

static uint8_t vstore_begin_read(uint32_t *trap)
{
    if (DMU_HF_PROCONUSR.B.MODE || DMU_HF_CONTROL.B.DDFD ||
        DMU_HF_STATUS.U || DMU_HF_SUSPEND.B.SPND) { return 0u; }
    *trap = DMU_HF_ECCC.B.TRAPDIS;
    if (*trap != 3u) { vstore_set_trap(3u); }
    if (DMU_HF_ECCC.B.TRAPDIS == 3u) { return 1u; }
    vstore_set_trap(*trap);
    return 0u;
}

static void vstore_end_read(uint32_t trap)
{
    if (trap != 3u) { vstore_set_trap(trap); }
}

static uint8_t vstore_read(uint32_t addr, uint32_t page[2])
{
    const volatile uint32_t *src = (const volatile uint32_t *)addr;
    page[0] = src[0];
    if (DMU_HF_ECCS.B.ERRM) { return 0u; }
    page[1] = src[1];
    return !DMU_HF_ECCS.B.ERRM;
}

/* iLLD 的 waitUnbusy 无超时。这里只等 DF0，等待期间不关中断。 */
static uint8_t vstore_wait(void)
{
    uint32_t timeout = (uint32_t)IfxStm_getTicksFromMilliseconds(&MODULE_STM0, 2u);
    uint32_t start = IfxStm_getLower(&MODULE_STM0);
    while (DMU_HF_STATUS.B.D0BUSY)
    {
        if (IfxStm_getLower(&MODULE_STM0) - start >= timeout) { return 0u; }
    }
    __dsync();
    return DMU_HF_ERRSR.U == 0u;
}

static uint8_t vstore_erased(uint32_t addr)
{
    /* 即使读回全零，也需排除上次掉电造成的部分编程。 */
    if (DMU_HF_PROCONDF.B.L || DMU_HF_STATUS.U || DMU_HF_ERRSR.U) { return 0u; }
    IfxFlash_clearStatus(0u);
    IfxFlash_verifyErasedPage(addr);
    return vstore_wait();
}

static uint8_t vstore_program(uint32_t addr, uint32_t lo, uint32_t hi)
{
    uint32_t trap, page[2];
    uint8_t ok;
    if (DMU_HF_STATUS.U || DMU_HF_ERRSR.U || IfxFlash_enterPageMode(addr)) { return 0u; }
    __dsync();
    if (!vstore_wait() || !DMU_HF_STATUS.B.DFPAGE)
    {
        if (!DMU_HF_STATUS.B.D0BUSY) { IfxFlash_resetToRead(0u); }
        return 0u;
    }
    IfxFlash_loadPage2X32(addr, lo, hi);
    if (DMU_HF_ERRSR.U)
    {
        IfxFlash_resetToRead(0u);
        return 0u;
    }
    /* TC3xx 的 Write Page Once 仅适用于 PFLASH。 */
    IfxFlash_writePage(addr);
    if (!vstore_wait() || !vstore_begin_read(&trap)) { return 0u; }
    ok = vstore_read(addr, page) && page[0] == lo && page[1] == hi;
    vstore_end_read(trap);
    return ok;
}
#endif

/* CRC-32/ISO-HDLC，先处理小端标识字，再处理四字节参数。 */
static uint32_t vstore_crc(uint32_t tag, uint32_t data)
{
    uint32_t crc = ~tag;
    unsigned i;
    for (i = 0u; i < 64u; ++i)
    {
        if (i == 32u) { crc ^= data; }
        crc = (crc >> 1) ^ ((crc & 1u) ? 0xEDB88320u : 0u);
    }
    return ~crc;
}

/* 加载只需检查连续有效的前缀。保存还要检查后续全部页面，避免侵占未知内容。 */
#define MODEL_TAG 0x434E0100u
#define TIMED_TAG 0x544D0100u
static uint8_t vstore_scan(uint32_t *last, uint32_t *next, uint32_t *model, uint32_t *timed)
{
    uint32_t trap, offset, record[4];
    uint8_t found = 0u, blank = 0u;
    if (next) { *next = 0u; }
    if (!vstore_begin_read(&trap)) { return 0u; }
    for (offset = 0u; offset < VSTORE_BYTES; offset += VSTORE_RECORD)
    {
        uint32_t addr = VSTORE_BASE + offset;
        uint32_t tag = VSTORE_TAG | (offset / VSTORE_RECORD);
        if (!vstore_read(addr, record) || !vstore_read(addr + VSTORE_PAGE, record + 2))
        {
            break;
        }
        if (!(record[0] | record[1] | record[2] | record[3]))
        {
            if (!next) { break; }
            if (!blank) { *next = addr; }
            blank = 1u;
            continue;
        }
        if (blank) { break; }
        if (record[0] == (TIMED_TAG | (offset / VSTORE_RECORD)) &&
            record[2] == VSTORE_COMMIT && record[3] == vstore_crc(record[0], record[1]))
        {
            if (timed) { *timed = record[1]; found = 1u; }
            continue;
        }
        if (record[2] == (MODEL_TAG | (offset / VSTORE_RECORD)) &&
            record[3] == vstore_crc(record[0]^record[2],record[1]))
        {
            if (model) { model[0]=record[0]; model[1]=record[1]; found=1u; }
            continue;
        }
        if (record[0] != tag || record[2] != VSTORE_COMMIT ||
            record[3] != vstore_crc(tag, record[1])) { break; }
        if (last) { *last = record[1]; found = 1u; }
    }
    vstore_end_read(trap);
    if (next && offset != VSTORE_BYTES) { *next = 0u; }
    return found;
}

uint8_t sky_model_load(uint8_t data[8])
{
    uint32_t last[2];
    if (!vstore_scan(0,0,last,0)) { return 0; }
    for (unsigned i=0;i<8;i++) { data[i]=(uint8_t)(last[i/4]>>(8*(i%4))); }
    return 1;
}

uint8_t sky_model_save(const uint8_t data[8])
{
    uint32_t addr, last[2], words[2]={0,0};
    for (unsigned i=0;i<8;i++) { words[i/4]|=(uint32_t)data[i]<<(8*(i%4)); }
    uint8_t found=vstore_scan(0,&addr,last,0);
    if (!addr) { return 0; }
    if (found && words[0]==last[0] && words[1]==last[1]) { return 1; }
    if (!vstore_erased(addr) || !vstore_erased(addr+VSTORE_PAGE)) { return 0; }
    uint32_t tag=MODEL_TAG | ((addr-VSTORE_BASE)/VSTORE_RECORD);
    return vstore_program(addr,words[0],words[1]) &&
           vstore_program(addr+VSTORE_PAGE,tag,vstore_crc(words[0]^tag,words[1]));
}

uint8_t sky_vision_load(uint8_t data[4])
{
    uint32_t last;
    unsigned i;
    if (!data || !vstore_scan(&last, 0, 0, 0)) { return 0u; }
    for (i = 0u; i < 4u; ++i) { data[i] = (uint8_t)(last >> (8u * i)); }
    return 1u;
}

uint8_t sky_timed_load(uint32_t *word)
{
    return word && vstore_scan(0, 0, 0, word);
}

static uint8_t vstore_save_word(uint32_t type, uint32_t value)
{
    uint32_t addr, last, tag;
    uint8_t found = type == TIMED_TAG ? vstore_scan(0, &addr, 0, &last) :
                                        vstore_scan(&last, &addr, 0, 0);
    if (!addr) { return 0u; }
    if (found && value == last) { return 1u; }
    if (!vstore_erased(addr) || !vstore_erased(addr + VSTORE_PAGE)) { return 0u; }
    tag = type | ((addr - VSTORE_BASE) / VSTORE_RECORD);
    return vstore_program(addr, tag, value) &&
           vstore_program(addr + VSTORE_PAGE, VSTORE_COMMIT, vstore_crc(tag, value));
}

uint8_t sky_timed_save(uint32_t word)
{
    return vstore_save_word(TIMED_TAG, word);
}

uint8_t sky_vision_save(const uint8_t data[4])
{
    if (!data) { return 0u; }
    return vstore_save_word(VSTORE_TAG, (uint32_t)data[0] | ((uint32_t)data[1] << 8) |
                            ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24));
}
