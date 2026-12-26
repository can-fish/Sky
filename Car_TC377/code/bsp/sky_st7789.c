#include "code/bsp/sky_st7789.h"
#include "code/bsp/sky_mt9v03x.h"
#include "IfxPort.h"
#include "IfxScuWdt.h"
#include "Qspi/Std/IfxQspi.h"
#include "Stm/Std/IfxStm.h"

#define LCD_BUS (&MODULE_QSPI2)
#define DC 0u
#define RESET_PIN 1u
#define CS 2u
#define BACKLIGHT 4u
static uint32_t header8, header16;

static void pin(uint8_t p, uint8_t high)
{
    if (high) { IfxPort_setPinHigh(&MODULE_P15, p); }
    else { IfxPort_setPinLow(&MODULE_P15, p); }
}

static void output(uint8_t p, uint8_t high)
{
    pin(p, high);
    IfxPort_setPinModeOutput(&MODULE_P15, p, IfxPort_OutputMode_pushPull, IfxPort_OutputIdx_general);
}

static void wait_ms(unsigned ms)
{
    IfxStm_waitTicks(&MODULE_STM0, IfxStm_getTicksFromMicroseconds(&MODULE_STM0, 1000u) * ms);
}

/* GPIO CS remains low between command and data frames. Always drain RX. */
static uint8_t transfer(uint32_t header, uint16_t value)
{
    LCD_BUS->BACONENTRY.U = header;
    LCD_BUS->DATAENTRY[0].U = value;
    for (unsigned i = 0; i < 2048u; ++i)
    {
        Ifx_QSPI_STATUS status = LCD_BUS->STATUS;
        if (status.B.ERRORFLAGS) { return 0; }
        if (status.B.RXFIFOLEVEL)
        {
            (void)LCD_BUS->RXEXIT.U;
            return 1;
        }
    }
    return 0;
}

static uint8_t command(uint8_t op)
{
    pin(DC, 0);
    uint8_t ok = transfer(header8, op);
    pin(DC, 1);
    return ok;
}

uint8_t sky_lcd_init(void)
{
    output(CS, 1);
    output(DC, 1);
    output(BACKLIGHT, 0);
    output(RESET_PIN, 0);
    uint16 password = IfxScuWdt_getCpuWatchdogPassword();
    IfxScuWdt_clearCpuEndinit(password);
    IfxQspi_setEnableModuleRequest(LCD_BUS);
    IfxScuWdt_setCpuEndinit(password);
    for (unsigned n = 0; !IfxQspi_isModuleEnabled(LCD_BUS); ++n)
    {
        if (n >= 10000u) { return 0; }
    }
    uint32_t unit = 4u * SKY_LCD_SCLK_HZ;
    uint32_t div = ((uint32_t)IfxScuCcu_getQspiFrequency() + unit - 1u) / unit;
    if (!div || div > 256u) { return 0; }
    Ifx_QSPI_GLOBALCON global = { .U = 0 };
    global.B.TQ = div - 1u;
    global.B.EXPECT = IfxQspi_ExpectTimeout_2097152;
    global.B.MS = IfxQspi_Mode_master;
    global.B.RESETS = 1;
    global.B.CLKSEL = 1;
    LCD_BUS->GLOBALCON.U = global.U;
    LCD_BUS->GLOBALCON1.U = 0;
    Ifx_QSPI_ECON econ = { .U = 0 };
    econ.B.A = 1;
    econ.B.B = 2;
    LCD_BUS->ECON[0].U = econ.U;
    LCD_BUS->SSOC.U = 0;
    Ifx_QSPI_BACON cfg = { .U = 0 };
    cfg.B.MSB = 1;
    cfg.B.LAST = 1;
    cfg.B.DL = 7;
    header8 = cfg.U;
    cfg.B.DL = 15;
    header16 = cfg.U;
    IfxPort_PadDriver pad = IfxPort_PadDriver_cmosAutomotiveSpeed2;
    IfxQspi_initMtsrOutPin(&IfxQspi2_MTSR_P15_5_OUT, IfxPort_OutputMode_pushPull, pad);
    IfxQspi_initSclkOutPin(&IfxQspi2_SCLK_P15_3_OUT, IfxPort_OutputMode_pushPull, pad);
    IfxQspi_clearAllEventFlags(LCD_BUS);
    IfxQspi_run(LCD_BUS);
    wait_ms(20);
    pin(RESET_PIN, 1);
    wait_ms(120);
    pin(CS, 0);
    uint8_t ok = command(0x11);
    wait_ms(120);
    ok = ok && command(0x36) && transfer(header8, SKY_LCD_MADCTL) &&
         command(0x3a) && transfer(header8, 0x55) &&
         command(SKY_LCD_INVERT ? 0x21 : 0x20) && command(0x13) && command(0x29);
    pin(CS, 1);
    wait_ms(20);
    pin(BACKLIGHT, ok);
    return ok;
}

uint8_t sky_lcd_line(uint16_t x, uint16_t y, const uint16_t *pixels, unsigned count)
{
    if (x >= SKY_LCD_WIDTH || y >= SKY_LCD_HEIGHT || !count || count > SKY_LCD_WIDTH - x)
    {
        return 0;
    }
    x += SKY_LCD_X_OFFSET;
    y += SKY_LCD_Y_OFFSET;
    pin(CS, 0);
    uint8_t ok = command(0x2a) && transfer(header16, x) && transfer(header16, x + count - 1u) &&
                 command(0x2b) && transfer(header16, y) && transfer(header16, y) && command(0x2c);
    for (unsigned i = 0; ok && i < count; ++i)
    {
        ok = transfer(header16, pixels[i]);
#if SKY_CAMERA_MODE == 2
        /* FV edges are polled, even during a full-width display transfer. */
        if ((i & 31u) == 31u) { sky_mt9v03x_poll(); }
#endif
    }
    pin(CS, 1);
    return ok;
}
