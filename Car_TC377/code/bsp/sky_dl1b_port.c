#include "code/bsp/sky_dl1b.h"

#include "Port/Std/IfxPort.h"
#include "Stm/Std/IfxStm.h"

#define SCL 4u
#define SDA 5u
#define XS  0u /* P13.0, active low. INT is not connected. */
#define ADDR 0x29u
static uint32_t ticks;
static void (*between_bytes)(void);

static void delay(void)
{
    uint32_t start = (uint32_t)IfxStm_get(&MODULE_STM0);
    while ((uint32_t)IfxStm_get(&MODULE_STM0) - start < ticks * 5u) {}
}

static void level(uint8_t pin, uint8_t high)
{
    if (high) { IfxPort_setPinHigh(&MODULE_P33, pin); }
    else { IfxPort_setPinLow(&MODULE_P33, pin); }
}

static uint8_t high_clock(void)
{
    level(SCL, 1);
    for (unsigned i = 0; i < 20; ++i)
    {
        delay();
        if (IfxPort_getPinState(&MODULE_P33, SCL)) { return 1; }
    }
    return 0;
}

static uint8_t begin(void)
{
    level(SDA, 1);
    delay();
    if (!high_clock() || !IfxPort_getPinState(&MODULE_P33, SDA)) { return 0; }
    level(SDA, 0);
    delay();
    level(SCL, 0);
    return 1;
}

static uint8_t finish(void)
{
    level(SCL, 0);
    level(SDA, 0);
    delay();
    uint8_t ok = high_clock();
    level(SDA, 1);
    delay();
    return ok && IfxPort_getPinState(&MODULE_P33, SDA);
}

static uint8_t pulse(uint8_t out, uint8_t *in)
{
    level(SDA, out);
    delay();
    if (!high_clock()) { return 0; }
    *in = IfxPort_getPinState(&MODULE_P33, SDA) != 0;
    level(SCL, 0);
    return 1;
}

static uint8_t send_byte(uint8_t data)
{
    between_bytes(); /* SCL low, service UART without interrupting a bit. */
    uint8_t in;
    for (unsigned mask = 128; mask; mask >>= 1)
    {
        if (!pulse(data & mask, &in)) { return 0; }
    }
    return pulse(1, &in) && !in;
}

static uint8_t select_reg(uint16_t reg)
{
    return begin() && send_byte(ADDR << 1) && send_byte((uint8_t)(reg >> 8)) &&
           send_byte((uint8_t)reg);
}

uint8_t sky_dl1b_write(uint16_t reg, const uint8_t *data, unsigned n)
{
    uint8_t ok = select_reg(reg);
    for (unsigned i = 0; ok && i < n; ++i) { ok = send_byte(data[i]); }
    return finish() && ok;
}

uint8_t sky_dl1b_read(uint16_t reg, uint8_t *data, unsigned n)
{
    uint8_t ok = select_reg(reg) && begin() && send_byte((ADDR << 1) | 1u);
    for (unsigned i = 0; ok && i < n; ++i)
    {
        uint8_t in = 0, value = 0;
        for (unsigned j = 0; ok && j < 8; ++j)
        {
            ok = pulse(1, &in);
            value = (uint8_t)((value << 1) | in);
        }
        ok = ok && pulse(i + 1u == n, &in);
        data[i] = value;
        between_bytes();
    }
    return finish() && ok;
}

void sky_dl1b_xs_release(uint8_t release)
{
    /* Leave the high voltage to the module's pull-up. */
    if (release) { IfxPort_setPinHigh(&MODULE_P13, XS); }
    else { IfxPort_setPinLow(&MODULE_P13, XS); }
}

uint8_t sky_dl1b_xs_level(void)
{
    return IfxPort_getPinState(&MODULE_P13, XS) != 0;
}

uint8_t sky_dl1b_port_init(void (*service)(void))
{
    between_bytes = service;
    ticks = (uint32_t)IfxStm_getTicksFromMicroseconds(&MODULE_STM0, 1u);
    if (!ticks || !service) { return 0; }
    sky_dl1b_xs_release(1);
    IfxPort_setPinModeOutput(&MODULE_P13, XS, IfxPort_OutputMode_openDrain, IfxPort_OutputIdx_general);
    level(SCL, 1);
    level(SDA, 1);
    IfxPort_setPinModeOutput(&MODULE_P33, SCL, IfxPort_OutputMode_openDrain, IfxPort_OutputIdx_general);
    IfxPort_setPinModeOutput(&MODULE_P33, SDA, IfxPort_OutputMode_openDrain, IfxPort_OutputIdx_general);
    return 1;
}
