#include "code/bsp/sky_key.h"
#include "IfxPort.h"

/* TC377 主控板按键，内部上拉、按下为低电平。 */
#define S2_PORT (&MODULE_P20)
#define S2_PIN  6u
#define S3_PORT (&MODULE_P20)
#define S3_PIN  7u
#define S4_PORT (&MODULE_P11)
#define S4_PIN  2u
#define S5_PORT (&MODULE_P11)
#define S5_PIN  3u

void sky_key_init(void)
{
    IfxPort_setPinModeInput(S2_PORT, S2_PIN, IfxPort_InputMode_pullUp);
    IfxPort_setPinModeInput(S3_PORT, S3_PIN, IfxPort_InputMode_pullUp);
    IfxPort_setPinModeInput(S4_PORT, S4_PIN, IfxPort_InputMode_pullUp);
    IfxPort_setPinModeInput(S5_PORT, S5_PIN, IfxPort_InputMode_pullUp);
}

uint8_t sky_key_read(void)
{
    uint8_t keys = 0u;
    if (!IfxPort_getPinState(S2_PORT, S2_PIN)) { keys |= SKY_KEY_DRIVE; }
    if (!IfxPort_getPinState(S3_PORT, S3_PIN)) { keys |= SKY_KEY_LEFT; }
    if (!IfxPort_getPinState(S4_PORT, S4_PIN)) { keys |= SKY_KEY_RIGHT; }
    if (!IfxPort_getPinState(S5_PORT, S5_PIN)) { keys |= SKY_KEY_CALIBRATE; }
    return keys;
}
