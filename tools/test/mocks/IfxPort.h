#ifndef SKY_TEST_IFX_PORT_H
#define SKY_TEST_IFX_PORT_H

#include <stdint.h>

typedef struct { uint8_t id; } Ifx_P;
extern Ifx_P MODULE_P20, MODULE_P11;
typedef enum { IfxPort_InputMode_pullUp } IfxPort_InputMode;

void IfxPort_setPinModeInput(Ifx_P *port, uint8_t pin, IfxPort_InputMode mode);
uint8_t IfxPort_getPinState(Ifx_P *port, uint8_t pin);

#endif
