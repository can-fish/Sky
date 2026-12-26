#ifndef SKY_22_377_RESERVED_PINS_H
#define SKY_22_377_RESERVED_PINS_H

/* 22 届 377 主板预留接口。以下宏仅描述接线。 */

/* 左右翼为暂定分配；插座 1=信号，2=电源，3=GND。 */
#define SKY_22_377_WING_LEFT_PWM_PORT      2u /* P13-1，P02.7；P13-2 为 VCCSTEER */
#define SKY_22_377_WING_LEFT_PWM_PIN       7u
#define SKY_22_377_WING_RIGHT_PWM_PORT     2u /* P7-1，P02.6；P7-2 为 VCC5V */
#define SKY_22_377_WING_RIGHT_PWM_PIN      6u

/* 编码器座 1=GND，2=VCC3V3，3=A，4=B/DIR，5=Z（未接），6=NC。 */
#define SKY_22_377_ENCODER_A_PORT          2u /* P02.8，GPT12 T4INA */
#define SKY_22_377_ENCODER_A_PIN           8u
#define SKY_22_377_ENCODER_B_DIR_PORT      0u /* P00.9，GPT12 T4EUDA */
#define SKY_22_377_ENCODER_B_DIR_PIN       9u

#endif
