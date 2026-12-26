#ifndef SKY_ST7789_H
#define SKY_ST7789_H
#include <stdint.h>

/* 240 x 320 ST7789, 4-wire SPI. Adjust for module glass and mounting. */
#define SKY_LCD_MADCTL 0x60u
#define SKY_LCD_INVERT 1
#define SKY_LCD_X_OFFSET 0u
#define SKY_LCD_Y_OFFSET 0u
#define SKY_LCD_SCLK_HZ 16000000u
#define SKY_LCD_WIDTH 320u
#define SKY_LCD_HEIGHT 240u

uint8_t sky_lcd_init(void);
uint8_t sky_lcd_line(uint16_t x, uint16_t y, const uint16_t *pixels, unsigned count);
uint8_t sky_display_poll(uint32_t now_us);
extern volatile uint32_t g_sky_lcd_frames, g_sky_lcd_errors;
#endif
