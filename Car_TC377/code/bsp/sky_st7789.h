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
enum { SKY_LCD_ERROR, SKY_LCD_DONE, SKY_LCD_DEFER };
uint8_t sky_lcd_line(uint16_t x, uint16_t y, const uint16_t *pixels, unsigned count, uint8_t mode);
uint8_t sky_display_poll(uint32_t now_us);
uint8_t sky_display_poll_test(uint32_t now_us, uint8_t mode);
extern volatile uint32_t g_sky_lcd_frames, g_sky_lcd_errors;
typedef struct {
    uint32_t live, held, expired, missing, last_seq, last_age_us;
    /* Unique live camera frames only. Totals wrap like STM0. */
    uint32_t scans, scan_seq, scan_work_us, scan_elapsed_us, scan_age_us;
    uint32_t max_work_us, max_elapsed_us, max_age_us;
} sky_preview_stats_t;
extern sky_preview_stats_t g_sky_preview_stats;
#endif
