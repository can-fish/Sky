#include "sky_test.h"
#include "code/common/sky_shared.h"
#include "code/bsp/sky_mt9v03x.h"
#include "code/bsp/sky_st7789.h"
#include <string.h>

volatile sky_camera_diagnostics_t g_sky_camera;
uint8_t g_sky_camera_pixels[2][SKY_CAMERA_WIDTH * SKY_CAMERA_HEIGHT + 1u];
static uint16_t screen[240][320];
static unsigned lines, pixels;
static int fail_bus;

uint8_t sky_lcd_line(uint16_t x, uint16_t y, const uint16_t *data, unsigned n)
{
    if (fail_bus) { return 0; }
    if (x + n > 320 || y >= 240 || !n) { CHECK(0, "window"); return 0; }
    memcpy(screen[y] + x, data, n * 2);
    ++lines;
    pixels += n;
    return 1;
}

static void refresh(uint32_t now)
{
    for (unsigned i = 0; i < 242; ++i) { sky_display_poll(now); }
}

int main(void)
{
    puts("== ST7789 simulated panel / CPU1 ==");
    sky_panel_data_t p = { .generation = 1, .page = UI_CAMERA, .time_us = 100000 };
    sky_panel_publish(&g_sky_shared.panel, &p);
    g_sky_camera.status = SKY_CAMERA_FRAME_READY;
    g_sky_camera.t_capture_us = 100000;
    g_sky_camera_pixels[0][0] = 255;
    g_sky_camera_pixels[0][15039] = 128;
    sky_display_poll(100000);
    memset(g_sky_camera_pixels[0], 0, 15040);
    refresh(100000);
    CHECK(lines == 240 && pixels == 76800 && screen[60][66] == 65535 &&
          screen[139][253] == 0x8410 && screen[60][67] == 0, "frozen grayscale frame in center");
    pixels = 0;
    refresh(180000);
    CHECK(pixels == 15040 && !screen[60][66], "only image when labels unchanged");
    refresh(260000);
    CHECK(screen[60][66] != 0, "stale image cleared");
    p.page = UI_MENU; p.generation++; p.time_us = 350000;
    sky_panel_publish(&g_sky_shared.panel, &p);
    refresh(350000);
    CHECK(screen[40][0] != screen[80][0], "highlight active entry");
    p.page = UI_SENSORS; p.time_us = 450000;
    sky_panel_publish(&g_sky_shared.panel, &p);
    refresh(450000);
    sky_panel_stamp_t ack;
    CHECK(sky_panel_ack_read(&g_sky_shared.panel_ack, &ack) && ack.time_us == 450000, "display acknowledgement");
    refresh(800000);
    CHECK(sky_panel_ack_read(&g_sky_shared.panel_ack, &ack) && !ack.generation, "CPU0 timeout");
    fail_bus = 1;
    p.page = UI_DRIVE; p.time_us = 900000;
    sky_panel_publish(&g_sky_shared.panel, &p);
    sky_display_poll(900000);
    CHECK(g_sky_lcd_errors && sky_panel_ack_read(&g_sky_shared.panel_ack, &ack) &&
          !ack.generation, "transfer failure cannot acknowledge drive");
    return sky_test_result();
}
