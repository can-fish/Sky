#include "sky_test.h"
#include "code/app/sky_app.h"
#include "code/app/sky_lcd_font.inc"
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

static void check_hanzi(unsigned x0, unsigned y0, uint16_t code)
{
    unsigned count = sizeof(lcd_codes)/sizeof(lcd_codes[0]);
    unsigned i = 0;
    while (i < count && lcd_codes[i] != code) { ++i; }
    if (i == count) { CHECK(0, "missing Chinese glyph"); return; }
    unsigned matches = 0;
    for (unsigned y = 0; y < 20; ++y)
    {
        for (unsigned x = 0; x < 20; ++x)
        {
            unsigned ink = (lcd_alpha[i][y * 5u + x / 4u] >> (2u * (x % 4u))) & 3u;
            matches += (screen[y0+y][x0+x] != screen[y0][319]) == (ink != 0);
        }
    }
    CHECK(matches == 400u, "UTF-8 label maps to the expected full-width Chinese glyph");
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
    check_hanzi(80, 0, 0x4e3bu); /* 主 */
    CHECK(screen[20][0] != screen[60][0], "highlight active entry");
    p.page = UI_SETUP; p.time_us = 420000; p.app = SKY_APP_STANDBY;
    p.timed = (sky_timed_config_t)SKY_TIMED_DEFAULT;
    sky_panel_publish(&g_sky_shared.panel, &p);
    refresh(420000);
    CHECK(screen[60][0] != screen[100][0], "setup highlights motor RPM");
    p.field = 1; p.time_us = 490000;
    sky_panel_publish(&g_sky_shared.panel, &p);
    refresh(490000);
    CHECK(screen[100][0] != screen[60][0] && screen[60][0] == screen[40][0], "setup highlights time");
    p.page = UI_SENSORS; p.time_us = 560000;
    sky_panel_publish(&g_sky_shared.panel, &p);
    refresh(560000);
    sky_panel_stamp_t ack;
    CHECK(sky_panel_ack_read(&g_sky_shared.panel_ack, &ack) && ack.time_us == 560000, "display acknowledgement");
    p.page = UI_VISION; p.time_us = g_sky_camera.t_capture_us = 640000;
    g_sky_camera_pixels[0][0] = 255;
    sky_panel_publish(&g_sky_shared.panel, &p);
    refresh(p.time_us);
    CHECK(screen[60][66] == 65535, "read-only vision page keeps camera preview");
    p.page = UI_AUTO_SETUP; p.time_us = 720000;
    p.trial = (sky_trial_config_t)SKY_TRIAL_DEFAULT;
    p.trial.mode = TRIAL_CONES;
    p.field = 2;
    sky_panel_publish(&g_sky_shared.panel, &p);
    refresh(p.time_us);
    CHECK(screen[120][0] != screen[80][0] && screen[60][66] != 65535, "highlight time, remove preview");
    check_hanzi(130, 40, 0x9525u); /* 锥 */
    check_hanzi(150, 40, 0x6876u); /* 桶 */
    p.page = UI_AUTO_TEST; p.time_us = 800000; p.block = TRIAL_CAL;
    sky_panel_publish(&g_sky_shared.panel, &p);
    refresh(p.time_us);
    CHECK(sky_panel_ack_read(&g_sky_shared.panel_ack, &ack) && ack.page == UI_AUTO_TEST &&
          sky_trial_equal(ack.trial, p.trial) && !ack.trial_ready, "locked screen echoes exact trial");
    p.time_us = 880000; p.block = TRIAL_READY;
    sky_panel_publish(&g_sky_shared.panel, &p);
    refresh(p.time_us);
    CHECK(sky_panel_ack_read(&g_sky_shared.panel_ack, &ack) && ack.trial_ready, "ready drawn");
    refresh(1200000);
    CHECK(sky_panel_ack_read(&g_sky_shared.panel_ack, &ack) && !ack.generation, "CPU0 timeout");
    fail_bus = 1;
    p.page = UI_DRIVE; p.time_us = 1280000;
    sky_panel_publish(&g_sky_shared.panel, &p);
    sky_display_poll(p.time_us);
    CHECK(g_sky_lcd_errors && sky_panel_ack_read(&g_sky_shared.panel_ack, &ack) &&
          !ack.generation, "transfer failure cannot acknowledge drive");
    return sky_test_result();
}
