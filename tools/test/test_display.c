#include "sky_test.h"
#include "code/app/sky_app.h"
#include "code/safety/sky_gate.h"
#include "../../Common/protocol/sky_driver_diag.h"
#include "code/app/sky_lcd_font.inc"
#include "code/common/sky_shared.h"
#include "code/bsp/sky_dl1b.h"
#include "code/bsp/sky_mt9v03x.h"
#include "code/bsp/sky_st7789.h"
#include <string.h>

volatile sky_camera_diagnostics_t g_sky_camera;
uint8_t g_sky_camera_pixels[2][SKY_CAMERA_WIDTH * SKY_CAMERA_HEIGHT + 1u];
static uint16_t screen[240][320];
static unsigned lines, pixels;
static int fail_bus;
static int defer_once;

uint8_t sky_lcd_line(uint16_t x, uint16_t y, const uint16_t *data, unsigned n, uint8_t mode)
{
    (void)mode;
    if (fail_bus) { return 0; }
    if (defer_once) { defer_once=0; return SKY_LCD_DEFER; }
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

static void check_glyph(unsigned x0, unsigned y0, uint16_t code)
{
    unsigned count = sizeof(lcd_codes)/sizeof(lcd_codes[0]);
    unsigned i = 0;
    while (i < count && lcd_codes[i] != code) { ++i; }
    if (i == count) { CHECK(0, "missing LCD glyph"); return; }
    unsigned width = code < 128u ? 10u : 20u;
    unsigned matches = 0;
    for (unsigned y = 0; y < 20; ++y)
    {
        for (unsigned x = 0; x < width; ++x)
        {
            unsigned ink = (lcd_alpha[i][y * 5u + x / 4u] >> (2u * (x % 4u))) & 3u;
            matches += (screen[y0+y][x0+x] != screen[y0][319]) == (ink != 0);
        }
    }
    CHECK(matches == 20u * width, "LCD label maps to the expected glyph");
}

#define check_hanzi check_glyph

int main(void)
{
    puts("== ST7789 simulated panel / CPU1 ==");
    sky_panel_data_t p = { .generation = 1, .page = UI_CAMERA, .time_us = 100000 };
    sky_dl1b_sample_t absent = { .status = DL1B_BUS };
    sky_front_post(&absent);
    CHECK(sky_front_get(&p.tof), "CPU2 reads missing sensor status");
    sky_panel_post(&p);
    g_sky_camera.status = SKY_CAMERA_FRAME_READY;
    g_sky_camera.t_capture_us = 100000;
    g_sky_camera_pixels[0][0] = 255;
    g_sky_camera_pixels[0][15039] = 128;
    sky_display_poll(100000);
    memset(g_sky_camera_pixels[0], 0, 15040);
    refresh(100000);
    CHECK(g_sky_preview_stats.live==1 && g_sky_preview_stats.last_age_us==0 &&
          !g_sky_preview_stats.expired,"just-published frame stays live");
    check_hanzi(80, 140, 0x603b); /* 总 */
    CHECK(lines == 240 && pixels == 76800 && screen[60][66] == 65535 &&
          screen[139][253] == 0x8410 && screen[60][67] == 0, "frozen grayscale frame in center");
    pixels = 0;
    refresh(180000);
    CHECK(pixels == 15040 && !screen[60][66], "only image when labels unchanged");
    uint32_t prior=g_sky_lcd_frames;
    CHECK(!sky_display_poll_test(249000,SV_LCD_10HZ) &&
          !sky_display_poll_test(249000,SV_LCD_5HZ),"diagnostic refresh limits");
    g_sky_camera.seq=1;
    pixels=0;
    defer_once=1;
    sky_display_poll(249000);
    CHECK(!pixels && g_sky_lcd_frames==prior,"deferred line not confirmed");
    refresh(249000);
    CHECK(g_sky_lcd_frames==prior+1 && pixels==15040+20*20,"retry row and trim counter redraw");
    check_glyph(80,160,'1');
    g_sky_camera.status=SKY_CAMERA_BAD_FRAME;
    g_sky_camera.t_capture_us=170000;
    g_sky_camera_pixels[0][0]=255;
    refresh(320000);
    CHECK(screen[60][66]==65535 && g_sky_preview_stats.held==1 &&
          g_sky_preview_stats.last_age_us==150000,"hold complete frame at age limit");
    g_sky_camera.status=SKY_CAMERA_FRAME_READY;
    g_sky_camera.t_capture_us=239999;
    refresh(390000);
    CHECK(screen[60][66]!=65535 && g_sky_preview_stats.expired==1 &&
          g_sky_preview_stats.last_age_us==150001,"stale image cleared");
    p.page = UI_MENU; p.generation++; p.time_us = 460000;
    sky_panel_post(&p);
    refresh(p.time_us);
    check_hanzi(80, 0, 0x4e3bu); /* 主 */
    CHECK(screen[20][0] != screen[60][0], "highlight active entry");
    p.page = UI_SETUP; p.time_us = 530000; p.app = SKY_APP_STANDBY;
    p.timed = (sky_timed_config_t)SKY_TIMED_DEFAULT;
    sky_panel_post(&p);
    refresh(p.time_us);
    for (unsigned field = 0; field < 5; ++field)
    {
        p.field = field;
        p.time_us += 70000u;
        sky_panel_post(&p);
        refresh(p.time_us);
        for (unsigned row = 0; row < 5; ++row)
        {
            CHECK((screen[40 + 20 * row][0] != screen[140][0]) == (field == row),
                  "only the selected timed parameter is highlighted");
        }
        sky_panel_stamp_t setup_ack;
        CHECK(sky_panel_get_confirmation(&setup_ack) &&
              sky_timed_equal(setup_ack.timed, p.timed), "display acknowledges all settings");
    }
    p.page = UI_SENSORS; p.time_us = 560000;
#if SKY_DL1B_ENABLED
    p.tof = (sky_dl1b_sample_t){ .status = DL1B_TIMEOUT, .timeout_stage = DL1B_DUP,
        .polls = 39, .regs_ok = 1, .prev_frame = 7, .current_frame = 7, .frame_history = 2,
        .duplicate_count = 2, .ready_count = 41, .clear_state = DL1B_CLEAR_ASSERTED,
        .frame_interval_us = 80000u, .recovery = DL1B_REC_LIGHT };
#endif
    sky_panel_post(&p);
    refresh(560000);
#if SKY_DL1B_ENABLED
    check_glyph(140, 120, 'D'); /* DUP P39 remains visible. */
    check_glyph(220, 120, '3');
    check_glyph(300, 120, 'L');
    check_glyph(10, 140, '7');
    check_glyph(50, 140, '7');
    check_glyph(100, 140, '2');
    check_glyph(170, 140, '4');
    check_glyph(240, 140, '1');
    check_glyph(270, 140, '8');
#endif
    sky_panel_stamp_t ack;
    CHECK(sky_panel_get_confirmation(&ack) && ack.time_us == 560000, "display acknowledgement");
    p.page = UI_VISION; p.time_us = g_sky_camera.t_capture_us = 640000;
    g_sky_camera_pixels[0][0] = 255;
    sky_panel_post(&p);
    refresh(p.time_us);
    CHECK(screen[60][66] == 65535, "read-only vision page keeps camera preview");
    p.page = UI_AUTO_SETUP; p.time_us = 720000;
    p.trial = (sky_trial_config_t)SKY_TRIAL_DEFAULT;
    p.trial.mode = TRIAL_CONES;
    p.field = 2;
    sky_panel_post(&p);
    refresh(p.time_us);
    CHECK(screen[120][0] != screen[80][0] && screen[60][66] != 65535, "highlight time, remove preview");
    check_hanzi(130, 40, 0x9525u); /* 锥 */
    check_hanzi(150, 40, 0x6876u); /* 桶 */
    p.page = UI_AUTO_TEST; p.time_us = 800000; p.block = TRIAL_CAL;
    sky_panel_post(&p);
    refresh(p.time_us);
    CHECK(sky_panel_get_confirmation(&ack) && ack.page == UI_AUTO_TEST &&
          sky_trial_equal(ack.trial, p.trial) && !ack.trial_ready, "locked screen echoes exact trial");
    p.time_us = 880000; p.block = TRIAL_READY;
    sky_panel_post(&p);
    refresh(p.time_us);
    CHECK(sky_panel_get_confirmation(&ack) && ack.trial_ready, "ready drawn");
    refresh(1200000);
    CHECK(sky_panel_get_confirmation(&ack) && !ack.generation, "CPU0 timeout");
    p.page = UI_CAMERA;
    p.time_us = g_sky_camera.t_capture_us = 1280000;
    p.tune.replay = 0;
    p.tof = absent;
    g_sky_camera_pixels[0][0] = 255;
    sky_panel_post(&p);
    refresh(p.time_us);
    CHECK(screen[60][66] == 65535 && sky_panel_get_confirmation(&ack) &&
          ack.generation == p.generation && ack.page == UI_CAMERA, "camera recovers without DL1B");
    check_hanzi(80, 140, 0x603b);
    refresh(1600000);
    CHECK(sky_panel_get_confirmation(&ack) && !ack.generation, "stale camera page revokes acknowledgement");
    p.page = UI_DRIVE; p.time_us = 1680000;
    p.app = SKY_APP_FAULT; p.fault = SKY_FAULT_FB_LOST;
    p.fault_loss = SKY_LOSS_STATUS; p.fault_driver_diag = DD_ACTIVE;
    p.driver_diag = DD_TIMEOUT; p.fault_rpm = 513; p.fault_pm = 81;
    sky_panel_post(&p);
    refresh(p.time_us);
    check_hanzi(90, 140, 0x4fe1u); /* 信 */
    check_hanzi(140, 180, 0x5f53u); /* 当 */
    check_hanzi(230, 180, 0x5df2u); /* 已 */
    p.page=UI_MAP; p.time_us=1800000;
    p.map.live=1; p.map.count=1; p.map.car.east=5000;
    sky_panel_post(&p);
    refresh(p.time_us);
    CHECK(screen[100][150]==0xfd88 && screen[100][80]==0x2f38,"map car east of first point");
    p.map.live=0; p.time_us=1900000;
    sky_panel_post(&p);
    refresh(p.time_us);
    CHECK(screen[100][150]!=0xfd88,"lost position erases map marker");
    refresh(2250000);
    fail_bus = 1;
    p.app = SKY_APP_STANDBY; p.fault = SKY_FAULT_NONE;
    p.page = UI_DRIVE; p.time_us = 2330000;
    sky_panel_post(&p);
    sky_display_poll(p.time_us);
    CHECK(g_sky_lcd_errors && sky_panel_get_confirmation(&ack) &&
          !ack.generation, "transfer failure cannot acknowledge drive");
    return sky_test_result();
}
