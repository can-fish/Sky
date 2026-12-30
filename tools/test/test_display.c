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
static uint32_t clock_us;
uint32_t sky_camera_clock_us(void) { return clock_us++; }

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

static void check_speed(unsigned row, const char *speed)
{
    unsigned start = 27u - (unsigned)strlen(speed);
    for (unsigned i = 0; speed[i]; ++i) { check_glyph((start + i) * 10u, row * 20u, speed[i]); }
    for (unsigned i = 0; i < 4; ++i) { check_glyph(280u + i * 10u, row * 20u, "km/h"[i]); }
}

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
    p.timed = (sky_timed_config_t){10000u, 60000u, 30u, 40u, 5000u};
    sky_panel_post(&p);
    refresh(p.time_us);
    static const char *const limits[] = { "10000", "60000", "30", "40", "5000" };
    for (unsigned field = 0; field < 5; ++field)
    {
        p.field = field;
        p.time_us += 70000u;
        sky_panel_post(&p);
        refresh(p.time_us);
        check_glyph(160, 40, '0');
        check_glyph(180, 40, 'R');
        check_speed(2, "33.31");
        check_glyph(160, 60, '0');
        check_hanzi(180, 60, 0x6bebu); /* 毫 */
        check_hanzi(160, 140, 0x4e0au); /* 上 */
        for (unsigned i = 0; limits[field][i]; ++i)
        {
            check_glyph(210 + i * 10, 140, limits[field][i]);
        }
        check_hanzi(210, 160, 0x957fu); /* 长 */
        for (unsigned row = 0; row < 5; ++row)
        {
            CHECK((screen[40 + 20 * row][0] != screen[140][0]) == (field == row),
                  "only the selected timed parameter is highlighted");
        }
        sky_panel_stamp_t setup_ack;
        CHECK(sky_panel_get_confirmation(&setup_ack) &&
              sky_timed_equal(setup_ack.timed, p.timed), "display acknowledges all settings");
    }
    p.timed.rpm = 5000u;
    p.time_us += 70000u;
    sky_panel_post(&p);
    refresh(p.time_us);
    check_speed(2, "16.66");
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
    p.page = UI_AUTO_TEST; p.time_us = g_sky_camera.t_capture_us = 800000;
    p.block = TRIAL_CAL; p.attitude = 1;
    sky_panel_post(&p);
    refresh(p.time_us);
    check_glyph(220, 80, 'I');
    check_hanzi(260, 80, 0x6b63u); /* IMU 正常 */
    check_hanzi(50, 100, 0x5b9eu); /* 相机 实时 */
    check_hanzi(140, 100, 0x5730u); /* 地面识别 */
    check_hanzi(240, 100, 0x65e0u); /* 无数据 */
    check_hanzi(280, 100, 0x636eu);
    CHECK(sky_panel_get_confirmation(&ack) && ack.page == UI_AUTO_TEST &&
          sky_trial_equal(ack.trial, p.trial) && !ack.trial_ready, "locked screen echoes exact trial");
    p.time_us = 880000; p.block = TRIAL_VISION; p.vision_issue = TRIAL_OBS_INVALID;
    sky_panel_post(&p);
    refresh(p.time_us);
    check_hanzi(260, 100, 0x6548u); /* 无效 */
    CHECK(sky_panel_get_confirmation(&ack) && !ack.trial_ready, "live image alone cannot authorize");
    p.time_us = 960000; p.vision_issue = TRIAL_OBS_EXPIRED;
    g_sky_camera.status = SKY_CAMERA_UNSUPPORTED;
    sky_panel_post(&p);
    refresh(p.time_us);
    check_hanzi(110, 100, 0x8befu); /* 型号错误 */
    check_hanzi(240, 100, 0x8fc7u); /* 过期 */
    p.time_us = 1040000; p.block = TRIAL_READY; p.vision_ok = 1; p.vision_issue = TRIAL_OBS_NONE;
    g_sky_camera.status = SKY_CAMERA_FRAME_READY;
    g_sky_camera.t_capture_us = p.time_us;
    sky_panel_post(&p);
    refresh(p.time_us);
    check_hanzi(240, 100, 0x6b63u); /* 正常 */
    CHECK(sky_panel_get_confirmation(&ack) && ack.trial_ready, "ready drawn");
    refresh(1360000);
    CHECK(sky_panel_get_confirmation(&ack) && !ack.generation, "CPU0 timeout");
    p.page = UI_CAMERA; p.vision_ok = 0;
    p.time_us = g_sky_camera.t_capture_us = 1440000;
    p.tune.replay = 0;
    p.tof = absent;
    g_sky_camera_pixels[0][0] = 255;
    sky_panel_post(&p);
    refresh(p.time_us);
    CHECK(screen[60][66] == 65535 && sky_panel_get_confirmation(&ack) &&
          ack.generation == p.generation && ack.page == UI_CAMERA, "camera recovers without DL1B");
    check_hanzi(80, 140, 0x603b);
    refresh(1760000);
    CHECK(sky_panel_get_confirmation(&ack) && !ack.generation, "stale camera page revokes acknowledgement");
    p.page = UI_DRIVE; p.time_us = 1840000;
    p.app = SKY_APP_RUN; p.timer = TIMER_RUN; p.target = p.timed.rpm;
    p.timed_decel = 1;
    p.rpm = 3000u; p.fb = SKY_FB_OK; p.servo = 1; p.pulse = 1500u;
    sky_panel_post(&p);
    refresh(p.time_us);
    check_speed(8, "16.66");
    check_speed(9, "9.99");
    check_hanzi(0, 40, 0x51cfu); /* 减 */
    check_hanzi(20, 40, 0x901fu); /* 速 */
    p.timed_decel = 0;
    check_glyph(210, 20, '1');
    p.time_us += 70000u; p.fb = SKY_FB_STALE;
    sky_panel_post(&p);
    refresh(p.time_us);
    check_speed(8, "16.66");
    check_speed(9, "--");
    p.time_us += 70000u;
    p.app = SKY_APP_FAULT; p.fault = SKY_FAULT_FB_LOST;
    p.fault_loss = SKY_LOSS_STATUS; p.fault_driver_diag = DD_ACTIVE;
    p.driver_diag = DD_TIMEOUT; p.fault_rpm = 513; p.fault_pm = 81;
    sky_panel_post(&p);
    refresh(p.time_us);
    check_hanzi(90, 140, 0x4fe1u); /* 信 */
    check_speed(8, "1.71");
    check_hanzi(140, 180, 0x5f53u); /* 当 */
    check_hanzi(230, 180, 0x5df2u); /* 已 */
    p.page=UI_MAP; p.time_us=2050000;
    p.map.live=1; p.map.count=1; p.map.car.east=5000;
    sky_panel_post(&p);
    refresh(p.time_us);
    CHECK(screen[100][150]==0xfd88 && screen[100][80]==0x2f38,"map car east of first point");
    p.map.live=0; p.time_us=2120000;
    sky_panel_post(&p);
    refresh(p.time_us);
    CHECK(screen[100][150]!=0xfd88,"lost position erases map marker");
    /* Time a real threshold scan across STM wrap. A redraw of this frame
     * and a retained preview of a rejected frame cannot count as new scans. */
    p.page=UI_CAMERA;
    p.app=SKY_APP_STANDBY;
    p.time_us=g_sky_camera.t_capture_us=clock_us=UINT32_MAX;
    g_sky_camera.status=SKY_CAMERA_FRAME_READY;
    g_sky_camera.seq=100u;
    p.tune.model[0]=1; p.tune.model[1]=0; p.tune.model[2]=128;
    p.tune.model[3]=6; p.tune.model[4]=80; p.tune.model[5]=25;
    p.tune.model[6]=165; p.tune.model[7]=115;
    sky_panel_post(&p);
    refresh(p.time_us);
    refresh(70000);
    CHECK(g_sky_preview_stats.scans==1 && g_sky_preview_stats.scan_work_us==1 &&
          g_sky_preview_stats.scan_age_us==1, "unique live scan across wrap");
    g_sky_camera.status=SKY_CAMERA_BAD_FRAME;
    g_sky_camera.seq=101u;
    refresh(140000);
    CHECK(g_sky_preview_stats.held>=2 && g_sky_preview_stats.scans==1,"ignore held preview");
    p.time_us=g_sky_camera.t_capture_us=clock_us=220000;
    g_sky_camera.status=SKY_CAMERA_FRAME_READY;
    p.tune.model[1]=2;
    sky_panel_post(&p);
    sky_display_poll(p.time_us);
    CHECK(g_sky_preview_stats.scans==1,"partial window scan not published");
    clock_us+=1000;
    ++g_sky_camera.seq;
    g_sky_camera.t_capture_us=clock_us;
    for (unsigned i=0;i<900;i++) { sky_display_poll(clock_us); }
    CHECK(g_sky_preview_stats.scans==2 && g_sky_preview_stats.scan_seq==101 &&
          g_sky_preview_stats.max_elapsed_us>g_sky_preview_stats.max_work_us+1000 &&
          g_sky_preview_stats.max_age_us==g_sky_preview_stats.max_elapsed_us,
          "window scan keeps original timestamp and separates waits");
    p.tune.model[1]=0;
    p.tune.replay=g_sky_images.posted=1;
    p.time_us=300000;
    sky_panel_post(&p);
    refresh(p.time_us);
    CHECK(g_sky_images.displayed==1 && g_sky_preview_stats.scans==2,"exclude replay scans");
    p.tune.replay=0;
    p.tune.model[0]=0;
    refresh(2460000);
    fail_bus = 1;
    p.app = SKY_APP_STANDBY; p.fault = SKY_FAULT_NONE;
    p.page = UI_DRIVE; p.time_us = 2560000;
    sky_panel_post(&p);
    sky_display_poll(p.time_us);
    CHECK(g_sky_lcd_errors && sky_panel_get_confirmation(&ack) &&
          !ack.generation, "transfer failure cannot acknowledge drive");
    return sky_test_result();
}
