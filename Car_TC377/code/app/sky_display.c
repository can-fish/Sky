#include "code/bsp/sky_st7789.h"
#include "code/bsp/sky_mt9v03x.h"
#include "code/bsp/sky_dl1b.h"
#include "code/common/sky_shared.h"
#include "code/app/sky_app.h"
#include "code/actuator/sky_bldc_feedback.h"
#include <string.h>

#define ROWS 12u
#define COLS 32u
#define WHITE 0xe75fu
#define TEAL 0x2f38u
#define AMBER 0xfd88u
#define DARK 0x0863u
#define STRIPE 0x1187u
#define NAME(a,n) ((unsigned)(n) < sizeof(a)/sizeof((a)[0]) ? (a)[n] : "?")

/* 20 x 20 CJK and 10 x 20 Latin characters share a half-width grid. */
#include "code/app/sky_lcd_font.inc"

static uint16_t glyph(uint16_t cp)
{
    unsigned lo = 0, hi = sizeof(lcd_codes) / sizeof(lcd_codes[0]);
    while (lo < hi)
    {
        unsigned mid = (lo + hi) / 2u;
        if (lcd_codes[mid] == cp) { return (uint16_t)(mid + 1u); }
        if (lcd_codes[mid] < cp) { lo = mid + 1u; }
        else { hi = mid; }
    }
    return 0u;
}

typedef struct { uint16_t text[COLS]; uint16_t fg, bg; } row_t;
volatile uint32_t g_sky_lcd_frames, g_sky_lcd_errors;
#if defined(__TASKING__)
#pragma section farbss "bss_cpu1"
#endif
static row_t rows[ROWS], old[ROWS];
static uint16_t pixels[SKY_LCD_WIDTH];
static uint8_t preview[SKY_CAMERA_HEIGHT][SKY_CAMERA_WIDTH];
#if defined(__TASKING__)
#pragma section farbss restore
#endif
static sky_panel_data_t panel;
static uint32_t started;
static unsigned line;
static uint8_t drawing, live, was_live;

static void label(unsigned r, unsigned col, const char *s)
{
    const uint8_t *p = (const uint8_t *)s;
    while (*p && col < COLS)
    {
        uint16_t cp = *p++;
        if (cp == ' ') { ++col; continue; }
        /* Firmware strings contain printable ASCII and three-byte UTF-8 Hanzi. */
        if ((cp & 0xf0u) == 0xe0u && (p[0] & 0xc0u) == 0x80u && (p[1] & 0xc0u) == 0x80u)
        {
            cp = (uint16_t)(((cp & 15u) << 12) | ((p[0] & 63u) << 6) | (p[1] & 63u));
            p += 2;
        }
        if (cp >= 128u && col + 1u >= COLS) { break; }
        uint16_t id = glyph(cp);
        rows[r].text[col] = id ? id : glyph('?');
        col += cp < 128u ? 1u : 2u;
    }
}

static void value(unsigned r, unsigned col, int32_t n, uint8_t valid)
{
    if (!valid) { label(r, col, "--"); return; }
    char digits[12];
    unsigned i = sizeof(digits);
    digits[--i] = 0;
    uint32_t v = n < 0 ? 0u - (uint32_t)n : (uint32_t)n;
    do { digits[--i] = '0' + v % 10; v /= 10; } while (v);
    if (n < 0) { digits[--i] = '-'; }
    label(r, col, digits + i);
}

static void tof(unsigned r, uint32_t now)
{
    label(r, 0, "DL1B");
#if SKY_DL1B_ENABLED
    static const char *const state[] = {"等待","正常","总线异常","型号错误","启动","超时","超量程"};
    const sky_dl1b_sample_t *s = &panel.tof;
    uint8_t stale = (s->status == DL1B_OK || s->status == DL1B_RANGE) &&
                    now - s->front.t_capture_us > SKY_DL1B_MAX_AGE_US;
    label(r, 8, stale ? "过期" : NAME(state, s->status));
    value(r, 17, s->front.distance_mm, s->status == DL1B_OK && s->front.valid && !stale);
    label(r, 23, "毫米");
#else
    (void)now;
    label(r, 8, "关闭");
#endif
}

static void trial_page(void)
{
    static const char *const modes[] = {"只看视觉","仅转向","限时循迹","单个项目",
        "锥桶穿绕","地面绕行","大桶掉头","无翼全程"};
    static const char *const reason[] = {"就绪","仅观察","检查限值","待标定",
        "检查姿态","无视觉数据","等待通路","等待停车","按键停车","通信中断","时间到",
        "转速超限","项目超时","穿桶超时","掉头超时","场景不符","间隙异常",
        "减速过晚","完成","故障"};
    static const char *const phases[] = {"等待","巡航","接近入口","越野通过","锥桶穿绕",
        "前往绕行区","地面绕行","前往大桶","大桶掉头","前往终点","完成","已停车"};
    const sky_trial_config_t *c = &panel.trial;
    if (panel.page == UI_AUTO_SETUP)
    {
        label(2, 3, "项目"); label(2, 13, NAME(modes, c->mode));
        label(4, 3, "转速上限"); value(4, 13, c->max_rpm, 1); label(4, 19, "RPM");
        label(6, 3, "运行时限"); value(6, 13, c->seconds, 1); label(6, 19, "秒");
        if (panel.app == SKY_APP_STANDBY && panel.field < 3u)
        {
            unsigned r = 2u + 2u * panel.field;
            label(r, 1, ">"); rows[r].fg = DARK; rows[r].bg = TEAL;
            label(8, 1, "S2 增加      S3 减少");
            label(9, 1, "S4 切换      S5 返回");
        }
        else { label(9, 1, "已锁定       S5 返回"); }
        label(11, 1, "动力已锁定");
        return;
    }
    uint8_t running = panel.app == SKY_APP_RUN;
    label(1, 0, "项目"); label(1, 10, NAME(modes, c->mode));
    label(2, 0, "转速上限"); value(2, 10, c->max_rpm, 1);
    label(2, 16, "时限"); value(2, 22, c->seconds, 1); label(2, 26, "秒");
    label(3, 0, "实测转速"); value(3, 10, panel.rpm, panel.fb == SKY_FB_OK);
    label(3, 16, "剩余"); value(3, 22, panel.left_s, running); label(3, 26, "秒");
    label(4, 0, "转向脉宽"); value(4, 10, panel.pulse, panel.servo); label(4, 16, "微秒");
    label(5, 0, "视觉"); label(5, 8, panel.vision_ok ? "正常" : "丢失");
    label(5, 14, "IMU"); label(5, 19, panel.attitude ? "正常" : "等待");
    label(6, 0, "阶段"); label(6, 10, NAME(phases, panel.phase));
    label(7, 0, panel.leg ? "返程" : "去程");
    label(7, 8, "完成"); value(7, 13, panel.completed, 1);
    label(7, 17, "穿隙"); value(7, 22, panel.passed, 1);
    if (panel.fault) { label(8, 0, "故障"); value(8, 10, panel.fault, 1); }
    if (panel.result)
    {
        label(9, 0, "原因"); label(9, 8, NAME(reason, panel.result)); rows[9].fg = AMBER;
    }
    if (running) { label(11, 0, "任意键停车"); }
    else if (panel.app == SKY_APP_FAULT || panel.app == SKY_APP_FINISHED)
    {
        label(11, 0, "S2 确认       S5 菜单");
    }
    else
    {
        label(10, 0, NAME(reason, panel.block));
        label(11, 0, panel.block ? "已锁定        S5 菜单" : "S2 启动       S5 菜单");
    }
    if (c->mode <= TRIAL_STEER) { label(10, 16, "电机关闭"); }
}

static void compose(uint32_t now)
{
    static const char *const app[] = {"启动","自检","待机","运行","完成","故障"};
    static const char *const imu[] = {"关闭","启动","等待","正常","过期","型号错误","配置错","通信错"};
    static const char *const cal[] = {"等待","自动","校准中","完成","拒绝"};
    static const char *const gps[] = {"关闭","等待","未定位","正常","过期","异常","通信错"};
    static const char *const fb[] = {"关闭","等待","同步","正常","过期","异常","中断"};
    static const char *const camera[] = {"关闭","总线忙","无应答","已识别","型号错误","配置错","无图像","坏帧","实时"};
    static const char *const titles[] = {"主菜单","相机预览","传感器状态","定时设置","定时试车",
                                        "视觉","自主设置","自主试车"};
    static const char *const timer[] = {"就绪","剩余","时间到","按键停车","通信中断","超速停车","请检查"};
    for (unsigned r = 0; r < ROWS; ++r)
    {
        memset(rows[r].text, 0, sizeof(rows[r].text));
        rows[r].fg = r == 0 || r == 11 ? TEAL : WHITE;
        rows[r].bg = r == 0 || r == 11 ? STRIPE : DARK;
    }
    was_live = live;
    live = 0;
    if (!sky_panel_read(&g_sky_shared.panel, &panel) || now - panel.time_us > 300000u)
    {
        label(0, 0, "显示数据超时");
        panel.generation = 0;
        return;
    }
    sky_camera_diagnostics_t cam = { .status = SKY_CAMERA_OFF };
#if SKY_CAMERA_MODE
    cam = g_sky_camera;
#endif
    const char *cam_name = NAME(camera, cam.status);
#if SKY_CAMERA_MODE == 2
    if (cam.status == SKY_CAMERA_FRAME_READY)
    {
        if (now - cam.t_capture_us > 150000u) { cam_name = "过期"; }
        else if (panel.page == UI_CAMERA || panel.page == UI_DRIVE || panel.page == UI_VISION)
        {
            /* CPU1 only: DMA targets the other slot. Freeze pixels across line updates. */
            memcpy(preview, g_sky_camera_pixels[cam.latest_slot], sizeof(preview));
            live = 1;
        }
    }
#endif
    label(0, 0, "凌空 / ");
    label(0, 8, NAME(titles, panel.page));
    label(0, 26, NAME(app, panel.app));
    if (panel.fault) { rows[0].fg = AMBER; }
    if (panel.page == UI_MENU)
    {
        for (unsigned i = 0; i < UI_AUTO_TEST; ++i)
        {
            unsigned r = 1 + i;
            label(r, 4, titles[i+1]);
            if (panel.selected == i)
            {
                label(r, 1, ">");
                rows[r].fg = DARK;
                rows[r].bg = TEAL;
            }
        }
        label(9, 1, "S2 上移      S3 下移");
        label(10, 1, "S4 进入      S5 相机");
        label(11, 1, "动力已锁定");
    }
    else if (panel.page == UI_AUTO_SETUP || panel.page == UI_AUTO_TEST) { trial_page(); }
    else if (panel.page == UI_SETUP)
    {
        label(1, 1, panel.ground ? "自主模式已锁定" : "电机定时试车");
        label(3, 3, "电机"); value(3, 12, panel.timed.rpm, 1); label(3, 18, "RPM");
        label(5, 3, "时长"); value(5, 12, panel.timed.ms, 1); label(5, 18, "毫秒");
        if (!panel.ground && panel.app == SKY_APP_STANDBY)
        {
            unsigned r = panel.field ? 5 : 3;
            label(r, 1, ">"); rows[r].fg = DARK; rows[r].bg = TEAL;
            label(8, 1, "S2 增加      S3 减少");
            label(9, 1, "S4 切换      S5 返回");
        }
        else { label(9, 1, "已锁定       S5 返回"); }
        label(11, 1, "动力已锁定");
    }
    else if (panel.page == UI_SENSORS)
    {
        label(1, 0, "相机"); label(1, 8, cam_name);
        label(2, 0, "IMU"); label(2, 8, NAME(imu, panel.imu));
        label(2, 18, "校准"); label(2, 24, NAME(cal, panel.cal));
        label(3, 0, "横滚"); value(3, 6, panel.roll/100, panel.attitude);
        label(3, 12, "俯仰"); value(3, 19, panel.pitch/100, panel.attitude);
        label(4, 0, "航向"); value(4, 6, panel.yaw/100, panel.attitude); label(4, 12, "度");
        label(5, 0, "GPS"); label(5, 8, NAME(gps, panel.gps)); label(5, 16, "卫星");
        value(5, 21, panel.sats, panel.sats != 255);
        label(6, 0, "地速"); value(6, 8, panel.speed_mm_s, panel.speed_valid); label(6, 18, "毫米/秒");
        tof(7, now);
        label(8, 0, "电机"); label(8, 8, NAME(fb, panel.fb));
        value(8, 17, panel.rpm, panel.fb == SKY_FB_OK); label(8, 25, "RPM");
        label(9, 0, "转向"); value(9, 8, panel.pulse, panel.servo); label(9, 14, "微秒");
        label(10, 0, "故障"); value(10, 8, panel.fault, 1);
        label(11, 0, "S4 姿态校准   S5 菜单");
    }
    else
    {
        label(1, 0, "相机"); label(1, 5, cam_name);
        label(1, 16, "188 X 80");
        if (!live) { label(4, 10, "暂无实时图像"); rows[4].fg = AMBER; }
        tof(7, now);
        if (panel.page == UI_VISION)
        {
            static const char *const views[] = {"通路","接近入口","越野通过","锥桶穿绕","出区",
                "地面绕行","绕行出口","大桶","返程","终点"};
            label(2, 0, panel.vision_ok ? NAME(views, panel.view) : "暂无识别结果");
            label(2, 19, "质量"); value(2, 25, panel.quality, panel.vision_ok);
            label(8, 0, "前向"); value(8, 6, panel.path_x, panel.vision_ok);
            label(8, 13, "横向"); value(8, 19, panel.path_y, panel.vision_ok);
            label(9, 0, "帧号"); value(9, 8, cam.seq, 1);
            label(11, 0, "电机关闭      S5 菜单");
        }
        else if (panel.page == UI_CAMERA)
        {
            label(2, 0, "像素"); value(2, 8, cam.pixel_count, 1);
            label(8, 0, "帧号"); value(8, 8, cam.seq, 1);
            label(9, 0, "丢帧"); value(9, 8, cam.dropped, 1);
            label(11, 0, "S2/S3 传感器    S5 菜单");
        }
        else
        {
            if (panel.ground || panel.fault)
            {
                label(2, 0, panel.ground ? "无翼行驶" : "定时");
                label(2, 13, "故障"); value(2, 20, panel.fault, 1);
            }
            else
            {
                label(2, 0, NAME(timer, panel.timer));
                value(2, 12, panel.timer == TIMER_RUN ? panel.remaining_ms : panel.timed.ms, 1);
                label(2, 18, "毫秒");
            }
            label(8, 0, "目标"); value(8, 7, panel.target, 1);
            label(8, 13, "实测"); value(8, 18, panel.rpm, panel.fb == SKY_FB_OK); label(8, 26, "RPM");
            label(9, 0, "转向"); value(9, 7, panel.pulse, panel.servo); label(9, 13, "微秒");
            if (!panel.ground) { label(10, 0, "待机 S3 左转  S4 右转"); }
            label(11, 0, panel.ground ? "请用自主试车   S5 菜单" :
                  panel.app == SKY_APP_RUN ? "任意键停车" :
                  panel.app == SKY_APP_FAULT || panel.app == SKY_APP_FINISHED ?
                  "S2 确认       S5 菜单" : "S2 启动       S5 菜单");
            rows[11].fg = AMBER;
        }
    }
}

static uint16_t blend(uint16_t a, uint16_t b)
{
    /* RGB565, two thirds background and one third foreground. */
    unsigned red = ((a >> 11) * 2u + (b >> 11)) / 3u;
    unsigned green = (((a >> 5) & 63u) * 2u + ((b >> 5) & 63u)) / 3u;
    unsigned blue = ((a & 31u) * 2u + (b & 31u)) / 3u;
    return (uint16_t)((red << 11) | (green << 5) | blue);
}

static void render_text(const row_t *r, unsigned y)
{
    uint16_t palette[4] = { r->bg, blend(r->bg, r->fg), blend(r->fg, r->bg), r->fg };
    for (unsigned i = 0; i < SKY_LCD_WIDTH; ++i) { pixels[i] = r->bg; }
    for (unsigned i = 0; i < COLS; ++i)
    {
        if (!r->text[i]) { continue; }
        unsigned index = r->text[i] - 1u;
        const uint8_t *g = &lcd_alpha[index][y * 5u];
        unsigned width = lcd_codes[index] < 128u ? 10u : 20u;
        for (unsigned k = 0; k < width; ++k)
        {
            pixels[10u * i + k] = palette[(g[k / 4u] >> ((k % 4u) * 2u)) & 3u];
        }
    }
}

uint8_t sky_display_poll(uint32_t now)
{
    if (!drawing)
    {
        if (g_sky_lcd_frames && now - started < 66667u) { return 0; }
        started = now;
        compose(now);
        line = 0;
        drawing = 1;
    }
    while (line < SKY_LCD_HEIGHT)
    {
        unsigned r = line/20u;
        uint8_t image = r >= 3u && r < 7u;
        if (!(image && (live || was_live)) && !memcmp(&rows[r], &old[r], sizeof(row_t)))
        {
            line += 20u;
            continue;
        }
        unsigned x0 = 0, width = SKY_LCD_WIDTH;
        if (image && live)
        {
            if (was_live) { x0 = 66; width = SKY_CAMERA_WIDTH; }
            else { for (unsigned x = 0; x < width; ++x) { pixels[x] = DARK; } }
            for (unsigned x = 0; x < SKY_CAMERA_WIDTH; ++x)
            {
                uint16_t g = preview[line - 60u][x];
                pixels[66u + x] = ((g >> 3) << 11) | ((g >> 2) << 5) | (g >> 3);
            }
        }
        else { render_text(&rows[r], line % 20u); }
        if (!sky_lcd_line((uint16_t)x0, (uint16_t)line, &pixels[x0], width))
        {
            ++g_sky_lcd_errors;
            return 1;
        }
        if (++line % 20u == 0) { old[r] = rows[r]; }
        return 1;
    }
    ++g_sky_lcd_frames;
    drawing = 0;
    sky_panel_stamp_t ack = { .generation = panel.generation, .time_us = panel.time_us,
                              .timed = panel.timed, .trial = panel.trial, .page = panel.page };
    ack.trial_ready = panel.app == SKY_APP_STANDBY && panel.block == TRIAL_READY;
    sky_panel_ack_publish(&g_sky_shared.panel_ack, &ack);
    return 1;
}
