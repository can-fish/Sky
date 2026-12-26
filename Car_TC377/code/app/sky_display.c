#include "code/bsp/sky_st7789.h"
#include "code/bsp/sky_mt9v03x.h"
#include "code/bsp/sky_dl1b.h"
#include "code/common/sky_shared.h"
#include "code/app/sky_app.h"
#include "code/actuator/sky_bldc_feedback.h"
#include <string.h>

#define ROWS 12u
#define COLS 26u
#define WHITE 0xe75fu
#define TEAL 0x2f38u
#define AMBER 0xfd88u
#define DARK 0x0863u
#define STRIPE 0x1187u
#define NAME(a,n) ((unsigned)(n) < sizeof(a)/sizeof((a)[0]) ? (a)[n] : "?")

/* 5 x 7 column glyphs, bit 0 at top. */
static const uint8_t font[][5] = {
    {62,81,73,69,62},{0,66,127,64,0},{98,81,73,73,70},{34,65,73,73,54},
    {24,20,18,127,16},{39,69,69,69,57},{62,73,73,73,50},{1,113,9,5,3},
    {54,73,73,73,54},{38,73,73,73,62},
    {126,9,9,9,126},{127,73,73,73,54},{62,65,65,65,34},{127,65,65,34,28},
    {127,73,73,73,65},{127,9,9,9,1},{62,65,73,73,122},{127,8,8,8,127},
    {0,65,127,65,0},{32,64,65,63,1},{127,8,20,34,65},{127,64,64,64,64},
    {127,2,12,2,127},{127,4,8,16,127},{62,65,65,65,62},{127,9,9,9,6},
    {62,65,81,33,94},{127,9,25,41,70},{38,73,73,73,50},{1,1,127,1,1},
    {63,64,64,64,63},{31,32,64,32,31},{63,64,56,64,63},{99,20,8,20,99},
    {3,4,120,4,3},{97,81,73,69,67},
    {8,8,8,8,8},{0,96,96,0,0},{65,34,20,8,0},{64,32,16,8,4},{2,1,81,9,6}
};

static unsigned glyph(char c)
{
    if (c >= '0' && c <= '9') { return c - '0'; }
    if (c >= 'A' && c <= 'Z') { return 10 + c - 'A'; }
    if (c == '-') { return 36; }
    if (c == '.') { return 37; }
    if (c == '>') { return 38; }
    return c == '/' ? 39 : 40;
}

typedef struct { char text[COLS]; uint16_t fg, bg; } row_t;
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
    while (*s && col < COLS) { rows[r].text[col++] = *s++; }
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
    static const char *const state[] = {"WAIT","OK","BUS","ID","BOOT","TIMEOUT","RANGE"};
    const sky_dl1b_sample_t *s = &panel.tof;
    uint8_t stale = (s->status == DL1B_OK || s->status == DL1B_RANGE) &&
                    now - s->front.t_capture_us > SKY_DL1B_MAX_AGE_US;
    label(r, 8, stale ? "STALE" : NAME(state, s->status));
    value(r, 17, s->front.distance_mm, s->status == DL1B_OK && s->front.valid && !stale);
    label(r, 23, "MM");
#else
    (void)now;
    label(r, 8, "OFF");
#endif
}

static void compose(uint32_t now)
{
    static const char *const app[] = {"BOOT","SELF TEST","STANDBY","RUN","FINISHED","FAULT"};
    static const char *const imu[] = {"OFF","BOOT","WAIT","OK","STALE","ID","CONFIG","IO"};
    static const char *const cal[] = {"WAIT","AUTO","BUSY","DONE","REJECT"};
    static const char *const gps[] = {"OFF","WAIT","NOFIX","OK","STALE","BAD","IO"};
    static const char *const fb[] = {"OFF","WAIT","SYNC","OK","STALE","BAD","GAP"};
    static const char *const camera[] = {"OFF","BUS BUSY","NO ACK","PROBED","BAD ID","CONFIG","NO FRAME","BAD FRAME","LIVE"};
    static const char *const titles[] = {"MENU","CAMERA","SENSORS","DRIVE TEST"};
    for (unsigned r = 0; r < ROWS; ++r)
    {
        memset(rows[r].text, ' ', COLS);
        rows[r].fg = r == 0 || r == 11 ? TEAL : WHITE;
        rows[r].bg = r == 0 || r == 11 ? STRIPE : DARK;
    }
    was_live = live;
    live = 0;
    if (!sky_panel_read(&g_sky_shared.panel, &panel) || now - panel.time_us > 300000u)
    {
        label(0, 0, "SKY / PANEL TIMEOUT");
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
        if (now - cam.t_capture_us > 150000u) { cam_name = "STALE"; }
        else if (panel.page == UI_CAMERA || panel.page == UI_DRIVE)
        {
            /* CPU1 only: DMA targets the other slot. Freeze pixels across line updates. */
            memcpy(preview, g_sky_camera_pixels[cam.latest_slot], sizeof(preview));
            live = 1;
        }
    }
#endif
    label(0, 0, "SKY / ");
    label(0, 6, NAME(titles, panel.page));
    label(0, 17, NAME(app, panel.app));
    if (panel.fault) { rows[0].fg = AMBER; }
    if (panel.page == UI_MENU)
    {
        for (unsigned i = 0; i < 3; ++i)
        {
            unsigned r = 2 + i * 2;
            label(r, 4, titles[i+1]);
            if (panel.selected == i)
            {
                label(r, 1, ">");
                rows[r].fg = DARK;
                rows[r].bg = TEAL;
            }
        }
        label(8, 1, "S2 UP     S3 DOWN");
        label(9, 1, "S4 ENTER  S5 CAMERA");
        label(11, 1, "DRIVE LOCKED");
    }
    else if (panel.page == UI_SENSORS)
    {
        label(1, 0, "CAM"); label(1, 8, cam_name);
        label(2, 0, "IMU"); label(2, 8, NAME(imu, panel.imu));
        label(2, 15, "CAL"); label(2, 19, NAME(cal, panel.cal));
        label(3, 0, "ROLL"); value(3, 6, panel.roll/100, panel.attitude);
        label(3, 12, "PITCH"); value(3, 19, panel.pitch/100, panel.attitude);
        label(4, 0, "YAW"); value(4, 6, panel.yaw/100, panel.attitude); label(4, 12, "DEG");
        label(5, 0, "GPS"); label(5, 8, NAME(gps, panel.gps)); label(5, 16, "SAT");
        value(5, 21, panel.sats, panel.sats != 255);
        label(6, 0, "GROUND"); value(6, 8, panel.speed_mm_s, panel.speed_valid); label(6, 18, "MM/S");
        tof(7, now);
        label(8, 0, "MOTOR"); label(8, 8, NAME(fb, panel.fb));
        value(8, 15, panel.rpm, panel.fb == SKY_FB_OK); label(8, 22, "RPM");
        label(9, 0, "STEER"); value(9, 8, panel.pulse, panel.servo); label(9, 14, "US");
        label(10, 0, "FAULT"); value(10, 8, panel.fault, 1);
        label(11, 0, "S4 IMU CAL   S5 MENU");
    }
    else
    {
        label(1, 0, "CAM"); label(1, 5, cam_name);
        label(1, 16, "188 X 80");
        if (!live) { label(4, 6, "NO LIVE IMAGE"); rows[4].fg = AMBER; }
        tof(7, now);
        if (panel.page == UI_CAMERA)
        {
            label(2, 0, "PIXELS"); value(2, 8, cam.pixel_count, 1);
            label(8, 0, "FRAME"); value(8, 8, cam.seq, 1);
            label(9, 0, "DROPPED"); value(9, 8, cam.dropped, 1);
            label(11, 0, "S2/S3 SENSORS   S5 MENU");
        }
        else
        {
            label(2, 0, panel.ground ? "GROUND RUN" : "BENCH");
            label(2, 13, "FAULT"); value(2, 20, panel.fault, 1);
            label(8, 0, "TARGET"); value(8, 7, panel.target, 1);
            label(8, 13, "RPM"); value(8, 18, panel.rpm, panel.fb == SKY_FB_OK);
            label(9, 0, "STEER"); value(9, 7, panel.pulse, panel.servo); label(9, 13, "US");
            if (!panel.ground) { label(10, 0, "IDLE S3 LEFT  S4 RIGHT"); }
            label(11, 0, panel.app == SKY_APP_RUN ? "ANY KEY TO STOP" :
                  panel.app == SKY_APP_FAULT || panel.app == SKY_APP_FINISHED ?
                  "S2 ACK   S5 MENU" : "S2 START   S5 MENU");
            rows[11].fg = AMBER;
        }
    }
}

static void render_text(const row_t *r, unsigned y)
{
    for (unsigned i = 0; i < SKY_LCD_WIDTH; ++i) { pixels[i] = r->bg; }
    if (y < 3 || y >= 17) { return; }
    unsigned mask = 1u << ((y-3)/2);
    for (unsigned i = 0; i < COLS; ++i)
    {
        if (r->text[i] == ' ') { continue; }
        const uint8_t *g = font[glyph(r->text[i])];
        for (unsigned k = 0; k < 5; ++k)
        {
            unsigned x = 4 + i*12 + k*2;
            if (g[k] & mask) { pixels[x] = pixels[x+1] = r->fg; }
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
    sky_panel_stamp_t ack = { .generation = panel.generation, .time_us = panel.time_us };
    sky_panel_ack_publish(&g_sky_shared.panel_ack, &ack);
    return 1;
}
