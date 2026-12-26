#include "code/app/sky_workers.h"
#include "code/common/sky_shared.h"
#include "code/bsp/sky_key.h"

void sky_menu_enable(sky_bench_t *b)
{
    b->menu = (sky_menu_t){ .enabled = 1, .page = UI_CAMERA, .generation = 1 };
}

static void publish(const sky_bench_t *b, const sky_menu_t *m, uint32_t now)
{
    sky_panel_data_t p = {
        .time_us = now, .generation = m->generation,
        .page = m->page, .selected = m->selected,
        .app = b->app, .fault = b->gate.fault, .ground = b->ground_enabled,
        .imu = b->imu.device.state, .cal = b->imu.cal, .attitude = b->attitude.valid,
        .roll = b->attitude.roll_cdeg, .pitch = b->attitude.pitch_cdeg, .yaw = b->attitude.yaw_cdeg,
        .gps = b->gps.state, .sats = b->gps.have_gga ? b->gps.fix.satellites : 255u,
        .speed_mm_s = b->gps.fix.speed_mm_s,
        .fb = b->feedback.state, .rpm = b->feedback.rpm, .target = b->speed.target_rpm,
        .servo = b->servo.ready, .pulse = b->servo.pulse_us
    };
    p.speed_valid = b->gps.fix.valid && b->gps.fix.speed_valid;
    /* Same CPU2 consumer as UART. Never give CPU1 direct access to front_latest. */
    sky_front_latest_read(&g_sky_shared.front_latest, &p.tof);
    sky_panel_publish(&g_sky_shared.panel, &p);
}

/* One event per press. Combinations require a complete release. */
static uint8_t button(sky_menu_t *m, uint8_t keys)
{
    if (keys != m->candidate) { m->candidate = keys; m->count = 0; }
    if (keys & (keys - 1u)) { m->armed = 0; }
    if (m->count >= 20u || ++m->count < 20u) { return 0; }
    if (!keys) { m->armed = 1; return 0; }
    if (!m->armed) { return 0; }
    m->armed = 0;
    return keys;
}

/* CPU2 owns navigation and calibration events. Drive keys stay local to CPU0. */
void sky_menu_service(sky_worker_t *w, uint32_t now, uint8_t missed)
{
    sky_menu_t *m = &w->menu;
    const sky_bench_t *b = &w->view;
    uint8_t old = m->page;
    if (missed || b->app == SKY_APP_RUN)
    {
        m->armed = m->count = 0;
    }
    uint8_t event = b->app == SKY_APP_RUN ? 0 : button(m, b->keys);
    if (old == UI_MENU)
    {
        if (event == SKY_KEY_DRIVE) { m->selected = (m->selected + 2u) % 3u; }
        if (event == SKY_KEY_LEFT) { m->selected = (m->selected + 1u) % 3u; }
        if (event == SKY_KEY_RIGHT) { m->page = m->selected + 1u; }
        if (event == SKY_KEY_CALIBRATE) { m->page = UI_CAMERA; }
    }
    else if (event == SKY_KEY_CALIBRATE) { m->page = UI_MENU; }
    else if (old == UI_SENSORS && event == SKY_KEY_RIGHT) { ++w->out.calibration; }
    else if (old != UI_DRIVE && (event == SKY_KEY_DRIVE || event == SKY_KEY_LEFT))
    {
        m->page = old == UI_CAMERA ? UI_SENSORS : UI_CAMERA;
    }
    if (old != m->page) { ++m->generation; m->armed = 0; }
    w->out.page = m->page;
    w->out.generation = m->generation;
    w->out.selected = m->selected;
    if (now - m->last_update >= 50000u || old != m->page)
    {
        publish(b, m, now);
        m->last_update = now;
    }
}
