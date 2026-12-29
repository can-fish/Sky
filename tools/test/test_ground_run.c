#include "code/mission/sky_ground_run.h"
#include "sky_test.h"

static const sky_ground_run_config_t cfg = {
    .cruise_rpm = 1800, .crawl_rpm = 900, .wheelbase_mm = 215,
    .full_steer_mrad = 450, .gap_clear_mm = 550, .brake_mm = 300
};

typedef struct {
    sky_ground_run_t run;
    sky_ground_observation_t obs;
    uint32_t now;
    int16_t yaw;
} fixture_t;

static void frame(fixture_t *f, sky_ground_view_t view)
{
    f->now += 20000u;
    ++f->obs.seq;
    f->obs.t_capture_us = f->now;
    f->obs.view = view;
    sky_ground_run_step(&f->run, &cfg, &f->obs, f->now, 1u, 3u, f->yaw);
}

static void confirm_view(fixture_t *f, sky_ground_view_t view)
{
    for (unsigned i = 0; i < 3; ++i) { frame(f, view); }
}

static fixture_t start(void)
{
    fixture_t f = { .now = UINT32_MAX - 40000u, .yaw = 17000,
        .obs = { .seq = UINT32_MAX - 2u, .valid = 1u, .quality = 90u,
                 .path_x_mm = 1000, .entry_mm = 1000 } };
    frame(&f, SKY_VIEW_PATH);
    CHECK(f.run.phase == SKY_GROUND_CRUISE && f.run.rpm == cfg.cruise_rpm, "first live path permits cruise");
    return f;
}

static void approach(fixture_t *f)
{
    f->obs.entry_mm = 1000;
    frame(f, SKY_VIEW_APPROACH);
    CHECK(f->run.phase == SKY_GROUND_APPROACH && f->run.rpm == cfg.crawl_rpm,
          "first approach observation requests low speed");
}

static void set_cones(fixture_t *f)
{
    f->obs.gap_count = 2u;
    f->obs.gap_target = 1u;
    f->obs.gap_x_mm = 650;
    f->obs.gap_y_mm = 200;
    f->obs.gap_width_mm = 650;
}

static void element(fixture_t *f, uint8_t is_cones)
{
    approach(f);
    if (is_cones)
    {
        set_cones(f);
        confirm_view(f, SKY_VIEW_CONES);
        CHECK(f->run.phase == SKY_GROUND_CONES && f->run.steer_pm > 0,
              "steering uses observed right gap rather than center of through path");
        f->obs.gap_passed = 1u;
        f->obs.gap_side = 1;
        f->obs.gap_target = 2u;
        f->obs.gap_y_mm = -200;
        frame(f, SKY_VIEW_CONES);
        CHECK(f->run.passed == 1u && f->run.gap_armed, "confirmed first gap and acquired next");
        for (unsigned i = 0; i < 6; ++i) { frame(f, SKY_VIEW_CONES); }
        CHECK(f->run.steer_pm < 0 && f->run.passed == 1u, "alternating gap target and no duplicate pass");
        f->obs.gap_passed = 2u;
        f->obs.gap_side = -1;
        frame(f, SKY_VIEW_CONES);
    }
    else
    {
        confirm_view(f, SKY_VIEW_TERRAIN);
        CHECK(f->run.phase == SKY_GROUND_TERRAIN && f->run.rpm == cfg.crawl_rpm, "generic terrain low speed");
    }
    frame(f, SKY_VIEW_EXIT);
    CHECK(f->run.rpm == cfg.crawl_rpm, "one exit image does not restore speed");
    frame(f, SKY_VIEW_EXIT);
    frame(f, SKY_VIEW_EXIT);
}

static void route(unsigned cone_slot)
{
    fixture_t f = start();
    element(&f, cone_slot == 0u);
    CHECK(f.run.completed == 1u && f.run.rpm == cfg.cruise_rpm, "confirmed exit restores speed");
    element(&f, cone_slot == 1u);
    CHECK(f.run.leg == 0u && f.run.completed == 2u && f.run.phase == SKY_GROUND_TO_BYPASS,
          "go through two elements before outbound bypass");
    confirm_view(&f, SKY_VIEW_BYPASS);
    confirm_view(&f, SKY_VIEW_BYPASS_EXIT);
    confirm_view(&f, SKY_VIEW_BARREL);
    confirm_view(&f, SKY_VIEW_RETURN_PATH);
    CHECK(!f.run.leg && f.run.phase == SKY_GROUND_TURN, "camera alone cannot count turnaround");
    f.yaw = -1000;
    frame(&f, SKY_VIEW_RETURN_PATH);
    CHECK(f.run.leg == 1u && !f.run.completed, "measured heading reversal and return corridor");
    confirm_view(&f, SKY_VIEW_BYPASS);
    confirm_view(&f, SKY_VIEW_BYPASS_EXIT);
    frame(&f, SKY_VIEW_BYPASS_EXIT);
    frame(&f, SKY_VIEW_PATH);
    element(&f, cone_slot == 2u);
    element(&f, cone_slot == 3u);
    CHECK(f.run.phase == SKY_GROUND_TO_FINISH && f.run.completed == 2u, "two more elements after return bypass");
    confirm_view(&f, SKY_VIEW_FINISH);
    frame(&f, SKY_VIEW_PATH);
    CHECK(f.run.phase == SKY_GROUND_FINISHED && !f.run.rpm && !f.run.steer_pm, "finish parks and latches");
}

static void observation_failures(void)
{
    fixture_t f = start();
    approach(&f);
    frame(&f, SKY_VIEW_TERRAIN);
    for (unsigned i = 1; i <= 6; ++i)
    {
        sky_ground_run_step(&f.run, &cfg, &f.obs, f.now + i * 10000u, 1u, 3u, f.yaw);
        CHECK(f.run.phase == SKY_GROUND_APPROACH, "same exposure cannot confirm a class");
    }
    sky_ground_run_step(&f.run, &cfg, &f.obs, f.now + 81000u, 1u, 3u, f.yaw);
    CHECK(f.run.result == SKY_GROUND_OBSERVATION_LOST && !f.run.rpm, "stale camera stops");
    frame(&f, SKY_VIEW_PATH);
    CHECK(f.run.phase == SKY_GROUND_STOPPED, "fresh camera cannot restart automatically");

    f = start();
    f.obs.entry_mm = cfg.brake_mm;
    frame(&f, SKY_VIEW_APPROACH);
    CHECK(f.run.result == SKY_GROUND_LATE, "late approach requests stop");

    f = start();
    approach(&f);
    set_cones(&f);
    confirm_view(&f, SKY_VIEW_CONES);
    frame(&f, SKY_VIEW_EXIT);
    CHECK(f.run.result == SKY_GROUND_GAP && !f.run.rpm, "an early exit cannot count skipped gaps");

    f = start();
    approach(&f);
    set_cones(&f);
    f.obs.gap_width_mm = cfg.gap_clear_mm - 1u;
    confirm_view(&f, SKY_VIEW_CONES);
    CHECK(f.run.result == SKY_GROUND_GAP && !f.run.rpm, "too narrow blocks the first gap");

    f = start();
    f.obs.path_x_mm = 0;
    frame(&f, SKY_VIEW_PATH);
    CHECK(f.run.result == SKY_GROUND_PATH_LOST, "loss of safe corridor stops");

    f = start();
    approach(&f);
    set_cones(&f);
    confirm_view(&f, SKY_VIEW_CONES);
    f.obs.path_x_mm = 0;
    frame(&f, SKY_VIEW_CONES);
    CHECK(f.run.result == SKY_GROUND_PATH_LOST && !f.run.rpm, "a valid gap cannot override a lost corridor");
}

static void progress_checks(void)
{
    fixture_t f = start();
    approach(&f);
    set_cones(&f);
    confirm_view(&f, SKY_VIEW_CONES);
    f.obs.gap_passed = 1u;
    f.obs.gap_side = 1;
    f.obs.gap_target = 2u;
    frame(&f, SKY_VIEW_CONES);
    fixture_t first = f;
    f.obs.gap_side = -1;
    frame(&f, SKY_VIEW_CONES);
    CHECK(f.run.result == SKY_GROUND_GAP && f.run.passed == 1u && !f.run.rpm,
          "same crossing cannot change its direction");

    f = first;
    f.obs.gap_passed = 2u;
    frame(&f, SKY_VIEW_CONES);
    CHECK(f.run.result == SKY_GROUND_GAP && f.run.passed == 1u,
          "successive crossings must alternate");

    f = first;
    f.obs.gap_passed = 2u;
    f.obs.gap_side = -1;
    f.obs.path_x_mm = 0;
    frame(&f, SKY_VIEW_CONES);
    CHECK(f.run.result == SKY_GROUND_PATH_LOST && f.run.passed == 1u,
          "invalid corridor cannot commit a crossing");

    f = first;
    f.obs.gap_passed = 2u;
    f.obs.gap_side = -1;
    frame(&f, SKY_VIEW_CONES);
    frame(&f, SKY_VIEW_EXIT);
    frame(&f, SKY_VIEW_EXIT);
    f.obs.path_x_mm = 0;
    frame(&f, SKY_VIEW_EXIT);
    CHECK(f.run.result == SKY_GROUND_PATH_LOST && !f.run.completed && !f.run.traversed_cones,
          "invalid third exit frame cannot commit an element");
}

int main(void)
{
    progress_checks();
    for (unsigned i = 0; i < 4; ++i) { route(i); }
    observation_failures();
    return sky_test_result();
}
