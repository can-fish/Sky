#include "sky_test.h"
#include "code/control/sky_track.h"
#include "code/common/sky_stamp.h"
#include <math.h>
#include <stdlib.h>

static const sky_route_point_t straight[] = {
    {0,     0, SKY_R_VIA},
    {0, 12000, SKY_R_ENTRY},
    {0, 24000, SKY_R_ENTRY},
    {0, 36000, SKY_R_FLIGHT},
    {0, 48000, SKY_R_VIA}
};

static const sky_route_point_t corner[] = {
    {    0,    0, SKY_R_VIA},
    {    0, 3900, SKY_R_VIA},
    {    0, 4000, SKY_R_VIA},
    {12000, 4000, SKY_R_ENTRY},
    {24000, 4000, SKY_R_ENTRY},
    {36000, 4000, SKY_R_FLIGHT}
};

typedef struct {
    sky_track_t track;
    sky_route_t route;
    sky_course_t course;
} track_fixture_t;

static void init(track_fixture_t *f, const sky_route_point_t *points, uint8_t count)
{
    *f = (track_fixture_t){ .course = { .phase = SKY_C_CRUISE } };
    CHECK(sky_route_init(&f->route, points, count, 0u), "initialize test route");
}

static sky_fused_state_t state(uint32_t seq, uint32_t t_us, int32_t x, int32_t y,
                               int32_t heading, int32_t speed)
{
    return (sky_fused_state_t){
        .seq = seq, .t_us = t_us, .x_mm = x, .y_mm = y,
        .heading_mrad = heading, .v_mm_s = speed,
        .valid_mask = SKY_VALID_POS | SKY_VALID_HEADING | SKY_VALID_SPEED
    };
}

static void update(track_fixture_t *f, const sky_fused_state_t *pos, uint32_t now_us,
                   sky_track_status_t expected)
{
    sky_track_status_t actual = sky_track_update(&f->track, &f->route, &f->course, pos, now_us);
    CHECKV(actual == expected, "tracker status", actual);
    CHECK(f->track.status == actual && f->track.valid == (expected == SKY_TRACK_OK),
          "tracker publishes the status and validity of the angle request");
    if (expected != SKY_TRACK_OK) {
        CHECK(!f->track.steer_mrad && !f->track.desired_mrad, "failure withdraws steering immediately");
    }
}

static void sample(track_fixture_t *f, const sky_fused_state_t *pos, sky_track_status_t expected)
{
    CHECK(sky_route_update(&f->route, &f->course, pos, pos->t_us) == SKY_R_OK,
          "route projects the test position");
    update(f, pos, pos->t_us, expected);
}

static sky_track_t first_steer(int32_t x, int32_t heading)
{
    track_fixture_t f;
    const sky_fused_state_t pos = state(1u, 10000u, x, 2000, heading, 2500);
    init(&f, straight, sizeof(straight) / sizeof(straight[0]));
    sample(&f, &pos, SKY_TRACK_OK);
    return f.track;
}

static void test_geometry(void)
{
    const sky_track_t centered = first_steer(0, 0);
    const sky_track_t east = first_steer(350, 0);
    const sky_track_t west = first_steer(-350, 0);
    const sky_track_t yaw_right = first_steer(0, 283);
    const sky_track_t yaw_left = first_steer(0, 6000);
    double dx = east.target_x_mm - 350;
    double dy = east.target_y_mm - 2000;
    long ideal = lround(1000.0 * atan2(2.0 * SKY_TRACK_WHEELBASE_MM * dx, dx * dx + dy * dy));

    CHECK(!centered.desired_mrad && !centered.steer_mrad, "centered forward pose has zero steering");
    CHECK(east.target_x_mm == 0 && east.target_y_mm == west.target_y_mm && east.look_mm == west.look_mm,
          "mirrored positions on the northbound path choose the same target");
    CHECK(east.steer_mrad < 0 && west.steer_mrad == -east.steer_mrad && west.desired_mrad == -east.desired_mrad,
          "east of the path steers left and west of the path steers right");
    CHECKV(labs(east.desired_mrad - ideal) <= 1, "pure-pursuit angle uses the wheelbase and target chord", east.desired_mrad);
    CHECK(yaw_right.desired_mrad < 0 && yaw_left.desired_mrad > 0 &&
          abs(yaw_right.desired_mrad + yaw_left.desired_mrad) <= 1,
          "heading error rotates the target into the vehicle frame on both sides of north");
    CHECK(east.look_mm < centered.look_mm, "cross-track error shortens lookahead");
}

static void test_lookahead(void)
{
    track_fixture_t f, bend;
    sky_fused_state_t pos = state(1u, 10000u, 0, 3700, 0, 1);

    init(&f, straight, sizeof(straight) / sizeof(straight[0]));
    sample(&f, &pos, SKY_TRACK_OK);
    CHECK(f.track.look_mm == SKY_TRACK_MIN_LOOK_MM, "slow motion uses the minimum lookahead");
    pos.seq++;
    pos.t_us += 10000u;
    pos.v_mm_s = 2000;
    sample(&f, &pos, SKY_TRACK_OK);
    CHECK(f.track.look_mm == 1200u && f.track.target_y_mm == 4900, "straight lookahead grows with speed in millimeters");
    pos.seq++;
    pos.t_us += 10000u;
    pos.v_mm_s = 6000;
    sample(&f, &pos, SKY_TRACK_OK);
    CHECK(f.track.look_mm == SKY_TRACK_MAX_LOOK_MM, "fast motion caps straight lookahead");

    init(&bend, corner, sizeof(corner) / sizeof(corner[0]));
    sample(&bend, &pos, SKY_TRACK_OK);
    CHECK(bend.track.look_mm >= SKY_TRACK_MIN_LOOK_MM && bend.track.look_mm < f.track.look_mm,
          "an upcoming right-angle turn shortens lookahead at the same speed");
    CHECK(bend.route.fix.segment == 0u && bend.track.segment == 2u &&
          bend.track.target_y_mm == 4000 && bend.track.target_x_mm == (int32_t)bend.track.look_mm - 300,
          "lookahead crosses two waypoints and interpolates on the outgoing segment");
    CHECK(bend.track.steer_mrad > 0, "north-to-east turn requests right steering");
}

static void test_limits_and_duplicate(void)
{
    track_fixture_t f;
    sky_fused_state_t pos = state(UINT32_MAX, UINT32_MAX - 5000u, 0, 2000, 4887, 1);

    init(&f, straight, sizeof(straight) / sizeof(straight[0]));
    sample(&f, &pos, SKY_TRACK_OK);
    CHECK(f.track.desired_mrad == SKY_TRACK_LIMIT_MRAD && f.track.steer_mrad == SKY_TRACK_STEP_MRAD,
          "right request hits the amplitude cap and starts at the slew cap");
    update(&f, &pos, pos.t_us + 10000u, SKY_TRACK_OK);
    CHECK(f.track.seq == pos.seq && f.track.t_us == pos.t_us && f.track.steer_mrad == SKY_TRACK_STEP_MRAD,
          "a repeated accepted snapshot across clock wrap holds the same steering");

    for (int i = 0; i < 15; ++i) {
        int32_t before = f.track.steer_mrad;
        pos.seq++;
        pos.t_us += 10000u;
        sample(&f, &pos, SKY_TRACK_OK);
        CHECK(f.track.steer_mrad >= before && f.track.steer_mrad - before <= SKY_TRACK_STEP_MRAD,
              "every 10 ms update respects positive slew");
    }
    CHECK(f.track.steer_mrad == SKY_TRACK_LIMIT_MRAD, "positive slew reaches the requested cap");
    pos.heading_mrad = 1396;
    for (int i = 0; i < 31; ++i) {
        int32_t before = f.track.steer_mrad;
        pos.seq++;
        pos.t_us += 10000u;
        sample(&f, &pos, SKY_TRACK_OK);
        CHECK(f.track.steer_mrad <= before && before - f.track.steer_mrad <= SKY_TRACK_STEP_MRAD,
              "reversal respects negative slew");
    }
    CHECK(f.track.desired_mrad == -SKY_TRACK_LIMIT_MRAD && f.track.steer_mrad == -SKY_TRACK_LIMIT_MRAD,
          "left request reaches the symmetric amplitude cap");
    update(&f, &pos, pos.t_us + SKY_AGE_CONTROL_MS * 1000u, SKY_TRACK_OK);
    update(&f, &pos, pos.t_us + SKY_AGE_CONTROL_MS * 1000u + 1u, SKY_TRACK_STALE);

    pos.seq++;
    pos.t_us += 30000u;
    sample(&f, &pos, SKY_TRACK_OK);
    CHECK(f.track.steer_mrad == -SKY_TRACK_STEP_MRAD, "fresh sample restarts from zero after expiry");
    pos.seq++;
    pos.t_us += 5000u;
    sample(&f, &pos, SKY_TRACK_OK);
    CHECK(f.track.steer_mrad == -SKY_TRACK_STEP_MRAD - SKY_TRACK_STEP_MRAD / 2,
          "5 ms spacing allows half a normal steering step");
    pos.seq++;
    pos.t_us += SKY_AGE_CONTROL_MS * 1000u;
    sample(&f, &pos, SKY_TRACK_OK);
    CHECK(f.track.steer_mrad == -2 * SKY_TRACK_STEP_MRAD - SKY_TRACK_STEP_MRAD / 2,
          "a late update applies at most one steering step");
    pos.seq++;
    pos.t_us += SKY_AGE_CONTROL_MS * 1000u + 1u;
    sample(&f, &pos, SKY_TRACK_STALE);
}

static void test_endpoint(void)
{
    track_fixture_t f;
    sky_fused_state_t pos = state(0u, 0u, 0, 0, 0, 6000);
    const int32_t end_y = straight[sizeof(straight) / sizeof(straight[0]) - 1u].y_mm;

    init(&f, straight, sizeof(straight) / sizeof(straight[0]));
    for (; pos.y_mm < end_y; pos.y_mm += 4000) {
        pos.seq++;
        pos.t_us += 10000u;
        sample(&f, &pos, SKY_TRACK_OK);
    }
    pos.y_mm = end_y - 350;
    pos.seq++;
    pos.t_us += 10000u;
    sample(&f, &pos, SKY_TRACK_OK);
    CHECK(f.track.look_mm == 350u && f.track.target_x_mm == 0 && f.track.target_y_mm == end_y,
          "lookahead stops at the final waypoint and can be shorter than the normal minimum");
    pos.y_mm = end_y - (int32_t)SKY_TRACK_END_MM;
    pos.x_mm = 350;
    pos.seq++;
    pos.t_us += 10000u;
    sample(&f, &pos, SKY_TRACK_OK);
    CHECK(f.track.look_mm == SKY_TRACK_END_MM && f.track.steer_mrad < 0,
          "being close in along-route distance alone does not end tracking");
    pos.x_mm = 0;
    pos.seq++;
    pos.t_us += 10000u;
    sample(&f, &pos, SKY_TRACK_END);
    pos.y_mm = end_y;
    pos.seq++;
    pos.t_us += 10000u;
    sample(&f, &pos, SKY_TRACK_END);
}

static void test_rejections(void)
{
    static const sky_course_phase_t inactive[] = { SKY_C_GLIDE, SKY_C_OVER, SKY_C_TOUCHDOWN,
                                                   SKY_C_FINISHED, SKY_C_STOPPED };
    track_fixture_t f;
    sky_fused_state_t pos = state(1u, 10000u, 0, 2000, 6000, 2000);
    sky_fused_state_t bad;

    init(&f, straight, sizeof(straight) / sizeof(straight[0]));
    update(&f, &pos, pos.t_us, SKY_TRACK_BAD_ROUTE);
    sample(&f, &pos, SKY_TRACK_OK);
    CHECK(f.track.steer_mrad > 0, "valid pose requests steering before quality loss");
    for (uint8_t flag = SKY_VALID_POS; flag <= SKY_VALID_SPEED; flag <<= 1u) {
        bad = pos;
        bad.valid_mask &= (uint8_t)~flag;
        update(&f, &bad, bad.t_us, SKY_TRACK_BAD_STATE);
    }
    bad = pos;
    bad.heading_mrad = 6284;
    update(&f, &bad, bad.t_us, SKY_TRACK_BAD_STATE);
    bad = pos;
    bad.v_mm_s = 0;
    update(&f, &bad, bad.t_us, SKY_TRACK_BAD_STATE);
    bad.v_mm_s = 30001;
    update(&f, &bad, bad.t_us, SKY_TRACK_BAD_STATE);
    bad = pos;
    bad.seq++;
    update(&f, &bad, bad.t_us, SKY_TRACK_BAD_ROUTE);
    update(&f, &pos, pos.t_us - 1u, SKY_TRACK_STALE);
    f.course.leg = 1u;
    update(&f, &pos, pos.t_us, SKY_TRACK_BAD_ROUTE);
    f.course.leg = 0u;

    for (unsigned i = 0; i < sizeof(inactive) / sizeof(inactive[0]); ++i) {
        f.course.phase = inactive[i];
        update(&f, &pos, pos.t_us, SKY_TRACK_INACTIVE);
    }
    f.course.phase = SKY_C_ELEMENT;
    pos.seq++;
    pos.t_us += 10000u;
    sample(&f, &pos, SKY_TRACK_OK);
    CHECK(f.track.steer_mrad == SKY_TRACK_STEP_MRAD, "ground-element tracking restarts from zero after inhibition");
    pos.seq++;
    pos.t_us += 10000u;
    pos.heading_mrad = 3142;
    sample(&f, &pos, SKY_TRACK_BEHIND);
    pos.seq++;
    pos.t_us += 10000u;
    pos.x_mm = SKY_ROUTE_WIDTH_MM + 1;
    CHECK(sky_route_update(&f.route, &f.course, &pos, pos.t_us) == SKY_R_OFF_PATH,
          "route rejects position outside its corridor");
    update(&f, &pos, pos.t_us, SKY_TRACK_BAD_ROUTE);
}

int main(void)
{
    puts("== V0.17 ground path tracking geometry, limits and freshness ==");
    test_geometry();
    test_lookahead();
    test_limits_and_duplicate();
    test_endpoint();
    test_rejections();
    return sky_test_result();
}
