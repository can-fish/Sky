#include "sky_test.h"
#include "code/app/sky_workers.h"
#include "code/common/sky_chassis.h"
#include "code/control/sky_speed_config.h"
#include <math.h>

static void odometry(void)
{
    sky_odometry_t o;
    sky_bldc_feedback_t fb = {.state=SKY_FB_OK,.valid=1,.rpm=1200,.seq=UINT32_MAX,
        .direction=SKY_SPEED_EXPECT_REVERSE ? SKY_DIR_REVERSE : SKY_DIR_FORWARD};
    sky_attitude_t a = {.valid=1,.yaw_ref=1,.yaw_cdeg=17900};
    uint32_t now = UINT32_MAX-5000u;
    sky_odometry_reset(&o,SKY_MOTOR_TURNS_PER_WHEEL);
    CHECK(fabsf(o.mm_per_turn-55.52051f)<.001f, "R chassis two-stage ratio and nominal 72 mm tire");
    sky_odometry_reset(&o,0);
    for (unsigned i=0;i<2;++i) {
        a.t_sample_us=fb.t_sample_us=now;
        sky_odometry_step(&o,&fb,&a,now);
        ++fb.seq;
        now+=10000;
    }
    CHECK(!o.valid && fabsf(o.turns-.2f)<.0001f && !o.travel_mm, "no gear ratio means turns only");
    sky_odometry_reset(&o,2.f);
    fb.seq=UINT32_MAX;
    now=UINT32_MAX-5000u;
    a.t_sample_us=fb.t_sample_us=now;
    sky_odometry_step(&o,&fb,&a,now);
    CHECK(!o.valid && o.segment==1, "first exposure seeds only");
    now+=10000;
    a.t_sample_us=fb.t_sample_us=now;
    a.yaw_cdeg=-17900;
    ++fb.seq;
    sky_odometry_step(&o,&fb,&a,now);
    CHECK(o.valid && o.segment==1 && fabsf(o.x_mm-22.616f)<.01f &&
          fabsf(o.y_mm-.395f)<.01f, "timestamp and sequence wrap, short positive yaw arc");
    float before=o.travel_mm;
    sky_odometry_step(&o,&fb,&a,now+1000);
    CHECK(o.travel_mm==before && o.segment==1, "no duplicate integration");
    a.yaw_cdeg=-9100;
    for (unsigned i=0;i<2;i++) {
        now+=10000;
        ++fb.seq;
        a.t_sample_us=fb.t_sample_us=now;
        sky_odometry_step(&o,&fb,&a,now);
    }
    CHECK(o.y_mm>37 && o.x_mm<39, "right turn projects onto positive Y");
    fb.direction=SKY_SPEED_EXPECT_REVERSE ? SKY_DIR_FORWARD : SKY_DIR_REVERSE;
    for (unsigned i=0;i<2;i++) {
        now+=10000;
        ++fb.seq;
        a.t_sample_us=fb.t_sample_us=now;
        sky_odometry_step(&o,&fb,&a,now);
    }
    CHECK(o.segment==2 && o.delta_mm<0 && o.travel_mm>before && !o.continuity,
          "reverse restarts the integration interval without erasing the route");
    sky_odometry_step(&o,&fb,&a,now+21000);
    CHECK(!o.valid && !o.primed && !o.continuity, "stale feedback");
    before=o.travel_mm;
    for (unsigned i=0;i<4;++i) {
        now+=30000;
        ++fb.seq;
        a.t_sample_us=fb.t_sample_us=now;
        sky_odometry_step(&o,&fb,&a,now);
        CHECK(!o.valid && o.travel_mm==before,"no integration over gaps or rollback of distance");
    }
    for (unsigned i=0;i<2;++i) {
        if (i==0) { ++a.yaw_ref; } else { ++fb.seq; }
        now+=10000;
        ++fb.seq;
        a.t_sample_us=fb.t_sample_us=now;
        sky_odometry_step(&o,&fb,&a,now);
        CHECK(!o.valid && o.travel_mm==before && !o.heading_frame, "reference or sequence break");
    }
}

static void odometry_contact(void)
{
    sky_odometry_t o;
    sky_odometry_reset(&o, 2.f);
    sky_bldc_feedback_t f = { .state=SKY_FB_OK, .valid=1, .rpm=1200, .seq=1,
        .direction=SKY_SPEED_EXPECT_REVERSE ? SKY_DIR_REVERSE : SKY_DIR_FORWARD };
    sky_attitude_t a = { .valid=1, .yaw_ref=1 };
    a.t_sample_us=f.t_sample_us=10000u;
    sky_odometry_observe(&o,&f,&a,10000u,SKY_ODO_GROUNDED);
    a.t_sample_us=f.t_sample_us=20000u;
    ++f.seq;
    sky_odometry_observe(&o,&f,&a,20000u,SKY_ODO_GROUNDED);
    CHECK(o.continuity && o.valid && o.travel_mm>20.f,"confirmed interval integrates");
    float held=o.travel_mm;
    sky_odometry_observe(&o,&f,&a,30000u,SKY_ODO_STATIONARY);
    CHECK(o.status==SKY_ODO_STOPPED && o.continuity && o.travel_mm==held,
          "proven stationary preserves the position");
    a.t_sample_us=f.t_sample_us=120000u;
    ++f.seq;
    sky_odometry_observe(&o,&f,&a,120000u,SKY_ODO_GROUNDED);
    CHECK(o.continuity && !o.valid && o.travel_mm==held,"restart establishes a baseline");
    a.t_sample_us=f.t_sample_us=130000u;
    ++f.seq;
    sky_odometry_observe(&o,&f,&a,130000u,SKY_ODO_SLIP);
    CHECK(!o.continuity && !o.valid && o.travel_mm==held,"slip freezes position");
    sky_odometry_observe(&o,&f,&a,130000u,SKY_ODO_AIRBORNE);
    CHECK(o.status==SKY_ODO_NO_CONTACT && o.travel_mm==held,"airborne cannot add ground distance");
    a.t_sample_us=f.t_sample_us=140000u;
    ++f.seq;
    sky_odometry_observe(&o,&f,&a,140000u,SKY_ODO_CONTACT_UNKNOWN);
    a.t_sample_us=f.t_sample_us=150000u;
    ++f.seq;
    sky_odometry_observe(&o,&f,&a,150000u,SKY_ODO_CONTACT_UNKNOWN);
    CHECK(o.turns>0.2f && !o.valid && o.travel_mm==held,"unknown contact may report motor turns only");
}

static void survey(void)
{
    sky_survey_t s = {0};
    sky_gps_t g = {.state=SKY_GPS_OK,.fix={.valid=1,.lat_e7=300000000,.lon_e7=1200000000},
                   .seq=UINT32_MAX-2,.t_sample_us=UINT32_MAX-150000u};
    sky_survey_update(&s,&g,g.t_sample_us,1);
    for (unsigned j=0;j<2;++j) {
        sky_survey_action(&s,1,j ? MARK_CONES : MARK_GRASS,g.t_sample_us);
        for (int i=0;i<10;i++) {
            g.t_sample_us+=100000;
            ++g.seq;
            g.fix.lat_e7=300000000+1000*j;
            sky_survey_update(&s,&g,g.t_sample_us,1);
            sky_survey_update(&s,&g,g.t_sample_us,1);
            CHECK(s.map.samples==i+1,"unique GPS fixes only");
        }
    }
    CHECK(s.map.count==2 && s.map.mark[0].type==MARK_GRASS && s.map.near_id==2 &&
          s.map.mark[1].north==11119, "unordered projects, north projection and nearest point");
    sky_survey_action(&s,1,MARK_START,g.t_sample_us);
    for (int i=0;i<2;++i) {
        g.t_sample_us+=100000;
        ++g.seq;
        g.fix.lon_e7+=1000;
        sky_survey_update(&s,&g,g.t_sample_us,1);
    }
    CHECK(s.map.count==2 && s.map.state==MAP_SPREAD,"reject scattered points");
    sky_survey_update(&s,&g,g.t_sample_us+2000000u,1);
    CHECK(!s.map.live && !s.map.near_id && s.map.count==2,"lost GPS hides current location only");
    sky_survey_action(&s,3,0,g.t_sample_us);
    sky_survey_update(&s,&g,g.t_sample_us+5000000u,1);
    CHECK(s.map.state==MAP_IDLE && s.map.count==2,"expired confirmation keeps survey");
    sky_survey_action(&s,2,0,g.t_sample_us);
    CHECK(!s.map.count && !s.origin.lat && !s.map.live,"reset also clears origin");
}

int main(void)
{
    odometry();
    odometry_contact();
    survey();
    return sky_test_result();
}
