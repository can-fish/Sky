#include "sky_test.h"
#include "code/common/sky_stamp.h"
#include "code/common/sky_chassis.h"
#include "code/app/sky_workers.h"
#include "code/control/sky_speed_config.h"
#include "code/estimator/sky_pose.h"
#include "code/mission/sky_project_run.h"
#include "code/mission/sky_slalom.h"
#include "../../Car_TC264/code/bldc_speed_feedback.h"
#include <math.h>

#define SIM_RATIO 2.f /* deliberately simulated; must not populate chassis calibration */

static sky_pose_origin_t origin = { .lat_e7=300000000, .lon_e7=1200000000, .generation=1u, .valid=1u };
static sky_pose_estimator_t est;
static sky_odometry_t odo;
static sky_bldc_feedback_t fb;
static sky_gps_t gps;
static sky_attitude_t att;
static sky_heading_t heading;
static uint32_t t, utc;

static void init(uint32_t now)
{
    est=(sky_pose_estimator_t){0};
    sky_odometry_reset(&odo,SIM_RATIO);
    fb=(sky_bldc_feedback_t){.valid=1u,.state=SKY_FB_OK,.seq=UINT32_MAX-2u};
    gps=(sky_gps_t){.state=SKY_GPS_WAIT,.seq=UINT32_MAX-2u};
    att=(sky_attitude_t){.valid=1u,.yaw_ref=1u};
    heading=(sky_heading_t){.state=SKY_HEADING_FUSED,.valid=1u,.yaw_ref=1u};
    t=now;
    utc=86400000u-100u;
}

static void wheel(float speed,unsigned yaw,sky_odo_contact_t contact)
{
    ++fb.seq;
    fb.t_sample_us=t;
    fb.direction=((speed>=0.f)!=SKY_SPEED_EXPECT_REVERSE) ? SKY_DIR_FORWARD : SKY_DIR_REVERSE;
    fb.rpm=(uint32_t)(fabsf(speed)*SIM_RATIO*60.f/SKY_ROLL_MM+0.5f);
    ++att.seq;
    att.t_sample_us=t;
    att.yaw_cdeg=(int16_t)(yaw>=18000u ? (int32_t)yaw-36000 : (int32_t)yaw);
    ++heading.seq;
    heading.t_sample_us=t;
    heading.heading_cdeg=(uint16_t)yaw;
    heading.yaw_ref=att.yaw_ref;
    sky_odometry_observe(&odo,&fb,&att,t,contact);
}

static void fix(float e,float n)
{
    ++gps.seq;
    utc=(utc+100u)%86400000u;
    gps.state=SKY_GPS_OK;
    gps.have_gga=gps.have_rmc=1u;
    gps.t_sample_us=t;
    gps.fix=(sky_gps_fix_t){.valid=1u,.utc_ms=utc,
        .lat_e7=origin.lat_e7+(int32_t)lroundf(n/11.1195f),
        .lon_e7=origin.lon_e7+(int32_t)lroundf(e/9.6298f),.quality=1u,.satellites=10u};
}

static void update(void)
{
    sky_pose_update(&est,&origin,&gps,&heading,&att,&odo,t);
}

static void tick(float speed,unsigned yaw,sky_odo_contact_t contact)
{
    t+=10000u;
    wheel(speed,yaw,contact);
    update();
}

static void faults(void)
{
    init(UINT32_MAX-25000u);
    wheel(1000.f,0,SKY_ODO_GROUNDED);
    update();
    for (int i=0;i<3;i++) {
        t+=10000u;
        wheel(1000.f,0,SKY_ODO_GROUNDED);
        fix(0.f,0.f);
        update();
    }
    CHECK(est.out.state==SKY_POSE_FUSED && est.out.frame==SKY_POSE_FRAME_MAP &&
          est.out.gps_accepted==2u && t==4999u,"distinct GPS epochs acquire across sequence and timestamp wraps");
    uint32_t good=est.out.gps_accepted;
    float before=est.out.y_mm;
    update();
    CHECK(est.out.y_mm==before && est.out.gps_accepted==good,"duplicate pose receives no correction or motion");

    t+=10000u;
    wheel(1000.f,0,SKY_ODO_GROUNDED);
    fix(12000.f,0.f);
    update();
    CHECK(est.out.gps_reason==SKY_POSE_REASON_GPS_JUMP && est.out.gps_accepted==good,"GPS jump rejected");
    t+=10000u;
    wheel(1000.f,0,SKY_ODO_GROUNDED);
    fix(0.f,0.f);
    gps.fix.satellites=2u;
    update();
    CHECK(est.out.gps_reason==SKY_POSE_REASON_GPS_QUALITY,"low satellite count rejected when available");
    t+=10000u;
    wheel(1000.f,0,SKY_ODO_GROUNDED);
    fix(0.f,0.f);
    gps.fix.speed_valid=1u;
    gps.fix.speed_mm_s=10000u;
    update();
    CHECK(est.out.gps_reason==SKY_POSE_REASON_GPS_MOTION,"contradictory ground speed rejected");

    gps.state=SKY_GPS_STALE;
    for (unsigned i=0;i<30;i++) { tick(1000.f,0,SKY_ODO_GROUNDED); }
    CHECK(est.out.state==SKY_POSE_PREDICT && est.out.position_valid,"bounded dead reckoning in a short outage");
    for (unsigned i=0;i<250;i++) { tick(1000.f,0,SKY_ODO_GROUNDED); }
    CHECK(est.out.state==SKY_POSE_LOST && est.out.frame!=SKY_POSE_FRAME_MAP,
          "long GPS outage expires map position");
    t+=10000u; wheel(1000.f,0,SKY_ODO_GROUNDED); fix(0.f,180.f); update();
    CHECK(est.out.state==SKY_POSE_LOST && est.out.gps_accepted==good,"one fix cannot restore a lost map pose");
    t+=10000u; wheel(1000.f,0,SKY_ODO_GROUNDED); fix(0.f,190.f); update();
    CHECK(est.out.state==SKY_POSE_FUSED && est.out.gps_accepted==good+1u,"two coherent fixes restore position");

    float travel=odo.travel_mm;
    for (unsigned i=0;i<6;i++) { tick(8000.f,0,SKY_ODO_SLIP); }
    for (unsigned i=0;i<6;i++) { tick(8000.f,0,SKY_ODO_AIRBORNE); }
    CHECK(odo.travel_mm==travel && est.out.state==SKY_POSE_DEGRADED && !est.out.position_valid,
          "no metric increment during slip or flight");
    tick(1000.f,0,SKY_ODO_GROUNDED);
    tick(1000.f,0,SKY_ODO_GROUNDED);
    CHECK(est.out.frame!=SKY_POSE_FRAME_MAP && est.out.gps_accepted==good+1u,
          "valid speed cannot reauthorize stale GPS after landing");
    ++att.yaw_ref;
    tick(1000.f,9000u,SKY_ODO_GROUNDED);
    CHECK(!odo.heading_frame && !est.out.position_valid,"IMU reference change preserves no trusted map transform");
    fb.valid=0u;
    sky_odometry_observe(&odo,&fb,&att,t,SKY_ODO_GROUNDED);
    update();
    CHECK(!odo.valid && est.out.state==SKY_POSE_DEGRADED,"speed interrupted without invented distance");
}

static void maps(void)
{
    sky_survey_t s={0};
    sky_project_region_t r[]={
        {.entry={300000000,1200000000},.exit={300000090,1200000000},.id=7,.type=MARK_GRASS,.has_exit=1u},
        {.entry={300000180,1200000000},.id=9,.type=MARK_CONES},
        {.entry={300000270,1200000000},.id=3,.type=MARK_GRASS}};
    CHECK(sky_survey_load(&s,(sky_point_t){300000000,1200000000},r,3u),"load ordered regions into RAM");
    CHECK(s.map.count==3u && s.origin_valid && s.project[0].has_exit &&
          s.project[2].type==s.project[0].type,"repeated project types and exits are retained");
    CHECK(sky_survey_edit(&s,SKY_MAP_MOVE,2,0,0) && s.project[0].id==3u &&
          s.project[1].id==7u && s.map.mark[0].north>0,"reorder preserves identity and swaps projected marks");
    CHECK(sky_survey_edit(&s,SKY_MAP_TYPE,1,MARK_RAMP,0) && s.map.mark[1].type==MARK_RAMP,
          "project type edit updates old and new maps");
    uint32_t rev=s.revision;
    r[0].id=r[1].id;
    CHECK(!sky_survey_load(&s,(sky_point_t){300000000,1200000000},r,3u) &&
          s.revision==rev && s.map.count==3u,"invalid archive cannot partially replace board map");
    CHECK(sky_survey_edit(&s,SKY_MAP_DELETE,2,0,0) && s.map.count==2u,"delete one region without changing origin");
    sky_gps_t g={.state=SKY_GPS_OK,.fix={.valid=1,.lat_e7=300000090,.lon_e7=1200000000},.t_sample_us=10000u,.seq=1};
    sky_survey_update(&s,&g,g.t_sample_us,1u);
    uint32_t epoch=s.origin_epoch;
    CHECK(sky_survey_edit(&s,SKY_MAP_ORIGIN,0,0,g.t_sample_us),"begin origin recollection");
    for (unsigned i=0;i<SKY_SAMPLES;i++) {
        ++g.seq; g.t_sample_us+=100000u; sky_survey_update(&s,&g,g.t_sample_us,1u);
    }
    CHECK(s.origin_epoch==epoch+1u && s.map.count==2u && s.project[0].id==3u &&
          s.map.mark[1].north<0,"re-anchor reprojects and keeps project order");
}

static void vision(sky_project_run_t *r,sky_project_run_input_t *in,sky_project_observation_t *v,
                   sky_project_evidence_t e,uint8_t type)
{
    ++v->seq; v->t_us+=10000u; v->valid=1u; v->type=type; v->evidence=e;
    sky_project_run_update(r,in,v->t_us);
}

static void decisions(void)
{
    sky_project_run_t r={0};
    sky_vehicle_pose_t p={.state=SKY_POSE_FUSED,.frame=SKY_POSE_FRAME_MAP,
        .position_valid=1u,.heading_valid=1u};
    sky_project_target_t list[]={
        {.id=12u,.type=MARK_GRASS,.approach_mm=2000u,.has_exit=1u,.exit_y=5000},
        {.id=17u,.type=MARK_CONES,.approach_mm=2000u,.entry_y=5000},
        {.id=21u,.type=MARK_GRASS,.approach_mm=2000u,.entry_y=9000},
        {.id=22u,.type=MARK_FINISH,.approach_mm=2000u,.entry_y=12000}};
    sky_project_observation_t v={0};
    sky_project_run_input_t in={.pose=&p,.vision=&v,.map=list,.count=4u,
        .enabled=1u,.mapped=1u,.revision=1u};
    sky_project_run_update(&r,&in,0);
    CHECK(r.phase==SKY_PROJECT_APPROACH && r.completed==0u,"GPS alone only advances to approach");
    vision(&r,&in,&v,SKY_PROJECT_ENTRY,MARK_CONES);
    CHECK(r.phase==SKY_PROJECT_HOLD && r.reason==SKY_PROJECT_MAP_MISMATCH,"conflicting project type cannot execute");
    vision(&r,&in,&v,SKY_PROJECT_ENTRY,MARK_GRASS);
    sky_project_run_update(&r,&in,v.t_us);
    CHECK(r.phase==SKY_PROJECT_CONFIRM && r.entries==1u,"duplicate camera frame cannot confirm entry");
    vision(&r,&in,&v,SKY_PROJECT_ENTRY,MARK_GRASS);
    CHECK(r.phase==SKY_PROJECT_EXECUTE,"two fresh frames confirm entry");
    p.y_mm=6000.f;
    vision(&r,&in,&v,SKY_PROJECT_INSIDE,MARK_GRASS);
    CHECK(r.phase==SKY_PROJECT_EXECUTE && r.completed==0u,"GPS passed exit but camera still inside");
    sky_project_run_update(&r,&in,v.t_us+100000u);
    CHECK(r.phase==SKY_PROJECT_HOLD,"temporary vision loss holds state");
    v.t_us+=100000u;
    vision(&r,&in,&v,SKY_PROJECT_EXIT,MARK_GRASS);
    vision(&r,&in,&v,SKY_PROJECT_EXIT,MARK_GRASS);
    vision(&r,&in,&v,SKY_PROJECT_CLEAR,MARK_GRASS);
    CHECK(r.index==1u && r.completed==1u,"clear exit advances next mapped project");
    vision(&r,&in,&v,SKY_PROJECT_ENTRY,MARK_CONES);
    vision(&r,&in,&v,SKY_PROJECT_ENTRY,MARK_CONES);
    vision(&r,&in,&v,SKY_PROJECT_INSIDE,MARK_CONES);
    vision(&r,&in,&v,SKY_PROJECT_EXIT,MARK_CONES);
    vision(&r,&in,&v,SKY_PROJECT_EXIT,MARK_CONES);
    vision(&r,&in,&v,SKY_PROJECT_CLEAR,MARK_CONES);
    CHECK(r.index==2u && r.completed==2u && list[r.index].type==MARK_GRASS,
          "random order and a repeated type are independent");
    ++in.revision;
    sky_project_run_update(&r,&in,v.t_us);
    CHECK(r.phase==SKY_PROJECT_HOLD && r.reason==SKY_PROJECT_MAP_CHANGED,"map change holds planned mission");
    in.enabled=0; sky_project_run_update(&r,&in,v.t_us);
    in.enabled=1; in.mapped=0; in.single=1;
    vision(&r,&in,&v,SKY_PROJECT_ENTRY,MARK_RAMP);
    vision(&r,&in,&v,SKY_PROJECT_ENTRY,MARK_RAMP);
    in.motion_conflict=1u;
    sky_project_run_update(&r,&in,v.t_us);
    CHECK(r.phase==SKY_PROJECT_HOLD && r.reason==SKY_PROJECT_MOTION_CONFLICT,"wheel spin conflict holds");
    in.motion_conflict=0u;
    vision(&r,&in,&v,SKY_PROJECT_INSIDE,MARK_RAMP);
    vision(&r,&in,&v,SKY_PROJECT_EXIT,MARK_RAMP);
    vision(&r,&in,&v,SKY_PROJECT_EXIT,MARK_RAMP);
    vision(&r,&in,&v,SKY_PROJECT_CLEAR,MARK_RAMP);
    CHECK(r.phase==SKY_PROJECT_DONE && r.completed==1u,"mapless single-project pass");
}

static void trajectories(FILE *csv)
{
    const char *names[]={"straight_10m","forward_reverse","right_90","u_turn_180",
                         "rectangle","s_turn","drift_dropout_slip"};
    if (csv) {
        fputs("case,t_ms,true_e,true_n,gps_e,gps_n,gps_ok,odo_e,odo_n,odo_ok,"
              "fused_e,fused_n,fused_ok,state,rejected,contact\n",csv);
    }
    for (unsigned k=0;k<sizeof(names)/sizeof(names[0]);++k) {
        init(UINT32_MAX-25000u);
        float x=0.f,y=0.f,raw_x=0.f,raw_y=0.f,prev=0.f;
        unsigned duration=k==4 ? 1000u : k==6 ? 1200u : 900u;
        for (unsigned i=0;i<=duration;++i) {
            t+=10000u;
            float sp=i<100u ? 0.f : 1250.f;
            float a=0.f;
            if (k==1 && i>500u) { sp=-sp; }
            if (k==2) { a=fminf(90.f,fmaxf(0.f,((float)i-420.f)*3.f)); }
            if (k==3) { a=fminf(180.f,fmaxf(0.f,((float)i-420.f)*6.f)); }
            if (k==4) { a=floorf((float)(i>100u ? i-100u : 0u)/220.f)*90.f; }
            if (k==5) { a=52.f*sinf((float)i*0.012f); }
            sky_odo_contact_t contact=sp==0.f ? SKY_ODO_STATIONARY : SKY_ODO_GROUNDED;
            float reported=sp*(k==6 ? 1.07f : 1.f);
            if (k==6 && i>=600u && i<630u) { contact=SKY_ODO_SLIP; reported=sp*4.f; }
            if (k==6 && i>=800u && i<830u) { contact=SKY_ODO_AIRBORNE; reported=sp*3.f; }
            float rad=0.5f*(a+prev)*0.01745329252f;
            x+=sp*0.01f*sinf(rad); y+=sp*0.01f*cosf(rad);
            prev=a;
            unsigned cdeg=(unsigned)((int32_t)lroundf(a*100.f)+36000)%36000u;
            wheel(reported,cdeg,contact);
            unsigned gps_ok=!(k==6 && i>=420u && i<690u);
            if (i%10u==0u && gps_ok) {
                raw_x=x+(k==6 ? 500.f*sinf(0.023f*i)+(i==350u ? 8000.f : 0.f) : 0.f);
                raw_y=y+(k==6 ? 220.f*cosf(0.018f*i) : 0.f);
                fix(raw_x,raw_y);
            } else if (!gps_ok) { gps.state=SKY_GPS_STALE; }
            update();
            if (csv && i%5u==0u) {
                fprintf(csv,"%s,%u,%.1f,%.1f,%.1f,%.1f,%u,%.1f,%.1f,%u,%.1f,%.1f,%u,%u,%lu,%u\n",
                        names[k],i*10u,x,y,raw_x,raw_y,gps_ok,est.out.odom_e_mm,est.out.odom_n_mm,
                        est.out.odom_map_valid,est.out.x_mm,est.out.y_mm,
                        est.out.position_valid && est.out.frame==SKY_POSE_FRAME_MAP,
                        est.out.state,(unsigned long)est.out.gps_rejected,contact);
            }
        }
        if (!k) {
            CHECKV(fabsf(y-10000.f)<=20.f,"10 m truth trajectory",y);
            CHECKV(est.out.frame==SKY_POSE_FRAME_MAP && fabsf(est.out.y_mm-y)<60.f,
                   "10 m fused trajectory tracks sampled truth",est.out.y_mm);
        }
        if (k==1) { CHECK(fabsf(y)<20.f && fabsf(est.out.y_mm)<60.f,"signed forward/reverse returns near origin"); }
        if (k==6) {
            CHECK(est.out.gps_rejected>=1u && est.out.gps_accepted>=5u,"fault scenarios reject and later restore GPS");
        }
    }
}

/* Include both pose headers in one translation unit; their types must be distinct. */
static void joint_headers(void)
{
    sky_pose_t geometry={1.f,2.f,0.5f};
    sky_pose_estimator_t diagnostics={0};
    CHECK(geometry.x==1.f && diagnostics.out.state==SKY_POSE_UNINITIALIZED,"pose and slalom headers compile together");
    CHECK(POLEPAIRS==1u && SKY_TIRE_DIAMETER_MM==72u && SKY_WHEELBASE_MM==220u &&
        fabsf(SKY_NOMINAL_MOTOR_TURNS_PER_WHEEL-110.f/27.f)<1e-6f,"official nominal drivetrain parameters preserved");
}

static void cadence(FILE *csv)
{
    const unsigned rates[]={1,2,5,10};
    const char *names[]={"gps_1hz_jitter","gps_2hz_jitter","gps_5hz_jitter","gps_10hz_jitter"};
    for (unsigned k=0;k<4u;++k) {
        init(UINT32_MAX-500000u); /* receive timestamp wrap */
        unsigned interval=100u/rates[k], next=20u, fixes=0u, fused=0u;
        float raw=0.f;
        for (unsigned i=0;i<=1000u;++i) {
            t+=10000u; wheel(1000.f,0,SKY_ODO_GROUNDED);
            if (i==next) {
                /* Simulated communication latency 20/70/100 ms, plus receive cadence jitter. */
                const unsigned late[]={2,7,10,4};
                unsigned d=late[fixes%4u];
                raw=(float)(i-d)*10.f;
                fix(0.f,raw);
                gps.t_sample_us-=d*10000u;
                gps.fix.speed_valid=1u; gps.fix.speed_mm_s=1000u;
                ++fixes;
                int jitter=(int)(interval/10u);
                next+=(unsigned)((int)interval+((fixes%2u) ? -jitter:jitter));
            }
            update();
            if (fused) { CHECK(est.out.state==SKY_POSE_FUSED,"continuous valid epochs stay FUSED after initial alignment"); }
            if (est.out.state==SKY_POSE_FUSED) { ++fused; }
            if (csv && i%5u==0u) {
                fprintf(csv,"%s,%u,0,%.1f,0,%.1f,%u,%.1f,%.1f,%u,%.1f,%.1f,%u,%u,%lu,%u\n",
                    names[k],i*10u,(float)i*10.f,raw,gps.state==SKY_GPS_OK,
                    est.out.odom_e_mm,est.out.odom_n_mm,est.out.odom_map_valid,est.out.x_mm,est.out.y_mm,
                    est.out.position_valid && est.out.frame==SKY_POSE_FRAME_MAP,est.out.state,
                    (unsigned long)est.out.gps_rejected,SKY_ODO_GROUNDED);
            }
        }
        printf("GNSS %u Hz: distinct fixes %u, accepted %lu, FUSED samples %u/1001\n",
            rates[k],fixes,(unsigned long)est.out.gps_accepted,fused);
        CHECK(est.out.gps_accepted+2u>=fixes && est.out.state==SKY_POSE_FUSED &&
              fused>700u,"1/2/5/10Hz valid fixes with jitter acquire and maintain fusion");
    }
}

static void cutoff(unsigned time_limit)
{
    init(10000u);
    float sp=time_limit ? 500.f : 5000.f;
    for (unsigned i=0;i<3u;++i) {
        t+=10000u; wheel(sp,0,SKY_ODO_GROUNDED); fix(0.f,0.f); update();
    }
    CHECK(est.tracking,"initialized before same-cycle cutoff");
    uint32_t good=est.out.gps_accepted;
    float ds=odo.delta_mm;
    gps.state=SKY_GPS_STALE;
    while (time_limit ? sky_age_us(t,est.last_fix_us)<2500000u :
                         est.coast_mm+ds<=3000.f) { tick(sp,0,SKY_ODO_GROUNDED); }
    CHECK(est.tracking,"threshold boundary is not yet exceeded");
    t+=10000u; wheel(sp,0,SKY_ODO_GROUNDED);
    fix(0.f,est.north+odo.delta_mm); update();
    CHECK(est.out.state==SKY_POSE_LOST && est.out.frame!=SKY_POSE_FRAME_MAP &&
          est.out.gps_accepted==good,"same-cycle GNSS cannot bypass time/distance cutoff");
    t+=10000u; wheel(sp,0,SKY_ODO_GROUNDED); fix(0.f,100.f); update();
    CHECK(est.out.state==SKY_POSE_LOST && est.out.gps_accepted==good && est.candidate,
          "one genuinely post-cutoff fix cannot recover");
    update(); /* exact duplicate */
    CHECK(est.out.gps_accepted==good,"duplicate recovery fix ignored");
    t+=10000u; wheel(sp,0,SKY_ODO_GROUNDED); fix(0.f,100.f+sp*0.01f); update();
    CHECK(est.out.state==SKY_POSE_FUSED && est.out.gps_accepted==good+1u,
          "second trustworthy new post-cutoff fix recovers");
}

static void motion_and_survey(void)
{
    sky_motion_t m={0};
    sky_imu_t imu={.valid=1,.gyro_zero=1,.cal=SKY_IMU_CAL_DONE,.acc_mg={0,0,1000}};
    sky_attitude_t a={.valid=1};
    sky_bldc_feedback_t f={0};
    sky_gps_t g={.state=SKY_GPS_OK,.have_rmc=1,.fix={.valid=1,.speed_valid=1}};
    sky_survey_t s={0};
    for (unsigned i=0;i<=210u;++i) {
        uint32_t now=i*10000u;
        imu.t_sample_us=a.t_sample_us=now;
        if (!(i%100u)) { ++g.seq; g.t_sample_us=now; }
        sky_motion_update(&m,&imu,&a,&f,&g,1,0,0,now);
        if (i<100u) { CHECK(m.state!=SKY_ODO_STATIONARY,"idle plus one epoch is not confirmed rest"); }
        sky_survey_update(&s,&g,now,m.state==SKY_ODO_STATIONARY);
    }
    CHECK(m.state==SKY_ODO_STATIONARY && s.stationary,"continuous IMU and GNSS evidence confirms rest");
    CHECK(sky_survey_edit(&s,SKY_MAP_ADD,0,MARK_START,2100000u),"confirmed rest may acquire point");
    uint32_t now=2110000u;
    imu.t_sample_us=a.t_sample_us=now;
    imu.gyro_mdps[2]=2500;
    sky_motion_update(&m,&imu,&a,&f,&g,1,0,0,now);
    sky_survey_update(&s,&g,now,m.state==SKY_ODO_STATIONARY);
    CHECK(m.state==SKY_ODO_CONTACT_UNKNOWN && !s.map.count && s.map.state!=MAP_COLLECT,
        "rotation cancels sampling even in standby");
    CHECK(!sky_survey_edit(&s,SKY_MAP_ADD,0,MARK_START,now),"standby without rest rejects capture");
    imu.gyro_mdps[2]=0;
    g.fix.speed_mm_s=500;
    sky_motion_update(&m,&imu,&a,&f,&g,1,0,0,now);
    CHECK(m.state!=SKY_ODO_STATIONARY,"GNSS motion alone vetoes parking; it cannot prove ground");
    g.fix.speed_valid=0;
    sky_motion_update(&m,&imu,&a,&f,&g,1,0,0,now);
    CHECK(m.state==SKY_ODO_CONTACT_UNKNOWN,"invalid GNSS evidence cannot certify parking");
    g.fix.speed_valid=1; g.fix.speed_mm_s=0; g.t_sample_us=now-1600000u;
    sky_motion_update(&m,&imu,&a,&f,&g,1,0,0,now);
    CHECK(!m.quiet && m.state==SKY_ODO_CONTACT_UNKNOWN,"stale GPS vetoes parking");
    g.t_sample_us=now; imu.t_sample_us=now-21000u;
    sky_motion_update(&m,&imu,&a,&f,&g,1,0,0,now);
    CHECK(!m.quiet && m.state==SKY_ODO_CONTACT_UNKNOWN,"stale IMU vetoes parking");
    sky_contact_evidence_t hint={.t_us=now,.state=SKY_ODO_GROUNDED,.verified_sources=1};
    sky_motion_update(&m,&imu,&a,&f,&g,0,0,&hint,now);
    CHECK(m.state==SKY_ODO_CONTACT_UNKNOWN,"one contact source cannot certify grounding");
    hint.verified_sources=3;
    sky_motion_update(&m,&imu,&a,&f,&g,0,0,&hint,now);
    CHECK(m.state==SKY_ODO_GROUNDED,"two verified independent fresh inputs support contact");
    hint.state=SKY_ODO_SLIP;
    sky_motion_update(&m,&imu,&a,&f,&g,0,0,&hint,now);
    CHECK(m.state==SKY_ODO_SLIP,"confirmed slip state");
    hint.state=SKY_ODO_AIRBORNE;
    sky_motion_update(&m,&imu,&a,&f,&g,0,0,&hint,now);
    CHECK(m.state==SKY_ODO_AIRBORNE,"confirmed airborne state");
    sky_motion_update(&m,&imu,&a,&f,&g,0,0,&hint,now+21000u);
    CHECK(m.state==SKY_ODO_CONTACT_UNKNOWN,"stale contact evidence falls to unknown");
    sky_motion_update(&m,&imu,&a,&f,&g,0,1,0,now+22000u);
    CHECK(m.state==SKY_ODO_GROUNDED,"supervised ground-only override remains explicit");
}

static void bypass(void)
{
    sky_project_run_t r={0};
    sky_ground_observation_t raw={.valid=1,.view=SKY_VIEW_BYPASS};
    sky_project_observation_t v;
    sky_project_run_input_t in={.enabled=1,.single=1,.vision=&v};
    const uint8_t views[]={SKY_VIEW_BYPASS,SKY_VIEW_BYPASS,SKY_VIEW_BYPASS,
        SKY_VIEW_BYPASS_EXIT,SKY_VIEW_BYPASS_EXIT,SKY_VIEW_RETURN_PATH};
    for (unsigned i=0;i<sizeof(views);++i) {
        raw.view=views[i];raw.seq=i+1u;raw.t_capture_us=(i+1u)*10000u;
        v=sky_project_observation(&r,&raw,1,1);
        CHECK(v.valid && v.type==MARK_BYPASS,"legacy bypass evidence adapted");
        sky_project_run_update(&r,&in,raw.t_capture_us);
        sky_project_run_update(&r,&in,raw.t_capture_us); /* duplicate cannot advance */
    }
    CHECK(r.phase==SKY_PROJECT_DONE && r.completed==1u,"bypass completes only after independent entry/inside/exit/clear frames");
    v=sky_project_observation(&r,&raw,0,1);
    CHECK(!v.valid,"invalid perception cannot supply bypass evidence");
    raw.project_evidence=255u; raw.view=SKY_VIEW_BYPASS;
    v=sky_project_observation(&r,&raw,1,1);
    CHECK(!v.valid,"unsupported typed evidence cannot be reinterpreted as legacy bypass");
}

int main(int argc,char **argv)
{
    FILE *csv=argc>1 ? fopen(argv[1],"w") : NULL;
    if (argc>1 && !csv) { perror(argv[1]); return 1; }
    faults();
    maps();
    decisions();
    joint_headers();
    cutoff(0); cutoff(1);
    motion_and_survey();
    bypass();
    trajectories(csv);
    cadence(csv);
    if (csv && fclose(csv)) { return 1; }
    return sky_test_result();
}
