/* Feed real checksummed NMEA into the GPS driver, then run both consumers
 * between sentences, including when the two records have the same UTC. */
#include "sky_test.h"
#include "tau1201_mock.h"
#include "code/app/sky_workers.h"

static sky_gps_t gps;
static sky_motion_t motion;
static sky_survey_t survey;
static sky_imu_t imu;
static uint32_t now, epoch_ms;

static void advance(unsigned ms)
{
    sky_bldc_feedback_t fb={0};
    while (ms--) {
        now+=1000u;
        sky_gps_poll(&gps,now);
        imu.t_sample_us=now;
        sky_attitude_t a={.valid=1,.t_sample_us=now};
        sky_motion_update(&motion,&imu,&a,&fb,&gps,1,0,0,now);
        sky_survey_update_ex(&survey,&gps,now,1,motion.state==SKY_ODO_STATIONARY);
    }
}

static void send_fix(int rmc, const char *speed, int valid)
{
    char utc[16],body[128],line[144];
    snprintf(utc,sizeof utc,"0700%02u.%03u",(unsigned)(epoch_ms/1000u),(unsigned)(epoch_ms%1000u));
    if (rmc) {
        snprintf(body,sizeof body,"GNRMC,%s,%c,3114.123456,N,12129.654321,E,%s,0.0,250626,,,A",
                 utc,valid?'A':'V',speed);
    } else {
        snprintf(body,sizeof body,"GNGGA,%s,3114.123456,N,12129.654321,E,%d,12,0.9,20.0,M,0.0,M,,",utc,valid);
    }
    unsigned sum=0;
    for (const char *p=body;*p;++p) { sum^=(unsigned char)*p; }
    snprintf(line,sizeof line,"$%s*%02X\r\n",body,sum);
    gps_mock.stream=line;
    for (unsigned i=0;i<20 && *gps_mock.stream;++i) { advance(1); }
    CHECK(!*gps_mock.stream,"serial FIFO drained");
    gps_mock.stream="";
}

static void epoch(unsigned period, int first)
{
    uint32_t start=now;
    epoch_ms+=period;
    send_fix(first,"0.0",1);
    advance(5);
    if (first!=2) { send_fix(!first,"0.0",1); }
    advance(period-(now-start)/1000u);
}

static int begin(unsigned hz,int first)
{
    survey=(sky_survey_t){0};
    motion=(sky_motion_t){0};
    imu=(sky_imu_t){.valid=1,.gyro_zero=1,.cal=SKY_IMU_CAL_DONE,.acc_mg={0,0,1000}};
    now=UINT32_MAX-1600000u;
    epoch_ms=0;
    sky_gps_init(&gps,now);
    gps_mock.chunk=12;
    for (unsigned i=0;i<hz+1;i++) { epoch(1000/hz,first); }
    return sky_survey_edit(&survey,SKY_MAP_ADD,0,MARK_CONES,now);
}

int main(void)
{
    const unsigned rates[]={1,2,5,10};
    for (unsigned k=0;k<4;k++) {
        unsigned hz=rates[k];
        for (int first=0;first<3;++first) {
            int started=begin(hz,first);
            CHECK(started,"quiet receiver permits capture");
            for (unsigned i=0;started && i<SKY_SAMPLES;++i) {
                epoch(1000/hz,first);
                CHECK(survey.map.samples==i+1,"one sample per distinct UTC");
            }
            CHECK(survey.map.count==1 && survey.map.state==MAP_SAVED &&
                  survey.origin.lat==312353909 && survey.origin.lon==1214942387,
                  "ten epochs yield the same surveyed position");
            printf("%u Hz %s: %u samples, %u saved\n",hz,
                   first==0?"GGA/RMC":first==1?"RMC/GGA":"RMC only",survey.map.samples,survey.map.count);
        }
    }

    CHECK(begin(5,0),"begin duplicate test");
    epoch(200,0);
    send_fix(0,"",1);
    send_fix(1,"0.0",1);
    CHECK(survey.map.samples==1,"duplicates of either sentence cannot add samples");
    for (int fault=0;fault<8;++fault) {
        CHECK(begin(5,1),"start final-frame fault test");
        for (unsigned i=1;i<SKY_SAMPLES;++i) { epoch(200,i%2); }
        CHECK(survey.map.samples==9 && survey.map.state==MAP_COLLECT,"nine alternating epochs");
        epoch_ms+=200;
        send_fix(fault==5,"0.0",1);
        advance(5);
        CHECK(survey.map.samples==9 && survey.map.state==MAP_COLLECT,"partial epoch cannot commit");
        switch (fault) {
        case 0: send_fix(1,"1.0",1); break;
        case 1: send_fix(1,"",1); break;
        case 2: send_fix(1,"0",0); break;
        case 3: advance(50); send_fix(1,"0",1); break;
        case 4: imu.gyro_mdps[0]=3000; advance(1); break;
        case 5: send_fix(0,"",0); break;
        case 6: advance(1600); break;
        case 7: epoch_ms+=200; send_fix(0,"",1); break;
        }
        CHECK(!survey.map.count && !survey.map.samples && survey.map.state!=MAP_COLLECT,
              "bad last epoch cancels without committing a map point");
    }
    return sky_test_result();
}
