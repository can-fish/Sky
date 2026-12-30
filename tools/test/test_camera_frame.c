#include <assert.h>
#include "code/bsp/sky_camera_frame.h"

static unsigned tries[256], delays;
static uint8_t read_test_word(uint8_t address, uint8_t reg, uint16_t *value)
{
    assert(address==0x90);
    ++tries[reg];
    *value=0xffffu;
    if ((reg==0xce && tries[reg]==1) || (reg==0xd5 && tries[reg]<=3)) { return 0; }
    *value=reg;
    return 1;
}
static void wait_test_us(uint32_t us) { assert(us==100); ++delays; }

static void timing_test(void)
{
    sky_camera_stats_t s={0};
    sky_camera_read_timing(&s,0x90,read_test_word,wait_test_us);
    assert(!s.timing_valid && s.timing_mask==0x1ef && s.timing_retried==0x12);
    assert(tries[0xce]==2 && tries[0xd5]==3 && delays==3);
    assert(s.vblank_ab==0x00ce0006u && s.coarse_ab==0x00d2000bu);
    assert(s.fine_ab==0x00d80000u && s.aec_limits==0x00ad00acu && s.auto_control==0xaf);
    sky_camera_read_timing(&s,0x90,read_test_word,wait_test_us);
    assert(s.timing_valid && s.timing_mask==0x1ff && !s.timing_retried && s.fine_ab==0x00d800d5u);
}

static void tail_test(void)
{
    sky_camera_stats_t s={.last_good_raw=15120};
    sky_camera_tail_t tail={.at_end=1,.after_drain=1,.after_stop=1};
    assert(sky_camera_tail_record(&s,&tail,15119));
    assert(s.trl_at_end==1 && s.trl_short_one==1 && !s.trl_drain && !s.trl_stop);
    tail.at_end=0;
    assert(sky_camera_tail_record(&s,&tail,15118));
    tail.after_drain=0;
    assert(sky_camera_tail_record(&s,&tail,15120));
    assert(s.trl_at_end==1 && s.trl_drain==1 && s.trl_stop==1 && s.trl_short_one==1);
    tail=(sky_camera_tail_t){.busy=1,.timeout=1,.overrun=1};
    assert(!sky_camera_tail_record(&s,&tail,15120));
    assert(s.drain_busy==1 && s.drain_timeout==1 && s.src_overrun==1);
    tail.overrun=0;
    assert(!sky_camera_frame_consistent(&tail,15120,1263));
    tail.timeout=0;
    tail.overrun=1;
    assert(!sky_camera_frame_consistent(&tail,15120,1263));
    tail.overrun=0;
    assert(sky_camera_frame_consistent(&tail,15120,1263));
    assert(!sky_camera_frame_consistent(&tail,15120,1264));
}

int main(void)
{
    timing_test();
    tail_test();
    sky_camera_stats_t window={0};
    sky_camera_window(&window,UINT32_MAX-4999u,1);
    assert(window.lcd_hold);
    sky_camera_window(&window,0,0);
    assert(!window.lcd_hold && window.fv_high_us==5000u);
    sky_camera_window(&window,10000,1);
    assert(window.lcd_hold && window.fv_period_us==15000u);
    assert(window.fv_rises==2u);
    sky_camera_window(&window,10001,1);
    assert(window.fv_rises==2u);
    sky_camera_window(&window,15000,0);
    assert(!window.lcd_hold);
    sky_camera_window(&window,24950,0);
    assert(window.lcd_hold);
    sky_camera_window(&window,25300,0);
    assert(!window.lcd_hold);
    sky_camera_window(&window,26000,1);
    sky_camera_window(&window,56000,1);
    assert(!window.lcd_hold);
    assert(sky_camera_count_matches(15040,1343));
    assert(sky_camera_count_matches(15120,1263));
    assert(sky_camera_count_matches(15119,1264));
    assert(sky_camera_count_matches(16960,15806));
    assert(!sky_camera_count_matches(15120,1264));
    assert(!sky_camera_count_matches(15120,1261)); /* one ring wrap */
    assert(!sky_camera_count_matches(15120,8880)); /* previous TREL */
    sky_camera_stats_t s={0};
    sky_camera_record(&s,10,UINT32_MAX-9u,1,15120,1263,100,1,0,0,1,1);
    assert(s.max_gap_us==20 && s.last_good_raw==15120);
    sky_camera_record(&s,20,10,2,15119,1264,100,1,0,0,1,0);
    sky_camera_record(&s,30,10,2,15121,1262,100,1,0,0,1,0);
    sky_camera_record(&s,40,10,2,15120,1,100,1,0,0,0,0);
    sky_camera_record(&s,50,10,2,15118,1,100,1,0,1,0,0);
    assert(s.bad_flags==14 && s.dma_lost==1 && s.counter==1);
    sky_camera_record(&s,60,10,2,0,16383,100000,0,0,0,1,0);
    sky_camera_record(&s,70,10,2,100,16283,100001,0,1,1,1,0);
    assert(s.timeout_low==1 && s.timeout_high==1 && s.lost_events==2);
    assert(s.length==2 && s.short_one==1 && s.long_one==1 && s.streak==6);
    sky_camera_record(&s,80,10,2,15120,1263,100,1,0,0,1,1);
    assert(s.max_gap_us==70 && !s.streak && s.max_streak==6);
    assert(s.bad_flags==27 && s.bad_us==70 && s.bad_raw==100 &&
           s.bad_remaining==16283 && s.bad_elapsed_us==100001);
    uint8_t raw[16960], expected[15040], out[15041];
    memset(raw, 0, sizeof raw);
    memset(out, 0xab, sizeof out);
    for (unsigned y = 0; y < 80; ++y)
        for (unsigned x = 0; x < 188; ++x)
            raw[y*212 + 18 + x] = expected[y*188 + x] = (uint8_t)(1 + (x + 3*y)%255);
    assert(!sky_camera_unpack(out, raw, 16959));
    assert(!sky_camera_unpack(out, raw, 16961));
    assert(!sky_camera_unpack(out, raw, 0));
    assert(out[0] == 0xab);
    assert(sky_camera_unpack(out, raw, sizeof raw));
    assert(!memcmp(out, expected, sizeof expected));
    assert(out[15040] == 0xab);
    memset(out, 0, sizeof out);
    assert(sky_camera_unpack(out, expected, sizeof expected));
    assert(!memcmp(out, expected, sizeof expected));
    memset(raw, 0, sizeof raw);
    memset(out, 0xab, sizeof out);
    for (unsigned y = 0; y < 80; ++y)
        memcpy(raw + y*189, expected + y*188, 188);
    assert(!sky_camera_unpack(out, raw, 15119));
    assert(!sky_camera_unpack(out, raw, 15121));
    assert(sky_camera_unpack(out, raw, 15120));
    assert(!memcmp(out, expected, sizeof expected));
    assert(out[15040] == 0xab);
    return 0;
}
