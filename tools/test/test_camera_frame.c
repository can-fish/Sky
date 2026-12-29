#include <assert.h>
#include "code/bsp/sky_camera_frame.h"

int main(void)
{
    sky_camera_stats_t window={0};
    sky_camera_window(&window,UINT32_MAX-4999u,1);
    assert(window.lcd_hold);
    sky_camera_window(&window,0,0);
    assert(!window.lcd_hold && window.fv_high_us==5000u);
    sky_camera_window(&window,10000,1);
    assert(window.lcd_hold && window.fv_period_us==15000u);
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
