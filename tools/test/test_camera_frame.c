#include <assert.h>
#include "code/bsp/sky_camera_frame.h"

int main(void)
{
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
