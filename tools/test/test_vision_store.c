/* gcc -std=c99 -Wall -Wextra -Werror -O2 test_vision_store.c -o test_vision_store */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define SKY_VISION_STORE_TEST
static uint8_t vstore_begin_read(uint32_t *trap);
static void vstore_end_read(uint32_t trap);
static uint8_t vstore_read(uint32_t addr, uint32_t page[2]);
static uint8_t vstore_erased(uint32_t addr);
static uint8_t vstore_program(uint32_t addr, uint32_t lo, uint32_t hi);
#include "../../Car_TC377/code/bsp/sky_vision_store.inc"

static uint32_t flash[4096 / 4], bad_read, bad_verify, cut_at;
static unsigned programs, reading, unavailable;

static uint8_t vstore_begin_read(uint32_t *trap)
{
    assert(!reading);
    if (unavailable) { return 0u; }
    reading = 1u;
    *trap = 2u;
    return 1u;
}

static void vstore_end_read(uint32_t trap)
{
    assert(reading && trap == 2u);
    reading = 0u;
}

static uint32_t *page_at(uint32_t addr)
{
    assert(addr >= 0xAF03F000u && addr <= 0xAF03FFF8u && !(addr & 7u));
    return flash + (addr - 0xAF03F000u) / 4u;
}

static uint8_t vstore_read(uint32_t addr, uint32_t page[2])
{
    assert(reading);
    memcpy(page, page_at(addr), 8u);
    return addr != bad_read;
}

static uint8_t vstore_erased(uint32_t addr)
{
    const uint32_t *p = page_at(addr);
    assert(!reading && !p[0] && !p[1]);
    return addr != bad_verify;
}

static uint8_t vstore_program(uint32_t addr, uint32_t lo, uint32_t hi)
{
    uint32_t *p = page_at(addr);
    assert(vstore_erased(addr));
    ++programs;
    p[0] = lo;
    if (addr == cut_at) { return 0u; }
    p[1] = hi;
    return 1u;
}

static void check_loaded(const uint8_t expected[4])
{
    uint8_t out[4];
    assert(sky_vision_load(out) && !memcmp(out, expected, 4u));
    assert(!reading);
}

int main(void)
{
    uint8_t a[4] = {0}, b[4] = {255, 128, 0, 254}, out[4] = {1, 2, 3, 4};
    unsigned i;
    assert(vstore_crc(0x34333231u, 0x38373635u) == 0x9AE0DAAFu); /* 12345678 */
    assert(!sky_vision_load(NULL) && !sky_vision_save(NULL));
    assert(!sky_vision_load(out) && out[0] == 1u && out[3] == 4u);
    unavailable = 1u;
    assert(!sky_vision_save(a) && !sky_vision_load(out));
    unavailable = 0u;
    flash[1023] = UINT32_MAX; /* 扇区尾部有其他用途，不能使用空白头部 */
    assert(!sky_vision_save(a) && flash[1023] == UINT32_MAX);
    flash[1023] = 0u;
    bad_read = VSTORE_BASE + 128u;
    assert(!sky_vision_save(a));
    bad_read = 0u;
    bad_verify = VSTORE_BASE + 8u;
    assert(!sky_vision_save(a) && !programs);
    bad_verify = 0u;
    assert(sky_vision_save(a) && sky_vision_save(a) && programs == 2u);
    check_loaded(a);

    /* 在两次写入中分别中断，验证残页不覆盖最后一次完整提交。 */
    for (i = 0u; i < 2u; ++i)
    {
        unsigned before;
        cut_at = VSTORE_BASE + 16u + 8u * i;
        assert(!sky_vision_save(b));
        before = programs;
        check_loaded(a);
        assert(!sky_vision_save(b) && programs == before);
        memset(flash + 4, 0, 16u);
    }
    cut_at = 0u;
    assert(sky_vision_save(b));
    check_loaded(b);
    bad_read = VSTORE_BASE + 24u;
    check_loaded(a);
    assert(!sky_vision_save(b));
    bad_read = 0u;
    for (i = 0u; i < 128u; ++i)
    {
        uint32_t *word = &flash[4 + i / 32u];
        *word ^= 1u << (i % 32u);
        check_loaded(a);
        assert(!sky_vision_save(b));
        *word ^= 1u << (i % 32u);
    }

    memset(flash, 0, sizeof(flash));
    programs = 0u;
    for (i = 0u; i < 256u; ++i)
    {
        b[0] = (uint8_t)i;
        assert(sky_vision_save(b));
        check_loaded(b);
    }
    assert(!sky_vision_save(a) && programs == 512u);
    check_loaded(b);
    memset(flash,0,sizeof(flash));
    uint8_t model[8]={1,0,114,5,75,31,155,107},copy[8];
    assert(sky_vision_save(a) && sky_model_save(model));
    check_loaded(a);
    assert(sky_vision_save(b) && sky_model_load(copy) && !memcmp(model,copy,8));
    check_loaded(b);
    flash[7]^=1;
    assert(!sky_model_load(copy) && !sky_vision_save(b));
    check_loaded(a);
    memset(flash, 0, sizeof(flash));
    uint32_t word;
    assert(!sky_timed_load(&word));
    assert(sky_vision_save(a) && sky_timed_save(1234u) && sky_model_save(model));
    unsigned used = programs;
    assert(sky_timed_save(1234u) && programs == used);
    assert(sky_timed_save(5678u) && sky_timed_load(&word) && word == 5678u);
    check_loaded(a);
    assert(sky_model_load(copy) && !memcmp(model,copy,8));
    cut_at = VSTORE_BASE + 4u * 16u + 8u;
    assert(!sky_timed_save(9000u) && sky_timed_load(&word) && word == 5678u);
    flash[15] ^= 1;
    assert(sky_timed_load(&word) && word == 1234u);
    puts("vision and timed store OK");
    return 0;
}
