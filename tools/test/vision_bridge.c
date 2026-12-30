/* Test-only serial FIFO and LCD. The native GUI transport drives the firmware parser. */
#include "code/app/sky_workers.h"
#include "code/common/sky_shared.h"
#include "code/bsp/sky_mt9v03x.h"
#include "code/bsp/sky_st7789.h"
#include "code/app/sky_vision_link.inc"
#include "code/app/sky_camera_diag.h"

volatile sky_camera_diagnostics_t g_sky_camera;
sky_camera_stats_t g_sky_camera_stats;
uint8_t g_sky_camera_pixels[2][SV_BYTES+1];
static uint8_t input[512], output[SV_BYTES+128], saved[4], valid;
static unsigned in_len, pos, out_len, rx_polls;
static uint32_t now;
uint32_t sky_camera_clock_us(void) { return now++; }
static uint8_t test_mode;
static uint32_t loops;
static sky_worker_t board;
static uint8_t mock_parked=1u;
static uint16_t lcd[240][320];

void sky_bench_enable_timer(sky_bench_t *b) { (void)b; }
uint8_t sky_timed_save(uint32_t p) { (void)p; return 1; }
uint8_t sky_timed_load(uint32_t *p) { (void)p; return 0; }
uint8_t sky_model_load(uint8_t p[8]) { (void)p; return 0; }
uint8_t sky_model_save(const uint8_t p[8]) { (void)p; return 1; }
uint8_t sky_vision_load(uint8_t p[4]) { memcpy(p,saved,4); return valid; }
uint8_t sky_vision_save(const uint8_t p[4]) { memcpy(saved,p,4); return valid=1; }
int sky_uart_read(uint8_t data[16])
{
    ++rx_polls;
    unsigned n=in_len-pos;
    if (n>13) { n=13; }
    memcpy(data,input+pos,n); pos+=n;
    return (int)n;
}

uint16_t sky_uart_try_write(const char *p,uint16_t n)
{
    if (n>11) { n=11; }
    memcpy(output+out_len,p,n); out_len+=n; return n;
}

uint8_t sky_lcd_line(uint16_t x,uint16_t y,const uint16_t *p,unsigned n,uint8_t mode)
{
    (void)mode;
    memcpy(&lcd[y][x],p,n*2); return 1;
}

void init_board(void)
{
    board=(sky_worker_t){0};
    mock_parked=1u;
    board.menu.page=UI_CAMERA;
    board.view.app=SKY_APP_STANDBY;
    board.view.motor.state=SKY_BLDC_IDLE;
    board.view.menu.enabled=board.debug.ready=1;
    sv_init(&board);
}

/* Run before the first command. Probe the idle read interval across STM
 * wrap, then simulate a partial header which must be serviced immediately. */
int camera_idle_rx_test(void)
{
    rx_polls=0;
    sky_vision_poll(&board,UINT32_MAX-9u);
    sky_vision_poll(&board,13u);
    if (rx_polls!=1u) { return 0; }
    sky_vision_poll(&board,14u);
    if (rx_polls!=2u) { return 0; }
    sv.used=1;
    sv.last=14u;
    sky_vision_poll(&board,15u);
    sv_init(&board);
    return rx_polls==3u;
}
void simulate(int camera, int run)
{
    g_sky_camera.chip_id=camera ? 0x1324u : 0u;
    g_sky_camera_stats.timing_valid=camera!=0;
    g_sky_camera_stats.timing_mask=camera ? 0x1ffu : 0u;
    g_sky_camera_stats.timing_retried=camera ? 0x02u : 0u;
    g_sky_camera_stats.vblank_ab=0x002e002du;
    g_sky_camera_stats.auto_control=0x0103;
    g_sky_camera_stats.aec_limits=0x01e00001u;
    board.view.app=run ? SKY_APP_RUN : SKY_APP_STANDBY;
    g_sky_camera.status=camera ? SKY_CAMERA_FRAME_READY : SKY_CAMERA_NO_ACK;
    for (unsigned i=0;i<SV_BYTES;i++) { g_sky_camera_pixels[0][i]=(uint8_t)i; }
}

void simulate_fix(int valid)
{
    board.out.gps=(sky_gps_t){ .state=SKY_GPS_OK, .seq=3, .rx_bytes=312,
        .t_sample_us=now-(valid ? 0u : 2000000u),
        .fix={.valid=1,.lat_e7=-301234567,.lon_e7=1201234567,.satellites=8} };
    board.view.attitude.valid=1;
    board.view.gps=board.out.gps;
    board.view.attitude.yaw_cdeg=-123;
}

static void mock_menu(void)
{
    board.view.motion=(sky_motion_t){.state=mock_parked ? SKY_ODO_STATIONARY : SKY_ODO_CONTACT_UNKNOWN,.t_us=now,.ready=1};
    sky_menu_service(&board,now,0);
}

void survey_park(int parked) { mock_parked=parked!=0; mock_menu(); }

void survey_fix(int seq, int north)
{
    simulate_fix(1);
    board.view.gps.seq=seq;
    board.view.gps.fix.lat_e7+=north;
    mock_menu();
    now+=100000;
}

static void refresh(void)
{
    now+=80000;
    /* Model a completed frame only on refresh, not at command acceptance. */
    static const uint32_t bases[]={0x60008000u,0xB0010000u,0xB0020000u};
    g_sky_camera_stats.last_dma_base=bases[g_sky_camera_stats.requested_bank];
    g_sky_camera.t_capture_us=now;
    ++g_sky_camera_stats.fv_rises;
    ++g_sky_camera.seq;
    board.view.keys=0;
    mock_menu();
    for (int i=0;i<850;i++) { sky_display_poll_test(now,test_mode); }
}

uint8_t camera_test_advance(uint32_t us)
{
    now+=us;
    test_mode=sky_camera_diag_poll(now,++loops);
    return test_mode;
}

unsigned camera_requested_bank(void) { return g_sky_camera_stats.requested_bank; }

void press(int key)
{
    for (int i=0;i<50;i++)
    {
        board.view.keys=i<25 ? 0 : key;
        now+=1000;
        mock_menu();
    }
    refresh();
}

int exchange(const uint8_t *src,unsigned length,uint8_t *dst)
{
    if (length>sizeof(input)) { return -1; }
    pos=out_len=0; in_len=length;
    memcpy(input,src,length);
    for (int i=0;i<100;i++)
    {
        board.view.report_us=now;
        sky_vision_poll(&board,now);
        camera_test_advance(0);
        now+=100;
    }
    refresh();
    for (int i=0;i<5000 && (sv.streaming || sv.sent<sv.length);i++)
    {
        board.view.report_us=now;
        sky_vision_poll(&board,now);
        now+=10;
    }
    memcpy(dst,output,out_len);
    return (int)out_len;
}

void pixels(uint16_t *dst)
{
    for (unsigned i=0;i<80;i++) { memcpy(dst+188*i,&lcd[60+i][66],376); }
}
