/* Included by sky_workers.c. CPU2 is the only owner of UART0 and tuning. */
#include "code/bsp/sky_uart.h"
#include "code/bsp/sky_vision_store.h"
#include "code/bsp/sky_key.h"
#include <string.h>
#include "code/common/sky_cones.h"

enum { SV_INFO=1, SV_SET, SV_SAVE, SV_WRITE, SV_CLEAR, SV_SNAP, SV_READ, SV_DEFAULTS, SV_MODEL, SV_APPLY, SV_STORE_MODEL, SV_FRAME, SV_FIELD, SV_TRACK };
enum { SV_OK, SV_BAD, SV_LOCKED, SV_ORDER, SV_BUSY, SV_NO_FRAME, SV_FLASH };
#if defined(__TASKING__)
#pragma section farbss "bss_cpu2"
#endif
static struct {
    uint8_t rx[490], tx[490];
    uint16_t used, sent, length, transfer;
    uint32_t last, activity, image_id, shot, shot_time, rx_empty_us;
    uint8_t rx_empty;
    uint8_t session, part, testing;
    uint8_t streaming, format, threshold;
    uint16_t offset, size, crc;
} sv;
#if defined(__TASKING__)
#pragma section farbss restore
#endif

static uint16_t sv16(const uint8_t *p) { return p[0] | ((uint16_t)p[1]<<8); }
static void sv_put(uint8_t *p, uint32_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); }
static uint16_t sv_extend(uint16_t c, const uint8_t *p, unsigned n)
{
    while (n--)
    {
        c ^= (uint16_t)*p++ << 8;
        for (unsigned j=0; j<8; j++)
        {
            c=(uint16_t)((c<<1) ^ ((c & 0x8000u) ? 0x1021u : 0u));
        }
    }
    return c;
}
static uint16_t sv_crc(const uint8_t *p, unsigned n) { return sv_extend(0xffffu,p,n); }

static void sv_response(uint8_t result, unsigned extra)
{
    uint8_t *t=sv.tx;
    t[0]=0x53; t[1]=0x56; t[2]=sv.rx[2] | 0x80u; t[3]=sv.rx[3];
    sv_put(t+4,extra+1u);
    t[6]=result;
    sv_put(t+7+extra,sv_crc(t,7+extra));
    sv.sent=0;
    sv.length=(uint16_t)(9+extra);
}

static const uint8_t limits[4]={2,200,200,255};
static const uint8_t defaults[4]=SV_DEFAULT;
static uint8_t sv_valid(const uint8_t *p)
{
    for (unsigned i=0;i<4;i++) { if (p[i]>limits[i]) { return 0; } }
    return 1;
}

static void sv_init(sky_worker_t *w)
{
    memset(&sv,0,sizeof(sv));
    sky_tuning_t *v=&w->tune;
    *v=(sky_tuning_t){ .param=SV_DEFAULT, .model=CONE_DEFAULT };
    uint8_t model[8];
    if (sky_model_load(model) && cone_valid(model)) { memcpy(v->model,model,8); }
    uint8_t data[4];
    if (sky_vision_load(data) && sv_valid(data))
    {
        memcpy(v->param,data,4);
        v->save=1;
    }
}

static uint8_t sv_save(sky_tuning_t *v)
{
    v->save=sky_vision_save(v->param) ? 1u : 2u;
    return v->save==1u ? SV_OK : SV_FLASH;
}

static uint8_t sv_allowed(const sky_worker_t *w)
{
    return (w->menu.page==UI_CAMERA || w->menu.page==UI_VISION) &&
           w->view.menu.enabled && w->view.app==SKY_APP_STANDBY &&
           w->view.motor.state==SKY_BLDC_IDLE && !w->view.trial.active;
}

void sky_vision_key(sky_worker_t *w, uint8_t key)
{
    if (!sv_allowed(w)) { return; }
    uint8_t i=w->menu.field;
    sky_tuning_t *v=&w->tune;
    if (key==SKY_KEY_RIGHT) { w->menu.field=(i+1u)%6u; return; }
    if (key!=SKY_KEY_DRIVE && key!=SKY_KEY_LEFT) { return; }
    if (i==4u) { if (key==SKY_KEY_DRIVE) { sv_save(v); } return; }
    if (i==5u) { v->replay=0; sv.part=0; return; }
    int n=v->param[i]+(key==SKY_KEY_DRIVE ? 1 : -1);
    if (n>=0 && n<=limits[i]) { v->param[i]=(uint8_t)n; v->save=0; }
}

/* Version 1, little endian words. Each sensor retains its own sample time.
 * GPS belongs to CPU2, other observations come from one CPU0 snapshot. */
#define SV_META_BYTES (24u*4u)
static void sv_meta(uint8_t *dst, const sky_worker_t *w, uint32_t now, uint32_t camera_us)
{
    const sky_gps_t *g=&w->out.gps;
    const sky_gps_fix_t *f=&g->fix;
    const sky_bench_t *b=&w->view;
    unsigned fix=g->state==SKY_GPS_OK && f->valid &&
                 now-g->t_sample_us<=SKY_GPS_TIMEOUT_MS*1000u;
    unsigned flags=fix | ((fix && f->speed_valid)<<1) | ((fix && f->course_valid)<<2) |
                   (!!b->attitude.valid<<3) | (!!b->heading.valid<<4) | (!!b->feedback.valid<<5);
    const uint32_t words[24]={
        1, camera_us, now, b->report_us, flags, g->state, g->rx_bytes, g->seq,
        g->t_sample_us, f->utc_ms, (uint32_t)f->lat_e7, (uint32_t)f->lon_e7,
        f->satellites, f->quality, f->speed_mm_s, f->course_cdeg,
        b->attitude.t_sample_us, (uint32_t)b->attitude.yaw_cdeg, b->attitude.yaw_ref,
        b->heading.t_sample_us, b->heading.heading_cdeg, b->feedback.t_sample_us,
        b->feedback.rpm, b->feedback.direction
    };
    for (unsigned i=0;i<24;i++) {
        sv_put(dst+4*i,words[i]); sv_put(dst+4*i+2,words[i]>>16);
    }
}

/* Command 15. Versioned map snapshot. Reads never change drive permissions. */
static void survey_command(sky_worker_t *w, uint32_t now, const uint8_t *p, unsigned n, uint8_t *out)
{
    sky_survey_t *s = &w->survey;
    sky_map_t *m = &s->map;
    const sky_bench_t *b = &w->view;
    if (!b->menu.enabled || now-b->report_us >= 30000u) { sv_response(SV_LOCKED,0); return; }
    uint8_t idle = b->app == SKY_APP_STANDBY && b->motor.state == SKY_BLDC_IDLE && !b->trial.active;
    if (n) {
        if (!idle) { sv_response(SV_LOCKED,0); return; }
        if (n != 6 || (p[0]!=1 && p[0]!=2) || p[1]>=MARK_TYPES ||
            s->revision != (sv16(p+2) | ((uint32_t)sv16(p+4)<<16))) {
            sv_response(SV_BAD,0); return;
        }
        if (p[0]==1 && (m->state==MAP_COLLECT || m->state==MAP_CONFIRM)) {
            sv_response(SV_BUSY,0); return;
        }
        sky_survey_action(s,p[0],p[1],now);
    }
    const sky_odometry_t *o = &b->odometry;
    const uint32_t continuous = o->valid && o->continuity;
    uint32_t words[] = {1,s->revision,idle,m->state,m->samples,m->selected,m->live,
        s->origin.lat,s->origin.lon,m->car.east,m->car.north,m->near_id,m->near_mm,
        o->segment,continuous,o->mm_per_turn>0,(int32_t)o->x_mm,(int32_t)o->y_mm,
        (uint32_t)o->travel_mm,(int32_t)(o->turns*100.0f),m->count};
    unsigned at = 0;
    for (unsigned i=0;i<sizeof(words)/sizeof(words[0]);++i) {
        sv_put(out+at,words[i]); sv_put(out+at+2,words[i]>>16); at+=4;
    }
    for (unsigned i=0;i<m->count;++i) {
        const sky_mark_t *k=&m->mark[i];
        out[at++]=k->type;
        sv_put(out+at,k->east); sv_put(out+at+2,(uint32_t)k->east>>16);
        sv_put(out+at+4,k->north); sv_put(out+at+6,(uint32_t)k->north>>16);
        at+=8;
    }
    sv_response(SV_OK,at);
}

/* Survey v2, separate from legacy op 15 and the motor driver interface.
 * Explicit little-endian encoding; no ABI-dependent structs on UART. */
#define SV_MAP_V2 16u
#define SV_CAMERA_DIAG 17u
#define SV_CAMERA_TEST 18u
#define SV_CAMERA_DMA 19u
#define SV_CAMERA_LCD 20u
#define SV_CAMERA_PREVIEW 21u
#define SV_CAMERA_PROFILE 22u
#define SV_CAMERA_CAPTURE 23u
#define MAP_WORDS 24u
#define REGION_BYTES 24u
static uint32_t sv32(const uint8_t *p) { return sv16(p)|((uint32_t)sv16(p+2)<<16); }
static void sv_put32(uint8_t *p, uint32_t v) { sv_put(p,v); sv_put(p+2,v>>16); }

static void region_pack(uint8_t *p, const sky_project_region_t *r)
{
    sv_put32(p,r->entry.lat); sv_put32(p+4,r->entry.lon);
    sv_put32(p+8,r->exit.lat); sv_put32(p+12,r->exit.lon);
    sv_put(p+16,r->id); sv_put(p+18,r->tolerance_mm); sv_put(p+20,r->spread_mm);
    p[22]=r->type; p[23]=r->has_exit;
}

static sky_project_region_t region_read(const uint8_t *p)
{
    return (sky_project_region_t){
        .entry={(int32_t)sv32(p),(int32_t)sv32(p+4)},
        .exit={(int32_t)sv32(p+8),(int32_t)sv32(p+12)},
        .id=sv16(p+16),.tolerance_mm=sv16(p+18),.spread_mm=sv16(p+20),
        .type=p[22],.has_exit=p[23] };
}

static void survey_v2(sky_worker_t *w, uint32_t now, const uint8_t *p, unsigned n, uint8_t *out)
{
    sky_survey_t *s=&w->survey;
    sky_map_t *m=&s->map;
    const sky_bench_t *b=&w->view;
    if (!b->menu.enabled || now-b->report_us>=30000u) { sv_response(SV_LOCKED,0); return; }
    uint8_t idle=b->app==SKY_APP_STANDBY && b->motor.state==SKY_BLDC_IDLE && !b->trial.active;
    if (n) {
        if (!idle) { sv_response(SV_LOCKED,0); return; }
        if (n<8u || sv32(p+4)!=s->revision) { sv_response(SV_BAD,0); return; }
        if (p[0]==SKY_MAP_CLEAR && n==8u) {
            sky_survey_action(s,SKY_MAP_CLEAR,0,now);
        } else if (p[0]==11u && p[1]<=SKY_MARKS && n==16u+REGION_BYTES*p[1]) {
            sky_project_region_t records[SKY_MARKS];
            for (unsigned i=0;i<p[1];++i) { records[i]=region_read(p+16u+REGION_BYTES*i); }
            if (!sky_survey_load(s,(sky_point_t){(int32_t)sv32(p+8),(int32_t)sv32(p+12)},records,p[1])) {
                sv_response(SV_BAD,0);
                return;
            }
        } else if (n!=8u || !sky_survey_edit(s,(sky_map_action_t)p[0],p[1],sv16(p+2),now)) {
            sv_response(m->state==MAP_COLLECT ? SV_BUSY : SV_BAD,0);
            return;
        }
    }

    const sky_vehicle_pose_t *v=&b->pose.out;
    uint8_t same=b->map_origin.valid && s->origin_valid && b->map_origin.generation==s->origin_epoch;
    uint32_t flags=(idle?1u:0u)|(m->live?2u:0u)|(s->origin_valid?4u:0u)|
        ((same && v->position_valid && v->frame==SKY_POSE_FRAME_MAP)?8u:0u)|
        ((same && v->odom_map_valid)?16u:0u)|(v->residual_valid?32u:0u);
    uint32_t words[MAP_WORDS]={2,s->revision,flags,m->state,m->samples,m->selected,m->count,
        s->origin.lat,s->origin.lon,m->car.east,m->car.north,v->state,v->reason,v->gps_reason,
        (int32_t)v->x_mm,(int32_t)v->y_mm,(int32_t)v->odom_e_mm,(int32_t)v->odom_n_mm,
        v->frame==SKY_POSE_FRAME_MAP ? (uint32_t)(v->yaw_deg*100.f) : UINT32_MAX,
        v->gps_age_us,(uint32_t)v->residual_mm,(uint32_t)v->travel_mm,v->seq,s->origin_epoch};
    unsigned at=0;
    for (unsigned i=0;i<MAP_WORDS;++i) { sv_put32(out+at,words[i]); at+=4; }
    for (unsigned i=0;i<m->count;++i) { region_pack(out+at,&s->project[i]); at+=REGION_BYTES; }
    sv_response(SV_OK,at);
}

static uint8_t sv_test_allowed(const sky_worker_t *w, uint32_t now)
{
    return sv_allowed(w) && w->menu.page==UI_CAMERA && !w->tune.replay &&
           now-w->view.report_us<30000u;
}

static void sv_test_stop(void)
{
    sv.testing=0;
    sky_store_release(&g_sky_images.test_mode,0u);
}

static void sv_command(sky_worker_t *w, uint32_t now)
{
    sky_images_t *m=&g_sky_images;
    sky_tuning_t *v=&w->tune;
    uint8_t op=sv.rx[2], *p=sv.rx+6, *out=sv.tx+7;
    unsigned n=sv16(sv.rx+4);
    uint8_t ok=sv_allowed(w) && now-w->view.report_us<30000u;
    uint8_t is_test=op==SV_CAMERA_TEST || op==SV_CAMERA_DMA || op==SV_CAMERA_LCD;
    uint8_t is_profile=op==SV_CAMERA_PROFILE || op==SV_CAMERA_CAPTURE;
    uint8_t is_diag=op==SV_CAMERA_DIAG || op==SV_CAMERA_PREVIEW || is_profile;
    if (sv.testing && !is_test && !is_diag) { sv_test_stop(); }
    if (op==SV_INFO && !n)
    {
        out[0]=1; out[1]=w->menu.page; out[2]=ok;
        memcpy(out+3,v->param,4); out[7]=v->save;
        sv_put(out+8,v->replay);
        sv_put(out+10,sky_load_acquire(&m->displayed));
        sv_response(SV_OK,12); return;
    }
    if (op==15u) { survey_command(w,now,p,n,out); return; }
    if (op==SV_MAP_V2) { survey_v2(w,now,p,n,out); return; }
    if (!ok) { sv_response(SV_LOCKED,0); return; }
    if (is_profile && !sv_test_allowed(w,now)) { sv_response(SV_LOCKED,0); return; }
    /* 18 retains its old range and layout. 19 takes a bank index above
     * the two load flags, never an address supplied by the client. */
    /* Command 20 uses only the upper nibble, always on DSPR1. */
    if (is_test && (n!=1u || (op==SV_CAMERA_LCD ?
            ((p[0]&0x0fu)!=0u || (p[0]&SV_LCD_RATE_MASK)==SV_LCD_RATE_MASK) :
            (p[0] >> SV_TEST_BANK_SHIFT) >= (op==SV_CAMERA_DMA ? SV_TEST_BANKS : 1u)))) {
        sv_test_stop(); sv_response(SV_BAD,0); return;
    }
    if ((is_diag && !n) || is_test) {
        if (m->diag_request!=sky_load_acquire(&m->diag_ready)) {
            sv_response(SV_BUSY,0); return;
        }
        if (is_test) {
            if (!sv_test_allowed(w,now)) { sv_test_stop(); sv_response(SV_LOCKED,0); return; }
            sv.testing=p[0];
            m->test_us=now;
            sky_store_release(&m->test_mode,sv.testing);
        }
        sky_store_release(&m->diag_request,m->diag_request+1u);
        sv.streaming=2u;
        return;
    }
    if (op==SV_TRACK && !n) {
        sv_meta(out,w,now,0); sv_response(SV_OK,SV_META_BYTES); return;
    }
    if (op==SV_MODEL && !n) { memcpy(out,v->model,8); sv_response(SV_OK,8); return; }
    if (op==SV_APPLY && n==8 && cone_valid(p)) { memcpy(v->model,p,8); }
    else if (op==SV_STORE_MODEL && n==8 && !memcmp(v->model,p,8))
    {
        sv_response(sky_model_save(p) ? SV_OK : SV_FLASH,0); return;
    }
    else if (op==SV_SET && n==2 && p[0]<4 && p[1]<=limits[p[0]])
    {
        v->param[p[0]]=p[1]; v->save=0;
    }
    else if (op==SV_DEFAULTS && !n) { memcpy(v->param,defaults,4); v->save=0; }
    else if (op==SV_SAVE && n==4 && !memcmp(p,v->param,4))
    {
        sv_response(sv_save(v),0); return;
    }
    else if (op==SV_CLEAR && !n) { v->replay=0; sv.part=0; }
    else if (op==SV_WRITE && n==SV_CHUNK+3u)
    {
        uint16_t id=sv16(p);
        if (!id || p[2]>=32u) { sv_response(SV_BAD,0); return; }
        if (sky_load_acquire(&m->consumed)!=m->posted) { sv_response(SV_BUSY,0); return; }
        if (!p[2]) { sv.part=0; sv.transfer=id; }
        if (sv.transfer!=id || p[2]!=sv.part) { sv_response(SV_ORDER,0); return; }
        memcpy(m->down+SV_CHUNK*sv.part,p+3,SV_CHUNK);
        if (++sv.part==32u)
        {
            sv.part=0;
            if (!(++sv.image_id & 0xffffu)) { ++sv.image_id; }
            v->replay=sv.image_id;
            sky_store_release(&m->posted,sv.image_id);
            sv_put(out,sv.image_id); sv_response(SV_OK,2); return;
        }
    }
    else if ((op==SV_SNAP && !n) || (op==SV_FRAME && n==2 && p[0]<=2) || (op==SV_FIELD && !n))
    {
        if (v->replay) { sv_response(SV_LOCKED,0); return; }
        if (m->request!=sky_load_acquire(&m->captured)) { sv_response(SV_BUSY,0); return; }
        if (!(++sv.shot & 0xffffu)) { ++sv.shot; }
        sv.shot_time=now;
        sky_store_release(&m->request,sv.shot);
        if (op!=SV_SNAP)
        {
            sv.streaming=1; sv.format=op==SV_FIELD ? 0 : p[0]; sv.threshold=op==SV_FIELD ? 0 : p[1];
            sv.offset=0;
            sv.size=(uint16_t)(SV_BYTES >> (sv.format==0 ? 0 : sv.format==1 ? 2 : 3));
            return;
        }
        sv_put(out,sv.shot); sv_response(SV_OK,2); return;
    }
    else if (op==SV_READ && n==3 && sv.shot && sv16(p)==(uint16_t)sv.shot && p[2]<32u)
    {
        if (sky_load_acquire(&m->captured)!=sv.shot)
        {
            sv_response(now-sv.shot_time>500000u ? SV_NO_FRAME : SV_BUSY,0); return;
        }
        if (!m->camera_seq) { sv_response(SV_NO_FRAME,0); return; }
        memcpy(out,m->up+p[2]*SV_CHUNK,SV_CHUNK);
        sv_response(SV_OK,SV_CHUNK); return;
    }
    else { sv_response(SV_BAD,0); return; }
    sv_response(SV_OK,0);
}

/* A single response holds sequence, camera drop count, pixels and CRC.
 * The mailbox cannot be replaced until this response drains. Keep CPU2
 * available to other services by encoding only a short slice per poll. */
static void sv_frame_poll(sky_worker_t *w, uint32_t now)
{
    sky_images_t *m=&g_sky_images;
    uint8_t *t=sv.tx;
    if (!sv.offset)
    {
        if (!sv_allowed(w) || w->tune.replay || now-w->view.report_us>=30000u)
        {
            sv.streaming=0; sv_response(SV_LOCKED,0); return;
        }
        if (sky_load_acquire(&m->captured)!=sv.shot)
        {
            if (now-sv.shot_time<500000u) { return; }
            sv.streaming=0; sv_response(SV_NO_FRAME,0); return;
        }
        if (!m->camera_seq) { sv.streaming=0; sv_response(SV_NO_FRAME,0); return; }
        unsigned extra=sv.rx[2]==SV_FIELD ? SV_META_BYTES : 0u;
        t[0]='S'; t[1]='V'; t[2]=sv.rx[2]|0x80u; t[3]=sv.rx[3];
        sv_put(t+4,sv.size+9u+extra); t[6]=SV_OK;
        sv_put(t+7,m->camera_seq); sv_put(t+9,m->camera_seq>>16);
        sv_put(t+11,m->camera_dropped); sv_put(t+13,m->camera_dropped>>16);
        sv.crc=0xffffu;
        t+=15;
        if (extra) { sv_meta(t,w,now,m->camera_us); t+=extra; }
    }
    unsigned end=sv.offset+(sv.format==2 ? 16u : 64u);
    if (end>sv.size) { end=sv.size; }
    while (sv.offset<end)
    {
        unsigned i=sv.offset++;
        if (!sv.format) { *t++=m->up[i]; }
        else if (sv.format==1)
        {
            unsigned j=(i/94u)*376u+(i%94u)*2u;
            *t++=(uint8_t)((m->up[j]+m->up[j+1]+m->up[j+188]+m->up[j+189]+2u)/4u);
        }
        else
        {
            unsigned bits=0;
            for (unsigned b=0;b<8;b++) { bits=(bits<<1) | (m->up[8*i+b]>=sv.threshold); }
            *t++=(uint8_t)bits;
        }
    }
    sv.crc=sv_extend(sv.crc,sv.tx,(unsigned)(t-sv.tx));
    if (sv.offset==sv.size) { sv_put(t,sv.crc); t+=2; sv.streaming=0; }
    sv.sent=0; sv.length=(uint16_t)(t-sv.tx);
}

uint8_t sky_vision_poll(sky_worker_t *w, uint32_t now)
{
    if (sv.testing && (!w->debug.ready || !sv_test_allowed(w,now) ||
        now-g_sky_images.test_us>=SV_TEST_LEASE_US)) { sv_test_stop(); }
    if (!w->debug.ready) { return 0; }
    if (sv.session && now-sv.activity>3000000u)
    {
        sv.session=sv.part=sv.streaming=0; sv.length=sv.sent=0;
    }
    if (sv.sent<sv.length)
    {
        sv.sent+=sky_uart_try_write((const char *)sv.tx+sv.sent,sv.length-sv.sent);
        return 1;
    }
    if (sv.streaming==2u) {
        sky_images_t *m=&g_sky_images;
        if (!sv_allowed(w) || now-w->view.report_us>=30000u ||
            (sv.rx[2]!=SV_CAMERA_DIAG && sv.rx[2]!=SV_CAMERA_PREVIEW && !sv_test_allowed(w,now))) {
            sv_response(SV_LOCKED,0);
        } else if (sky_load_acquire(&m->diag_ready)==m->diag_request) {
            unsigned words=sv.rx[2]==SV_CAMERA_CAPTURE ? SV_CAPTURE_WORDS :
                           sv.rx[2]==SV_CAMERA_PROFILE ? SV_PROFILE_WORDS :
                           sv.rx[2]==SV_CAMERA_PREVIEW ? SV_PREVIEW_WORDS :
                           sv.rx[2]==SV_CAMERA_LCD ? SV_LCD_WORDS :
                           sv.rx[2]==SV_CAMERA_DMA ? SV_DMA_WORDS :
                           sv.rx[2]==SV_CAMERA_TEST ? SV_TEST_WORDS : SV_CAMERA_WORDS;
            for (unsigned i=0;i<words;++i) { sv_put32(sv.tx+7+4*i,m->diag[i]); }
            sv_response(SV_OK,4u*words);
        } else if (now-sv.activity<100000u) { return 1; }
        else { sv_test_stop(); sv_response(SV_NO_FRAME,0); }
        sv.streaming=0;
        return 1;
    }
    if (sv.streaming) { sv_frame_poll(w,now); return 1; }
    /* An idle poll otherwise reads several ASCLIN registers on every
     * CPU2 pass. At 921600 8N1, 24 us spans <3 bytes of a 16-byte FIFO.
     * Never delay reception mid-packet, UART output or active transfers. */
    if (!sv.used && sv.rx_empty && now-sv.rx_empty_us<24u) { return 0; }
    uint8_t data[16];
    int n=sky_uart_read(data);
    sv.rx_empty=n==0;
    if (sv.rx_empty) { sv.rx_empty_us=now; }
    if (n<0 || now-sv.last>150000u) { sv.used=0; }
    if (n<=0) { return 0; }
    sv.last=now;
    for (int i=0;i<n;i++)
    {
        uint8_t b=data[i];
        if (!sv.used && b!=0x53) { continue; }
        if (sv.used==1 && b!=0x56) { sv.used=(b==0x53); continue; }
        sv.rx[sv.used++]=b;
        if (sv.used<6) { continue; }
        unsigned len=sv16(sv.rx+4)+8u;
        if (len>sizeof(sv.rx)) { sv.used=0; continue; }
        if (sv.used==len)
        {
            sv.used=0;
            if (sv_crc(sv.rx,len-2)!=sv16(sv.rx+len-2)) { continue; }
            if (!sv.session && sv.rx[2]!=SV_INFO) { continue; }
            sv.session=1; sv.activity=now;
            sv_command(w,now);
            break;
        }
    }
    return 1;
}
