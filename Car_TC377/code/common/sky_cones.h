#ifndef SKY_CONES_H
#define SKY_CONES_H
#include <stdint.h>
#include <string.h>

#define CONE_MAX 8
#define CONE_DEFAULT {0,0,128,6,80,25,165,115}
typedef struct { uint8_t x,y,w,h; } cone_box_t;
static inline int cone_valid(const uint8_t *p)
{
    return p[0]<=1 && p[1]<=2 && p[2] && p[2]<255 &&
        p[3]>=4 && p[3]<=70 && p[4]>=p[3] && p[4]<=80 &&
        p[5]>=10 && p[5]<=200 && p[6]>=p[5] && p[6]<=220 &&
        p[7]>=90 && p[7]<=240;
}

#ifdef SKY_CONE_IMPLEMENTATION
#include "sky_cone_windows.inc"
/* One caller per process/core. Padded mask makes eight-neighbour visits bounded. */
#if defined(__TASKING__)
#pragma section farbss "bss_cpu1"
#endif
static uint8_t cone_mask[190*82];
static uint16_t cone_fifo[188*80];
#if defined(__TASKING__)
#pragma section farbss restore
#endif
static unsigned cone_detect(const uint8_t *src,const uint8_t *p,cone_box_t *out)
{
    static const int offsets[]={-191,-190,-189,-1,1,189,190,191};
    unsigned count=0;
    if (!p[0] || !cone_valid(p)) { return 0; }
    if (p[1]==2) { return cone_windows(src,p,out); }
    for (int y=1;y<=80;y++)
    {
        for (int x=1;x<=188;x++,src++)
        {
            cone_mask[y*190+x]=(uint8_t)(p[1] ? *src<=p[2] : *src>=p[2]);
        }
    }
    /* Bridge narrow horizontal reflective stripes. */
    for (int i=191;i<190*77;i++)
    {
        if (!cone_mask[i] || cone_mask[i+190]) { continue; }
        for (int d=2;d<=4;d++)
        {
            if (!cone_mask[i+d*190]) { continue; }
            for (int j=1;j<d;j++) { cone_mask[i+j*190]=1; }
            break;
        }
    }
    for (int i=191;i<=80*190+188;i++)
    {
        if (!cone_mask[i]) { continue; }
        int l=188,r=1,t=i/190,b=t,n=1;
        cone_mask[i]=0;
        cone_fifo[0]=(uint16_t)i;
        for (int k=0;k<n;k++)
        {
            int v=cone_fifo[k], y=v/190, x=v%190;
            if (x<l) { l=x; }
            if (x>r) { r=x; }
            if (y>b) { b=y; }
            for (int j=0;j<8;j++)
            {
                int a=v+offsets[j];
                if (cone_mask[a]) { cone_mask[a]=0; cone_fifo[n++]=(uint16_t)a; }
            }
        }
        int w=r-l+1,h=b-t+1;
        if (w<3 || h<p[3] || h>p[4] || w*100<h*p[5] || w*100>h*p[6] ||
            n*100<22*w*h || n*100>94*w*h) { continue; }
        int top=0,bottom=0;
        for (int k=0;k<n;k++)
        {
            int y=cone_fifo[k]/190;
            if (y<t+h/2) { top++; }
            if (y>b-h/2) { bottom++; }
        }
        if (!top || bottom*100<top*p[7]) { continue; }
        unsigned slot=count;
        while (slot && out[slot-1].h<h)
        {
            if (slot<CONE_MAX) { out[slot]=out[slot-1]; }
            slot--;
        }
        if (slot<CONE_MAX)
        {
            out[slot]=(cone_box_t){(uint8_t)(l-1),(uint8_t)(t-1),(uint8_t)w,(uint8_t)h};
            if (count<CONE_MAX) { count++; }
        }
    }
    return count;
}
#endif
#endif
