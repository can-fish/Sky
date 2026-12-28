/* Window classifier. 8 x 12 normalized sample positions, Q8 tree scores. */
typedef struct { uint8_t a,b; int16_t value; uint8_t left,right; } sky_node_t;
#include "sky_cone_weights.inc"

static int cone_overlap(cone_box_t a, cone_box_t b)
{
    int x=a.x>b.x?a.x:b.x, y=a.y>b.y?a.y:b.y;
    int r=a.x+a.w<b.x+b.w?a.x+a.w:b.x+b.w;
    int d=a.y+a.h<b.y+b.h?a.y+a.h:b.y+b.h;
    int small=a.w*a.h<b.w*b.h?a.w*a.h:b.w*b.h;
    return r>x && d>y && (r-x)*(d-y)*2>small;
}

static int cone_score(const uint8_t *p, const uint16_t *offset)
{
    int score=CONE_BIAS;
    for (unsigned k=0;k<sizeof(cone_trees)/sizeof(cone_trees[0]);k++)
    {
        const sky_node_t *tree=cone_trees[k], *node=tree;
        while (node->left)
        {
            int delta=(int)p[offset[node->a]]-p[offset[node->b]];
            node=tree+(delta<=node->value ? node->left : node->right);
        }
        score+=node->value;
        if ((k==5 && score < -490) || (k==15 && score < -420) ||
            (k==31 && score < -300)) { return -32768; }
    }
    return score;
}

/* Resume between rows so CPU1 can service DMA and the UART mailbox. */
typedef struct {
    unsigned scale, count;
    int row, scores[CONE_MAX];
    uint16_t offset[96];
} sky_scan_t;

static int cone_scan_step(sky_scan_t *scan,const uint8_t *src,const uint8_t *params,cone_box_t *out)
{
    static const int heights[]={9,11,14,18,23,29,36,45,56,69,79};
    uint16_t *offset=scan->offset;
    int *scores=scan->scores;
    unsigned count=scan->count;
    while (scan->scale<2u*sizeof(heights)/sizeof(heights[0]))
    {
        int h=heights[scan->scale/2];
        int w=(h*((scan->scale&1u) ? 55 : 36)+50)/100;
        int dy=h/8<2?2:h/8,dx=w/4<2?2:w/4;
        int y=scan->row;
        if (h<params[3] || h>params[4] || y+h>80)
        {
            scan->scale++; scan->row=0;
            continue;
        }
        if (!y)
        {
            for (int j=0;j<96;j++)
            {
                offset[j]=(uint16_t)(((2*(j/8)+1)*h/24)*188+(2*(j%8)+1)*w/16);
            }
        }
        for (int x=0;x+w<=188;x+=dx)
        {
            int score=cone_score(src+188*y+x,offset);
            if (score<((int)params[2]-128)*16) { continue; }
            cone_box_t box={(uint8_t)x,(uint8_t)y,(uint8_t)w,(uint8_t)h};
            unsigned at=0;
            while (at<count && scores[at]>=score && !cone_overlap(out[at],box)) { ++at; }
            if (at==CONE_MAX || (at<count && scores[at]>=score)) { continue; }
            unsigned keep=at;
            for (unsigned k=at;k<count;k++)
            {
                if (cone_overlap(out[k],box)) { continue; }
                out[keep]=out[k]; scores[keep++]=scores[k];
            }
            count=keep<CONE_MAX?keep+1:CONE_MAX;
            for (unsigned k=count-1;k>at;k--) { out[k]=out[k-1]; scores[k]=scores[k-1]; }
            out[at]=box; scores[at]=score;
        }
        scan->count=count;
        scan->row+=dy;
        return 0;
    }
    return 1;
}

static unsigned cone_windows(const uint8_t *src,const uint8_t *params,cone_box_t *out)
{
    sky_scan_t scan={0};
    while (!cone_scan_step(&scan,src,params,out)) {}
    return scan.count;
}
