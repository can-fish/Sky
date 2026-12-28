#define SKY_CONE_IMPLEMENTATION
#include "../../Car_TC377/code/common/sky_cones.h"
__declspec(dllexport) int detect_cones(const uint8_t *raw,const uint8_t *params,uint8_t *data)
{
    cone_box_t boxes[CONE_MAX];
    unsigned n=cone_detect(raw,params,boxes);
    for (unsigned i=0;i<n;i++)
    {
        *data++=boxes[i].x; *data++=boxes[i].y;
        *data++=boxes[i].w; *data++=boxes[i].h;
    }
    return (int)n;
}
