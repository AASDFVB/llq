#include "follower.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
int main(void) {
    const float old_offset[2] = {-0.278997f, 0.132500f};
    const unsigned indices[2] = {0, 2};
    for (unsigned k=0;k<2;++k) {
        const axis_config_t *c=&axis_config[indices[k]];
        assert(c->ratio==2.0f);
        assert(c->direction==(k==0 ? -1.0f : 1.0f));
        const float raw_zero=-old_offset[k];
        assert(fabsf(raw_zero/(c->direction*c->ratio)+c->offset)<1e-6f);
        const float target=.2f;
        const float raw=c->direction*c->ratio*(target-c->offset);
        assert(fabsf(raw/(c->direction*c->ratio)+c->offset-target)<1e-6f);
        assert(fabsf((raw-raw_zero)-(k==0 ? -.4f : .4f))<1e-6f);
    }
    puts("j0 direction reversed, j0/j2 motor:joint=2:1, raw zeros preserved PASS");
}
