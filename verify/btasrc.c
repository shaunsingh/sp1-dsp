#include "random.h"
#include "btasrc.h"
#include "btphase.h"
#include "btrate.h"

int main(void)
{
    btrate pi = {0};
    assert(btrate_tick(&pi,44100,8820,false) == 3946001203ULL);
    assert(btrate_tick(&pi,48000,8820,false) == 4294967296ULL);
    btrate_tick(&pi,48000,8920,false);
    float saved = pi.integral;
    assert(saved > 0 && saved < 1);
    btrate_tick(&pi,48000,0,true);
    assert(saved == pi.integral);
    btrate_tick(&pi,48000,18000,false);
    assert(pi.ppm == 500);
    btrate_tick(&pi,48000,0,false);
    btrate_tick(&pi,48000,0,false);
    assert(pi.ppm == -500);

    enum { cap = 97, h = SP1_BTASRC_TAPS-1 };
    int16_t ring[2][cap], src[2][cap+h] = {0};
    btasrc s = {.plane = {ring[0],ring[1]}, .capacity = cap, .phase = UINT32_MAX};
    uint64_t pos = s.phase;
    float dst[128];
    unsigned total = 0;
    assert(!btasrc_pull(&s,4294967296ULL,dst,1));
    for (unsigned i = 0; i < 8192; i++) {
        unsigned have = s.level;
        for (unsigned j = have+h; j < cap+h; j++) {
            src[0][j] = rnd();
            src[1][j] = rnd();
        }
        assert(btasrc_push(&s,src[0]+h+have,src[1]+h+have,cap-have) == cap-have);
        uint64_t step = btrate_tick(&pi,i%2 ? 44100 : 48000,rnd()%17641,false);
        unsigned n = 1+rnd()%64;
        assert(btasrc_pull(&s,step,dst,n) == n);
        for (unsigned k = 0; k < n; k++, pos += step) {
            unsigned row = (pos >> 25)&127;
            for (unsigned c = 0; c < 2; c++) {
                int64_t a = 0, b = 0;
                for (unsigned j = 0; j <= h; j++) {
                    int sample = src[c][(pos >> 32)+j];
                    a += sample * sp1_btasrc_q15[row][j];
                    b += sample * sp1_btasrc_q15[row+1][j];
                }
                float x = (float)a, y = (float)b;
                volatile float delta = (y-x) * ((pos%33554432)*0x1p-25f);
                float ref = (x+delta)*0x1p-30f*1.25f;
                assert(!memcmp(&ref,dst+2*k+c,sizeof ref));
            }
        }
        total += n;
        unsigned used = pos >> 32;
        assert(s.level == cap-used && s.phase == (uint32_t)pos);
        pos = (uint32_t)pos;
        for (unsigned c = 0; c < 2; c++)
            memmove(src[c],src[c]+used,(h+cap-used)*sizeof(int16_t));
    }
    printf("btasrc: %d taps, 8192 blocks, %u matching float words\n",
           SP1_BTASRC_TAPS,2*total);
}
