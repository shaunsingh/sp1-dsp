#include "random.h"
#include "btasrc.h"
#include "btphase.h"
#include "btrate.h"

int main(void)
{
    btrate pi = {0};
    assert(btrate_tick(&pi,44100,BTRATE_TARGET,false) == 3946001203ULL);
    assert(btrate_tick(&pi,48000,BTRATE_TARGET,false) == 4294967296ULL);
    // 5 ms either way is left alone
    for (int i = 0; i < 400; i++) btrate_tick(&pi,48000,i < 200 ? BTRATE_TARGET+215 : BTRATE_TARGET-215,false);
    assert(!pi.ppm && !pi.integral);
    pi = (btrate){0};
    // 25 ms ask for little, 90 ms for all there is
    for (int i = 0; i < 40; i++) btrate_tick(&pi,48000,BTRATE_TARGET+1100,false);
    float saved = pi.integral;
    assert(saved > 0 && saved < 10 && pi.ppm > 150 && pi.ppm < 200);
    btrate_tick(&pi,48000,0,true);
    assert(saved == pi.integral);
    for (int i = 0; i < 12; i++) btrate_tick(&pi,48000,BTRATE_TARGET+9180,false);
    assert(pi.ppm == 500);
    for (int i = 0; i < 24; i++) btrate_tick(&pi,48000,0,false);
    assert(pi.ppm == -500);
    // a queue drained by 220 us every second pulls the rate there and stays
    double level = BTRATE_TARGET;
    pi = (btrate){0};
    float top = 0;
    for (int i = 0; i < 4*1800; i++) {
        btrate_tick(&pi,44100,(uint32_t)level,false);
        level -= 0.011025 * (220 + pi.ppm);
        if (-pi.ppm > top) top = -pi.ppm;
    }
    assert(pi.ppm > -235 && pi.ppm < -205 && level > BTRATE_TARGET-440 && level < BTRATE_TARGET+440 && top < 265);
    pi = (btrate){0};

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
        uint64_t step = btrate_tick(&pi,i%2 ? 44100 : 48000,rnd()%(2*BTRATE_TARGET+1),false);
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
