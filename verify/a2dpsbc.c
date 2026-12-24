#include "random.h"
#include "sbc.h"
#include "a2dpsbc.h"

int main(void)
{
    sbc_t enc, dec;
    int16_t l[128], r[128];
    uint8_t packet[513] = {1}, frag[513];
    a2dpsbc_state_t st;
    a2dpsbc_out_t out;
    a2dpsbc_init(&st);
    unsigned n = 0;
    for (unsigned i = 0; i < CASES; ++i) {
        if (i%256 == 0) {
            sbc_reset(&enc);
            sbc_reset(&dec);
            struct sbc_frame frame = {false,SBC_FREQ_48K,SBC_MODE_DUAL_CHANNEL,
                                      rnd()%2,4+4*(int)(rnd()%4),rnd()%2 ? 4 : 8,
                                      2+(int)(rnd()%48)}, got;
            for (int j = 0; j < 128; j++) {
                l[j] = rnd();
                r[j] = rnd();
            }
            n = sbc_get_frame_size(&frame);
            assert(n && n <= 512);
            assert(!sbc_encode(&enc,l,1,r,1,&frame,packet+1,n));
            assert(!sbc_decode(&dec,packet+1,n,&got,l,1,r,1));
            assert(got.mode == frame.mode && got.bitpool == frame.bitpool);
        }
        for (unsigned j = 13; j <= n; ++j) packet[j] = rnd();
        assert(!a2dpsbc_unpack(&st,i,packet,n+1,&out));
        assert(out.count == 1 && out.frames[0].len == n);
        unsigned cut = 1 + rnd()%(n-1);
        frag[0] = 0xc2;
        memcpy(frag+1,packet+1,cut);
        assert(a2dpsbc_unpack(&st,i,frag,cut+1,&out) == A2DPSBC_MORE);
        frag[0] = 0xa1;
        memcpy(frag+1,packet+1+cut,n-cut);
        assert(!a2dpsbc_unpack(&st,i+1,frag,n-cut+1,&out));
        assert(!memcmp(out.frames[0].data,packet+1,n));
        packet[4] ^= 1;
        assert(a2dpsbc_unpack(&st,i,packet,n+1,&out) == A2DPSBC_ERR_CRC);
        packet[4] ^= 1;
    }
    printf("a2dpsbc: %u packets, %u reassemblies, %u crc rejects, %u dual codec pairs\n",
           CASES,st.stats.frags_ok,st.stats.err_crc,CASES/256);
}
