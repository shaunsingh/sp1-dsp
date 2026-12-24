#include "random.h"
#include "latm.h"
#include "btv2.h"

static void wire(void)
{
    uint8_t f[BTV2_MAX_FRAME_LEN], *p = f + 14;
    btv2_hdr_t h;
    const btv2_hdr_t v[] = {
        {2,1,2,1,0,0,0,0xc468},
        {2,1,2,0,42,0x12345678,115,0xa7e1},
        {2,2,1,3,65535,0xabcdef01,663,0xe248},
        {2,2,1,4,1024,UINT32_MAX,1536,0x3bd2}
    };
    const int mul[] = {0,37,53,19}, add[] = {0,156,7,165};
    assert(btv2_crc16_update(65535,(const uint8_t *)"123456789",9) == 0x29b1);
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < v[i].len; ++j) p[j] = j*mul[i]+add[i];
        btv2_encode_hdr(f,v+i,p);
        assert(!btv2_decode_hdr(f,v[i].len+14,&h) && h.crc16 == v[i].crc16);
    }
    for (unsigned i = 0; i < CASES; ++i) {
        btv2_hdr_t a = {2,1+rnd()%2,1+rnd()%2,rnd()%8,rnd(),rnd(),
                        rnd()%(i%64 ? 64 : 1537),0};
        for (int j = 0; j < a.len; ++j) p[j] = rnd();
        btv2_encode_hdr(f,&a,p);
        assert(!btv2_decode_hdr(f,a.len+14,&h) && h.seq16 == a.seq16 &&
               h.ts32 == a.ts32 && h.len == a.len && h.codec == a.codec &&
               h.flags == a.flags && h.rate_id == a.rate_id);
        f[rnd()%(a.len+14)] ^= 1u << (rnd()%8);
        assert(btv2_decode_hdr(f,a.len+14,&h));
    }
    printf("btv2: 5 vectors, %u round trips and %u single-bit rejects\n",CASES,CASES);
}

static void put(uint8_t *p, unsigned *pos, unsigned x, int bits)
{
    while (bits--) {
        p[*pos/8] |= ((x >> bits)&1) << (7-*pos%8);
        ++*pos;
    }
}

int main(void)
{
    wire();
    latm_state_t st;
    latm_init(&st);
    latm_out_t out;
    uint8_t pkt[1600], data[1536], decoded[1536];
    for (unsigned i = 0; i < CASES; ++i) {
        unsigned len = 1+rnd()%(i%64 ? 64 : 1536);
        unsigned rate = 3+rnd()%2, ch = 1+rnd()%2, pos = 96;
        memset(pkt,0,sizeof pkt);
        pkt[0] = 0x80;
        pkt[1] = 0xe0;
        pkt[2] = i >> 8;
        pkt[3] = i;
        if (i%2) put(pkt,&pos,1,1);
        else {
            put(pkt,&pos,0x2000,16);
            put(pkt,&pos,(2<<11)|(rate<<7)|(ch<<3),16);
            put(pkt,&pos,255<<2,13);
        }
        for (unsigned k = len; k >= 255; k -= 255) put(pkt,&pos,255,8);
        put(pkt,&pos,len%255,8);
        for (unsigned j = 0; j < len; j++) {
            data[j] = rnd();
            put(pkt,&pos,data[j],8);
        }
        size_t n = (pos+7)/8;
        assert(!latm_depacketize_rtp(&st,pkt,n,decoded,len,&out));
        assert(out.total_bytes == len && !memcmp(data,decoded,len));
        assert(out.rtp_marker && out.rtp_seq == (uint16_t)i);
        if (!(i%2)) assert(out.cfg.channels == ch &&
                           out.cfg.sample_rate_hz == (rate == 3 ? 48000u : 44100u));
        assert(latm_depacketize_rtp(&st,pkt,n-1,decoded,len,&out) < 0);
    }
    printf("latm: %u rtp round trips and %u truncations\n",st.stats.ok,CASES);
}
