#include "random.h"
#include "cybtload.h"
#include "btv2.h"
#include "sha256.h"

#define sha sp1_sha256

static void real(const char *path)
{
    enum { room = 126976 };
    static uint8_t store[CYBT_HEADER+room+7];
    uint8_t *p = store + CYBT_HEADER;
    FILE *f = fopen(path,"rb");
    assert(f);
    const size_t n = fread(p,1,room+1,f);
    assert(n > 14 && n <= room && feof(f));
    fclose(f);
    size_t count, walk = 0;
    for (size_t at = 0; at < n; at += 3u + p[at+2]) walk++;
    assert(cybt_preflight(p,n,&count) && count == walk-1);
    btv2_wr_le32(store,CYBT_MAGIC);
    btv2_wr_le32(store+4,CYBT_FORMAT);
    btv2_wr_le32(store+8,(uint32_t)n);
    btv2_wr_le32(store+12,cybt_crc32(p,n));
    btv2_wr_le32(store+16,2);
    assert(sha(p,n,store+20));
    cybt_loader l;
    const uint8_t *rec;
    assert(cybt_begin(&l,store,n+CYBT_HEADER,2,sha));
    for (unsigned i = 0; i <= count; i++) {
        size_t len = cybt_next(&l,&rec);
        uint16_t op = i == count ? CYBT_LAUNCH : CYBT_WRITE;
        assert(len && btv2_rd_le16(rec) == op);
        assert(cybt_complete(&l,op,0) == (i == count ? CYBT_DONE : CYBT_READY));
    }
    printf("sp1-mid.hcd PASS bytes=%zu write=%zu launch=1 vector=%08x crc32=%08x sha256=",
           n,count,btv2_rd_le32(p+n-4),btv2_rd_le32(store+12));
    for (int i = 20; i < 52; ++i) printf("%02x",store[i]);
    puts("");
    for (unsigned i = 0; i < CYBT_HEADER; i++) {
        store[i] ^= 1;
        assert(!cybt_begin(&l,store,n+CYBT_HEADER,2,sha) && !cybt_next(&l,&rec));
        store[i] ^= 1;
    }
    assert(!cybt_begin(&l,store,n+CYBT_HEADER,2,NULL));
    assert(cybt_begin(&l,store,n+CYBT_HEADER,2,sha) && cybt_next(&l,&rec));
    assert(cybt_complete(&l,CYBT_WRITE,1) == CYBT_FAILED && !cybt_next(&l,&rec));
    assert(cybt_begin(&l,store,n+CYBT_HEADER,2,sha) && cybt_next(&l,&rec));
    assert(cybt_complete(&l,CYBT_LAUNCH,0) == CYBT_FAILED && !cybt_next(&l,&rec));

    const uint32_t bad[] = {0xff000000,0x247000,0xe0000,0xfffffffe,
                            0xdffff,0x246fff,0xcffff,0x1fffff};
    uint8_t saved[7];
    memcpy(saved,p,7);
    for (unsigned i = 0; i < 8; ++i) {
        btv2_wr_le32(p+3,bad[i]);
        assert(!cybt_preflight(p,n,NULL));
    }
    memcpy(p,saved,7);
    const uint16_t ops[] = {0xfc2e,0xfccc,0xffce,0xfc4d,CYBT_LAUNCH};
    for (unsigned i = 0; i < 5; ++i) {
        btv2_wr_le16(p,ops[i]);
        assert(!cybt_preflight(p,n,NULL));
    }
    memcpy(p,saved,7);
    const size_t lengths[] = {0,1,6,n-7,n-1,n+1,n+7};
    memcpy(p+n,p+n-7,7);
    for (unsigned i = 0; i < 7; ++i) assert(!cybt_preflight(p,lengths[i],NULL));
    p[2] = 254;
    assert(!cybt_preflight(p,n,NULL));
    p[2] = 4;
    assert(!cybt_preflight(p,n,NULL));
    p[2] = saved[2];
    p[n-1] ^= 1;
    assert(!cybt_preflight(p,n,NULL));
    puts("23 image and 52 store mutations rejected");
}

int main(int argc, char **argv)
{
    assert(argc == 2);
    assert(cybt_crc32((const uint8_t *)"123456789",9) == 0xcbf43926);
    real(argv[1]);
    assert(cybt_read_ok(0xd0000,251) && !cybt_read_ok(0xd0000,252));
    assert(!cybt_read_ok(0xdffff,2) && !cybt_read_ok(0xfffffffe,4));
    for (unsigned i = 0; i < CASES; ++i) {
        uint8_t p[263] = {0x4c,0xfc};
        size_t n = 1+rnd()%249;
        p[2] = n+4;
        uint32_t base = i%2 ? BTV2_PATCH_RAM_LO : BTV2_SRAM_LO;
        unsigned span = i%2 ? 65536 : 0x47000;
        btv2_wr_le32(p+3,base+rnd()%(span-n+1));
        for (size_t j = 0; j < n; j++) p[7+j] = rnd();
        btv2_wr_le16(p+n+7,CYBT_LAUNCH);
        p[n+9] = 4;
        btv2_wr_le32(p+n+10,rnd()%2 ? BTV2_LAUNCH_DEFAULT : BTV2_DIRECT_LOAD_ADDR);
        assert(cybt_preflight(p,n+14,NULL));
        assert(!cybt_preflight(p,rnd()%(n+14),NULL));
    }
    printf("cybtload: %u valid and %u truncated images\n",CASES,CASES);
}
