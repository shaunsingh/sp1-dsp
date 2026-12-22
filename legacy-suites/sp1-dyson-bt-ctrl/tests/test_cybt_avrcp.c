#include "cybt_avrcp.h"
#include "dyson_zone_attr.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static void test_caps_gating(void)
{
    struct cybt_caps caps;
    uint8_t out[CYBT_MAX_FRAME_LEN];

    /* Stock-like VERSION payload: 9 header bytes + groups [0x00 DEVICE, 0x05 AUDIO] */
    const uint8_t stock_ver[] = { 1, 2, 3, 4, 5, 6, 7, 8, 9, 0x00, 0x05 };
    assert(cybt_caps_parse_version(&caps, stock_ver, sizeof(stock_ver)));
    assert(cybt_caps_has_group(&caps, CYBT_GROUP_DEVICE));
    assert(cybt_caps_has_group(&caps, CYBT_GROUP_AUDIO));
    assert(!cybt_caps_has_group(&caps, CYBT_GROUP_LE));
    assert(!cybt_caps_has_group(&caps, CYBT_GROUP_SPP));
    assert(!cybt_caps_has_group(&caps, CYBT_GROUP_AVRC_TARGET));
    assert(!cybt_caps_has_group(&caps, CYBT_GROUP_AVRC_CONTROLLER));

    assert(cybt_avrc_ct_handle_cmd(&caps, CYBT_CMD_AVRC_CT_PLAY, 1, out, sizeof(out))
           == CYBT_ERR_UNSUPPORTED);
    assert(cybt_avrc_ct_set_volume_pct(&caps, 1, 50, out, sizeof(out))
           == CYBT_ERR_UNSUPPORTED);

    /* Short VERSION payload rejected */
    assert(!cybt_caps_parse_version(&caps, stock_ver, 8));
    assert(!caps.valid);

    /* Extended payload advertising AVRCP CT (0x11) and TG (0x07) */
    const uint8_t ext_ver[] = { 1, 2, 3, 4, 5, 6, 7, 8, 9, 0x00, 0x05, 0x07, 0x11 };
    assert(cybt_caps_parse_version(&caps, ext_ver, sizeof(ext_ver)));
    assert(cybt_caps_has_group(&caps, CYBT_GROUP_AVRC_CONTROLLER));
    assert(cybt_caps_has_group(&caps, CYBT_GROUP_AVRC_TARGET));
}

static void test_avrc_encoders(void)
{
    struct cybt_caps caps;
    const uint8_t ext_ver[] = { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x05, 0x07, 0x11 };
    assert(cybt_caps_parse_version(&caps, ext_ver, sizeof(ext_ver)));

    uint8_t buf[32];
    const uint8_t addr[6] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x66 };
    int n = cybt_avrc_ct_connect(&caps, addr, buf, sizeof(buf));
    assert(n == 11);
    const uint8_t expect_conn[] = {
        0x19, 0x01, 0x11, 0x06, 0x00,
        0x66, 0x55, 0x44, 0x33, 0x22, 0x11
    };
    assert(memcmp(buf, expect_conn, sizeof(expect_conn)) == 0);

    n = cybt_avrc_ct_handle_cmd(&caps, CYBT_CMD_AVRC_CT_PAUSE, 0x0102u, buf, sizeof(buf));
    assert(n == 7);
    const uint8_t expect_pause[] = { 0x19, 0x05, 0x11, 0x02, 0x00, 0x02, 0x01 };
    assert(memcmp(buf, expect_pause, sizeof(expect_pause)) == 0);

    /* Reject non-handle-only opcode */
    assert(cybt_avrc_ct_handle_cmd(&caps, CYBT_CMD_AVRC_CT_VOLUME_LEVEL, 1, buf, sizeof(buf))
           == CYBT_ERR_ARG);
    /* Reject short buffer */
    assert(cybt_avrc_ct_handle_cmd(&caps, CYBT_CMD_AVRC_CT_PLAY, 1, buf, 6) == CYBT_ERR_BUF);

    /* Absolute volume (0..100%) */
    n = cybt_avrc_ct_set_volume_pct(&caps, 0x0007u, 75u, buf, sizeof(buf));
    assert(n == 8);
    const uint8_t expect_vol[] = { 0x19, 0x13, 0x11, 0x03, 0x00, 0x07, 0x00, 75 };
    assert(memcmp(buf, expect_vol, sizeof(expect_vol)) == 0);
    assert(cybt_avrc_ct_set_volume_pct(&caps, 0x0007u, 101u, buf, sizeof(buf)) == CYBT_ERR_RANGE);
}

static void test_avrc_decoder(void)
{
    struct cybt_avrc_evt ev;
    const uint8_t tg_conn[] = { 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF, 0x04, 0x00 };
    assert(cybt_avrc_decode_event(CYBT_EVT_AVRC_TG_CONNECTED, tg_conn, sizeof(tg_conn), &ev) == CYBT_OK);
    assert(ev.kind == CYBT_AVRC_EVT_TG_CONNECTED);
    assert(ev.handle == 4u);
    assert(ev.bd_addr[0] == 0xFF && ev.bd_addr[5] == 0xAA);

    const uint8_t tg_vol[] = { 0x04, 0x00, 0x55 };
    assert(cybt_avrc_decode_event(CYBT_EVT_AVRC_TG_VOLUME_LEVEL, tg_vol, sizeof(tg_vol), &ev) == CYBT_OK);
    assert(ev.kind == CYBT_AVRC_EVT_TG_VOLUME_LEVEL);
    assert(ev.handle == 4u && ev.volume == 0x55u);

    const uint8_t tg_next[] = { 0x04, 0x00 };
    assert(cybt_avrc_decode_event(CYBT_EVT_AVRC_TG_NEXT_TRACK, tg_next, sizeof(tg_next), &ev) == CYBT_OK);
    assert(ev.kind == CYBT_AVRC_EVT_TG_NEXT_TRACK);

    assert(cybt_avrc_decode_event(CYBT_EVT_AVRC_TG_VOLUME_LEVEL, tg_vol, 2, &ev) == CYBT_ERR_MALFORMED);
    assert(cybt_avrc_decode_event(0x9999u, tg_vol, 3, &ev) == CYBT_ERR_UNSUPPORTED);
}

static void test_dyson_zone_framing(void)
{
    uint8_t frags[16][DYSON_FRAG_CAP];
    uint8_t lens[16];
    struct dyson_assembler asm_ctx;
    struct dyson_msg msg;
    dyson_assembler_reset(&asm_ctx);

    /* Single-fragment SET ANC = transparency (0x02) on attr 0x400A */
    uint8_t val = DYSON_ANC_TRANSPARENCY;
    int nf = dyson_attr_set_frags(DYSON_ATTR_ANC_MODE, &val, 1u, frags, lens, 16u);
    assert(nf == 1);
    assert(lens[0] == 7);
    const uint8_t expect_anc[] = { 0x80, 0x93, 0x0A, 0x40, 0x01, 0x00, 0x02 };
    assert(memcmp(frags[0], expect_anc, sizeof(expect_anc)) == 0);
    assert(dyson_assembler_push(&asm_ctx, frags[0], lens[0], &msg) == 1);
    assert(msg.type == DYSON_MSG_ATTR_SET && msg.len == 5);

    /* Multi-fragment round-trip (45 bytes) with stray leading fragment */
    uint8_t big[45];
    for (size_t i = 0; i < sizeof(big); i++) {
        big[i] = (uint8_t)(i * 3u + 1u);
    }
    nf = dyson_fragment(DYSON_MSG_REAUTH_A, big, sizeof(big), frags, lens, 16u);
    assert(nf == 3);
    uint8_t stray[] = { 0x01, 0xDE, 0xAD };
    assert(dyson_assembler_push(&asm_ctx, stray, sizeof(stray), &msg) == 0);
    for (int i = 0; i < nf - 1; i++) {
        assert(dyson_assembler_push(&asm_ctx, frags[i], lens[i], &msg) == 0);
    }
    assert(dyson_assembler_push(&asm_ctx, frags[nf - 1], lens[nf - 1], &msg) == 1);
    assert(msg.type == DYSON_MSG_REAUTH_A && msg.len == sizeof(big));
    assert(memcmp(msg.payload, big, sizeof(big)) == 0);

    /* Subscribe EQ mode 0x400B */
    nf = dyson_attr_subscribe_frags(DYSON_ATTR_EQ_MODE, frags, lens, 16u);
    assert(nf == 1 && lens[0] == 5);
    const uint8_t expect_sub[] = { 0x80, 0x96, 0x0B, 0x40, 0x00 };
    assert(memcmp(frags[0], expect_sub, sizeof(expect_sub)) == 0);
}

int main(void)
{
    test_caps_gating();
    test_avrc_encoders();
    test_avrc_decoder();
    test_dyson_zone_framing();
    printf("ALL TESTS PASSED\n");
    return 0;
}
