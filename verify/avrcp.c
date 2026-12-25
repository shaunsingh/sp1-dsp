#include "avrcp.h"
#include "btv2.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static void test_caps_gating(void)
{
    struct cybt_caps caps;
    uint8_t out[CYBT_MAX_FRAME_LEN];

    // stock firmware lists only the first two groups after the nine-byte header
    const uint8_t version[] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 0x00, 0x05, 0x07, 0x11};
    assert(cybt_caps_parse_version(&caps, version, 11));
    assert(cybt_caps_has_group(&caps, CYBT_GROUP_DEVICE));
    assert(cybt_caps_has_group(&caps, CYBT_GROUP_AUDIO));
    assert(!cybt_caps_has_group(&caps, CYBT_GROUP_LE));
    assert(!cybt_caps_has_group(&caps, CYBT_GROUP_SPP));
    assert(!cybt_caps_has_group(&caps, CYBT_GROUP_AVRC_TARGET));
    assert(!cybt_caps_has_group(&caps, CYBT_GROUP_AVRC_CONTROLLER));

    assert(cybt_avrc_ct_handle_cmd(&caps, CYBT_CMD_AVRC_CT_PLAY, 1, out, sizeof(out))
           == CYBT_ERR_UNSUPPORTED);
    assert(cybt_avrc_ct_set_volume_pct(&caps, 1, 50, 0, out, sizeof(out))
           == CYBT_ERR_UNSUPPORTED);

    assert(!cybt_caps_parse_version(&caps, version, 8));
    assert(!caps.valid);

    assert(cybt_caps_parse_version(&caps, version, sizeof(version)));
    assert(cybt_caps_has_group(&caps, CYBT_GROUP_AVRC_CONTROLLER));
    assert(cybt_caps_has_group(&caps, CYBT_GROUP_AVRC_TARGET));

    // the v2 controller answers with a bitmap at a fixed length
    uint8_t v2[43] = {2, 2, 0};
    v2[11 + 0] = 1 | 1 << 5;
    v2[11 + 2] = 1 << 1;
    assert(cybt_caps_parse_version(&caps, v2, sizeof(v2)));
    assert(cybt_caps_has_group(&caps, CYBT_GROUP_AUDIO) && cybt_caps_has_group(&caps, CYBT_GROUP_AVRC_CONTROLLER));
    assert(!cybt_caps_has_group(&caps, CYBT_GROUP_HF) && !cybt_caps_has_group(&caps, CYBT_GROUP_AVRC_TARGET));
}

static void test_avrc_encoders(void)
{
    struct cybt_caps caps;
    const uint8_t ext_ver[] = {[9] = 0x05, 0x07, 0x11};
    assert(cybt_caps_parse_version(&caps, ext_ver, sizeof(ext_ver)));

    uint8_t buf[32];
    const uint8_t addr[6] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x66 };
    const uint8_t expect_conn[] = {0x19, 1, 0x11, 6, 0, 0x66, 0x55, 0x44, 0x33, 0x22, 0x11};
    assert(cybt_avrc_ct_connect(&caps, addr, buf, sizeof(buf)) == 11);
    assert(memcmp(buf, expect_conn, sizeof(expect_conn)) == 0);

    const uint16_t ops[] = {
        CYBT_CMD_AVRC_CT_PAUSE, cybt_scrub_opcode(true, true), cybt_scrub_opcode(true, false),
        cybt_scrub_opcode(false, true), cybt_scrub_opcode(false, false)
    };
    for (size_t i = 0; i < sizeof(ops) / sizeof(*ops); ++i) {
        const uint8_t expected[] = {0x19, (uint8_t)(5 + i), 0x11, 2, 0, 2, 1};
        assert(cybt_avrc_ct_handle_cmd(&caps, ops[i], 0x0102u, buf, sizeof(buf)) == 7);
        assert(memcmp(buf, expected, sizeof(expected)) == 0);
    }

    assert(cybt_avrc_ct_handle_cmd(&caps, CYBT_CMD_AVRC_CT_VOLUME_LEVEL, 1, buf, sizeof(buf))
           == CYBT_ERR_ARG);
    assert(cybt_avrc_ct_handle_cmd(&caps, CYBT_CMD_AVRC_CT_PLAY, 1, buf, 6) == CYBT_ERR_BUF);

    assert(cybt_avrc_ct_set_volume_pct(&caps, 7, 75, 0, buf, sizeof(buf)) == 8);
    const uint8_t expect_vol[] = { 0x19, 0x13, 0x11, 0x03, 0x00, 0x07, 0x00, 75 };
    assert(memcmp(buf, expect_vol, sizeof(expect_vol)) == 0);
    // stock takes three bytes, our controller gets a tag behind them
    assert(cybt_avrc_ct_set_volume_pct(&caps, 7, 75, 255, buf, sizeof(buf)) == 9);
    const uint8_t expect_tag[] = { 0x19, 0x13, 0x11, 0x04, 0x00, 0x07, 0x00, 75, 255 };
    assert(memcmp(buf, expect_tag, sizeof(expect_tag)) == 0);
    assert(cybt_avrc_ct_set_volume_pct(&caps, 7, 75, 1, buf, 8) == CYBT_ERR_BUF);
    assert(cybt_avrc_ct_set_volume_pct(&caps, 0x0007u, 101u, 1, buf, sizeof(buf)) == CYBT_ERR_RANGE);
}

static void test_avrc_decoder(void)
{
    struct cybt_avrc_evt ev;
    const uint8_t tg_conn[] = { 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF, 0x04, 0x00 };
    assert(cybt_avrc_decode_event(CYBT_EVT_AVRC_TG_CONNECTED, tg_conn, sizeof(tg_conn), &ev) == CYBT_OK);
    assert(ev.kind == CYBT_AVRC_EVT_TG_CONNECTED);
    assert(ev.handle == 4u);
    assert(ev.bd_addr[0] == 0xFF && ev.bd_addr[5] == 0xAA);

    const uint8_t tg_status[] = { 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF, 0x00, 0x04, 0x01 };
    assert(cybt_avrc_decode_event(CYBT_EVT_AVRC_TG_CONNECTED, tg_status, sizeof(tg_status), &ev) == CYBT_OK);
    assert(ev.handle == 0x0104u && ev.status == 0u && ev.tag == 0u);
    // our controller numbers the channels of the phone
    const uint8_t tg_gen[] = { 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF, 0x00, 0x04, 0x01, 0xC8 };
    assert(sizeof(tg_gen) == BTV2_EVT_AVRC_TG_CONN_LEN);
    assert(cybt_avrc_decode_event(CYBT_EVT_AVRC_TG_CONNECTED, tg_gen, sizeof(tg_gen), &ev) == CYBT_OK);
    assert(ev.handle == 0x0104u && ev.status == 0u && ev.tag == 0xC8u);

    const uint8_t tg_vol[] = { 0x04, 0x00, 0x55 };
    assert(cybt_avrc_decode_event(CYBT_EVT_AVRC_TG_VOLUME_LEVEL, tg_vol, sizeof(tg_vol), &ev) == CYBT_OK);
    assert(ev.kind == CYBT_AVRC_EVT_TG_VOLUME_LEVEL);
    assert(ev.handle == 4u && ev.volume == 0x55u);

    const uint8_t tg_next[] = { 0x04, 0x00 };
    assert(cybt_avrc_decode_event(CYBT_EVT_AVRC_TG_NEXT_TRACK, tg_next, sizeof(tg_next), &ev) == CYBT_OK);
    assert(ev.kind == CYBT_AVRC_EVT_TG_NEXT_TRACK);

    assert(cybt_avrc_decode_event(CYBT_EVT_AVRC_TG_VOLUME_LEVEL, tg_vol, 2, &ev) == CYBT_ERR_MALFORMED);
    assert(cybt_avrc_decode_event(0x9999u, tg_vol, 3, &ev) == CYBT_ERR_UNSUPPORTED);

    struct cybt_ct_session ct = {0};
    uint8_t conn[] = {1, 2, 3, 4, 5, 6, 0, 0x34, 0x12};
    assert(cybt_avrc_decode_event(0x1101, conn, 8, &ev) == CYBT_ERR_MALFORMED);
    assert(cybt_avrc_decode_event(0x1101, conn, 9, &ev) == CYBT_OK);
    assert(!cybt_ct_apply(&ct, tg_conn, &ev) && !ct.connected);
    assert(cybt_ct_apply(&ct, conn, &ev) && ct.handle == 0x1234);
    uint8_t play[] = {0x34, 0x12, 1};
    assert(cybt_avrc_decode_event(0x1104, play, 3, &ev) == CYBT_OK);
    assert(!cybt_ct_apply(&ct, conn, &ev) && ct.playing);
    ct.seeking = true;
    assert(cybt_avrc_decode_event(0x1102, tg_next, 2, &ev) == CYBT_OK);
    assert(!cybt_ct_apply(&ct, conn, &ev) && ct.connected && ct.seeking);
    assert(cybt_avrc_decode_event(0x1102, play, 2, &ev) == CYBT_OK);
    assert(!cybt_ct_apply(&ct, conn, &ev) && !ct.connected && !ct.playing && !ct.seeking);
    conn[6] = 1;
    assert(cybt_avrc_decode_event(0x1101, conn, 9, &ev) == CYBT_OK);
    assert(!cybt_ct_apply(&ct, conn, &ev) && !ct.connected);
    memset(conn + 6, 0, 3);
    assert(cybt_avrc_decode_event(0x1101, conn, 9, &ev) == CYBT_OK);
    assert(cybt_ct_apply(&ct, conn, &ev) && ct.connected && ct.handle == 0);
}

static void check_volume(uint8_t pct)
{
    int16_t q8 = (int16_t)llroundf((-62.0f + (float)pct * 0.62f) * 256.0f);
    float db = (float)q8 / 256.0f;
    assert(llroundf((db + 62.0f) * (100.0f / 62.0f)) == pct);
}

static void test_vol_roundtrip_and_status(void)
{
    struct cybt_avrc_evt ev;
    const uint8_t status[] = {CYBT_STATUS_SUCCESS, CYBT_STATUS_IN_PROGRESS, CYBT_STATUS_WRONG_STATE};
    for (size_t i = 0; i < sizeof(status); ++i) {
        assert(cybt_avrc_decode_event(CYBT_EVT_AVRC_TG_COMMAND_STATUS, status + i, 1, &ev) == CYBT_OK);
        assert(ev.kind == CYBT_AVRC_EVT_TG_STATUS && ev.status == status[i] && ev.volume == 255u);
        // our controller adds the level it is about
        const uint8_t took[] = {status[i], 60u};
        assert(cybt_avrc_decode_event(CYBT_EVT_AVRC_TG_COMMAND_STATUS, took, 2, &ev) == CYBT_OK);
        assert(ev.kind == CYBT_AVRC_EVT_TG_STATUS && ev.status == status[i] && ev.volume == 60u);
        assert(cybt_avrc_decode_event(CYBT_EVT_AVRC_CT_COMMAND_STATUS, status + i, 1, &ev) == CYBT_OK);
        assert(ev.kind == CYBT_AVRC_EVT_CT_STATUS && ev.status == status[i] && !ev.tag);
        // or the tag of the volume command, which is no level
        assert(cybt_avrc_decode_event(CYBT_EVT_AVRC_CT_COMMAND_STATUS, took, 2, &ev) == CYBT_OK);
        assert(ev.kind == CYBT_AVRC_EVT_CT_STATUS && ev.status == status[i] && ev.tag == 60u && ev.volume == 255u);
    }

    for (uint8_t pct = 0; pct <= 100; ++pct) {
        check_volume(pct);
        assert(btv2_vol_to_pct(btv2_pct_to_vol(pct)) == pct);
    }
    assert(btv2_pct_to_vol(100) == 127 && btv2_pct_to_vol(255) == 127 && btv2_vol_to_pct(0) == 0);

    for (uint8_t vol = 0U; vol <= 127U; vol++) {
        uint8_t payload[] = { 0x04, 0x00, vol };
        assert(cybt_avrc_decode_event(CYBT_EVT_AVRC_TG_VOLUME_LEVEL, payload, 3, &ev) == CYBT_OK);
        assert(ev.kind == CYBT_AVRC_EVT_TG_VOLUME_LEVEL && ev.volume == vol);
        // 0x070c reports percentages directly
        uint8_t pct = (ev.volume > 100U) ? 100U : ev.volume;
        assert(pct == (vol > 100U ? 100U : vol));
        check_volume(pct);
        // a turn at the headset never looks like the slider of the phone
        assert(cybt_avrc_decode_event(CYBT_EVT_AVRC_CT_VOLUME_LEVEL, payload, 3, &ev) == CYBT_OK);
        assert(ev.kind == CYBT_AVRC_EVT_CT_VOLUME_LEVEL && ev.handle == 4 && ev.volume == vol && !ev.command);
        // our controller tells a command from a notice, for the headset only
        for (uint8_t command = 0U; command <= 1U; ++command) {
            const uint8_t told[BTV2_EVT_AVRC_CT_VOL_LEN] = { 0x04, 0x00, vol, command };

            assert(cybt_avrc_decode_event(SP1_EVT_AVRC_CT_VOL_LEVEL, told, sizeof(told), &ev) == CYBT_OK);
            assert(ev.kind == CYBT_AVRC_EVT_CT_VOLUME_LEVEL && ev.handle == 4 && ev.volume == vol && ev.command == (command == 1U));
            assert(cybt_avrc_decode_event(CYBT_EVT_AVRC_TG_VOLUME_LEVEL, told, sizeof(told), &ev) == CYBT_OK && !ev.command);
        }
        assert(cybt_avrc_decode_event(CYBT_EVT_AVRC_CT_VOLUME_LEVEL, payload, 2, &ev) == CYBT_ERR_MALFORMED);
    }
}

int main(void)
{
    test_caps_gating();
    test_avrc_encoders();
    test_avrc_decoder();
    test_vol_roundtrip_and_status();
    puts("ALL TESTS PASSED");
    return 0;
}
