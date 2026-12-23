#include "walkplay.h"
#include "../dsp/data/presets.h"
#include <assert.h>
#include <stdio.h>

int main(void)
{
    for (uint8_t slot = 0; slot < SP1_NUM_DEFAULT_PRESETS; ++slot) {
        wp_proto_state_t src, dst;
        wp_proto_init(&src, NULL, NULL);
        wp_proto_init(&dst, NULL, NULL);
        src.live = g_sp1_default_presets[slot];
        uint8_t req[5] = {WP_OP_READ, WP_CMD_GLOBAL_GAIN};
        uint8_t reply[WP_HID_PAYLOAD_LEN], scratch[WP_HID_PAYLOAD_LEN];
        assert(wp_proto_handle_payload(&src, req, sizeof(req), reply));
        dst.live.preamp_db = -1;
        reply[0] = WP_OP_WRITE;
        assert(!wp_proto_handle_payload(&dst, reply, sizeof(reply), scratch));
        assert(dst.live.preamp_db == src.live.preamp_db);
        req[1] = WP_CMD_PEQ_VALUES;
        for (uint8_t i = 0; i < SP1_PEQ_MAX_BANDS; ++i) {
            req[4] = i;
            assert(wp_proto_handle_payload(&src, req, sizeof(req), reply));
            reply[0] = WP_OP_WRITE;
            assert(!wp_proto_handle_payload(&dst, reply, sizeof(reply), scratch));
            const sp1_peq_band_cfg_t *a = &src.live.bands[i], *b = &dst.staged.bands[i];
            assert(a->enabled == b->enabled);
            if (a->enabled) {
                assert(a->type == b->type && a->freq_hz == b->freq_hz);
                assert(a->gain_db == b->gain_db && a->q == b->q);
            }
        }
    }
    puts("four WalkPlay profiles: PASS");
    return 0;
}
