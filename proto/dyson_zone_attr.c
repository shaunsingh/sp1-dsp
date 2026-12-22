#include "dyson_zone_attr.h"

#include <string.h>

void dyson_assembler_reset(struct dyson_assembler *a)
{
    if (!a) {
        return;
    }
    memset(a, 0, sizeof(*a));
}

int dyson_assembler_push(struct dyson_assembler *a, const uint8_t *frag, size_t frag_len,
                         struct dyson_msg *out)
{
    if (!a || !frag || !out || frag_len == 0u || frag_len > DYSON_FRAG_CAP) {
        return -1;
    }
    uint8_t header = frag[0];
    const uint8_t *body = &frag[1];
    size_t body_len = frag_len - 1u;

    if ((header & 0x80u) != 0u) {
        /* First fragment restarts assembly so a stray chunk cannot wedge the stream. */
        if (body_len < 1u) {
            return -1;
        }
        dyson_assembler_reset(a);
        a->type = body[0];
        a->expected = (uint8_t)((header & 0x7Fu) + 1u);
        a->received = 1u;
        size_t copy_len = body_len - 1u;
        if (copy_len > DYSON_MSG_MAX_PAYLOAD) {
            dyson_assembler_reset(a);
            return -2;
        }
        if (copy_len > 0u) {
            memcpy(a->buf, &body[1], copy_len);
        }
        a->len = (uint16_t)copy_len;
    } else {
        if (a->expected == 0u) {
            return 0;
        }
        if ((size_t)a->len + body_len > DYSON_MSG_MAX_PAYLOAD) {
            dyson_assembler_reset(a);
            return -2;
        }
        if (body_len > 0u) {
            memcpy(&a->buf[a->len], body, body_len);
            a->len = (uint16_t)(a->len + body_len);
        }
        a->received = (uint8_t)((header & 0x7Fu) + 1u);
    }

    if (a->received >= a->expected) {
        out->type = a->type;
        out->len = a->len;
        if (a->len > 0u) {
            memcpy(out->payload, a->buf, a->len);
        }
        dyson_assembler_reset(a);
        return 1;
    }
    return 0;
}

int dyson_fragment(uint8_t type, const uint8_t *payload, size_t payload_len,
                   uint8_t out_frags[][DYSON_FRAG_CAP], uint8_t out_lens[], size_t max_frags)
{
    if ((payload_len > 0u && !payload) || !out_frags || !out_lens) {
        return -1;
    }
    if (payload_len > DYSON_MSG_MAX_PAYLOAD) {
        return -2;
    }
    size_t logical_len = 1u + payload_len;
    size_t total = (logical_len + DYSON_FRAG_PAYLOAD - 1u) / DYSON_FRAG_PAYLOAD;
    if (total > max_frags || total > 128u) {
        return -3;
    }

    for (size_t i = 0u; i < total; i++) {
        size_t start = i * DYSON_FRAG_PAYLOAD;
        size_t end = start + DYSON_FRAG_PAYLOAD;
        if (end > logical_len) {
            end = logical_len;
        }
        size_t chunk_len = end - start;
        out_frags[i][0] = (i == 0u) ? (uint8_t)(0x80u | (total - 1u)) : (uint8_t)(i & 0x7Fu);
        for (size_t j = 0u; j < chunk_len; j++) {
            size_t pos = start + j;
            out_frags[i][1u + j] = (pos == 0u) ? type : payload[pos - 1u];
        }
        out_lens[i] = (uint8_t)(1u + chunk_len);
    }
    return (int)total;
}

int dyson_attr_get_frags(uint16_t attr_id,
                         uint8_t out_frags[][DYSON_FRAG_CAP], uint8_t out_lens[], size_t max_frags)
{
    uint8_t p[2] = { (uint8_t)(attr_id & 0xFFu), (uint8_t)(attr_id >> 8) };
    return dyson_fragment(DYSON_MSG_ATTR_GET, p, sizeof(p), out_frags, out_lens, max_frags);
}

int dyson_attr_set_frags(uint16_t attr_id, const uint8_t *val, uint16_t val_len,
                         uint8_t out_frags[][DYSON_FRAG_CAP], uint8_t out_lens[], size_t max_frags)
{
    if (val_len > 0u && !val) {
        return -1;
    }
    if ((size_t)val_len + 4u > DYSON_MSG_MAX_PAYLOAD) {
        return -2;
    }
    uint8_t p[DYSON_MSG_MAX_PAYLOAD];
    p[0] = (uint8_t)(attr_id & 0xFFu);
    p[1] = (uint8_t)(attr_id >> 8);
    p[2] = (uint8_t)(val_len & 0xFFu);
    p[3] = (uint8_t)(val_len >> 8);
    if (val_len > 0u) {
        memcpy(&p[4], val, val_len);
    }
    return dyson_fragment(DYSON_MSG_ATTR_SET, p, 4u + (size_t)val_len, out_frags, out_lens, max_frags);
}

int dyson_attr_subscribe_frags(uint16_t attr_id,
                               uint8_t out_frags[][DYSON_FRAG_CAP], uint8_t out_lens[], size_t max_frags)
{
    uint8_t p[3] = { (uint8_t)(attr_id & 0xFFu), (uint8_t)(attr_id >> 8), 0x00u };
    return dyson_fragment(DYSON_MSG_ATTR_SUBSCRIBE, p, sizeof(p), out_frags, out_lens, max_frags);
}
