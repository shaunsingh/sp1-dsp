#ifndef SP1_DYSONGATT_H
#define SP1_DYSONGATT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// control link of the dyson zone: session keys, 20 byte fragments and the attribute messages
// nothing here holds state or branches on a secret

#define DYSON_MTU         20U
#define DYSON_MAX_PAYLOAD 256U
#define DYSON_KEY_LEN     16U
#define DYSON_MAC_LEN     32U

// characteristics, by the two bytes in which their 128 bit ids differ
#define DYSON_CHR_AUTH      0x0011U
#define DYSON_CHR_ATTR      0x0021U
#define DYSON_CHR_FAN       0x2001U
#define DYSON_CHR_FAN_AUTO  0x2002U
#define DYSON_CHR_CUSTOM_EQ 0x2007U // not on every firmware

// messages on the auth characteristic
#define DYSON_MSG_HELLO     0x06U
#define DYSON_MSG_CHALLENGE 0x07U
#define DYSON_MSG_PROOF     0x08U
#define DYSON_MSG_ASK_INFO  0x0AU
#define DYSON_MSG_INFO      0x0BU
#define DYSON_MSG_OPEN      0x26U

// messages on the attribute characteristic
#define DYSON_MSG_GET       0x90U
#define DYSON_MSG_VALUE     0x91U
#define DYSON_MSG_SET       0x93U
#define DYSON_MSG_SET_ACK   0x94U
#define DYSON_MSG_SUBSCRIBE 0x96U
#define DYSON_MSG_REPORT    0x97U

#define DYSON_ATTR_ANC 0x400AU
#define DYSON_ATTR_EQ  0x400BU

#define DYSON_HELLO_LEN     82U
#define DYSON_CHALLENGE_MIN 50U // without its mac
#define DYSON_CHALLENGE_LEN 82U
#define DYSON_PROOF_LEN     66U

// false when a message is over 256 bytes
bool dyson_hmac(const uint8_t *key, size_t key_len, const uint8_t *msg, size_t n, uint8_t mac[DYSON_MAC_LEN]);
bool dyson_hkdf(const uint8_t *salt, size_t salt_len, const uint8_t *ikm, size_t ikm_len,
		const uint8_t *info, size_t info_len, uint8_t *okm, size_t n);
void dyson_aes_encrypt(const uint8_t key[DYSON_KEY_LEN], uint8_t block[16]);
void dyson_aes_decrypt(const uint8_t key[DYSON_KEY_LEN], uint8_t block[16]);
// whole blocks in place, false when n is not
bool dyson_cbc_encrypt(const uint8_t key[DYSON_KEY_LEN], const uint8_t iv[16], uint8_t *buf, size_t n);
bool dyson_cbc_decrypt(const uint8_t key[DYSON_KEY_LEN], const uint8_t iv[16], uint8_t *buf, size_t n);
// pkcs#7, the session messages carry whole blocks and go without
size_t dyson_pad(uint8_t *buf, size_t n, size_t cap);
bool dyson_unpad(const uint8_t *buf, size_t n, size_t *out);
bool dyson_same(const uint8_t *a, const uint8_t *b, size_t n);
void dyson_wipe(void *p, size_t n);

bool dyson_auth_key(const uint8_t ltk[DYSON_KEY_LEN], uint8_t key[DYSON_KEY_LEN]);
void dyson_auth_hello(const uint8_t key[DYSON_KEY_LEN], const uint8_t account[16], const uint8_t nonce[16],
		      const uint8_t iv[16], uint8_t out[DYSON_HELLO_LEN]);
// the headset proves itself by our nonce, its own comes out for the proof
bool dyson_auth_check(const uint8_t key[DYSON_KEY_LEN], const uint8_t nonce[16], const uint8_t *msg, size_t n,
		      uint8_t challenge[16]);
void dyson_auth_proof(const uint8_t key[DYSON_KEY_LEN], const uint8_t challenge[16], const uint8_t iv[16],
		      uint8_t out[DYSON_PROOF_LEN]);

typedef struct {
	uint8_t total, next;
	uint16_t len;
	uint8_t body[1U + DYSON_MAX_PAYLOAD]; // kind first
} dyson_rx_t;

typedef enum { DYSON_RX_BAD = -1, DYSON_RX_MORE = 0, DYSON_RX_DONE = 1 } dyson_rx_result_t;

// zero when the payload is too long
unsigned dyson_fragments(size_t n);
size_t dyson_fragment(uint8_t kind, const uint8_t *payload, size_t n, unsigned index, uint8_t out[DYSON_MTU]);
// a fragment out of order drops the message
dyson_rx_result_t dyson_reassemble(dyson_rx_t *rx, const uint8_t *frame, size_t n);

size_t dyson_attr_get(uint16_t id, uint8_t out[2]);
size_t dyson_attr_subscribe(uint16_t id, uint8_t out[3]);
size_t dyson_attr_set(uint16_t id, uint8_t value, uint8_t out[5]);
// a value or a report that carries one, false for anything else
bool dyson_attr_parse(uint8_t kind, const uint8_t *payload, size_t n, uint16_t *id, uint8_t *value);

// a locked eq only takes enhanced
static inline bool dyson_eq_allowed(uint8_t mode, bool locked) { return !locked || mode == 0U; }

#endif
