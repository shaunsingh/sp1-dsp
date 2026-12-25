#ifndef SP1_BTDECODE_H
#define SP1_BTDECODE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
	uint8_t codec;         // 0 none, 1 sbc, 2 aac
	uint32_t hz;
	uint32_t buffer_ms;
	int32_t ppm;
	uint32_t losses, crc, rebuffers, underruns;
	uint32_t rest_pct;     // of the decoder thread, what it did not need in the last second
} sp1_btinfo_t;

// the first packet that failed a stage, and the code of the last one
typedef struct {
	int16_t err;
	uint16_t len;
	uint8_t head[8];
} sp1_btbad_t;

typedef struct {
	uint32_t hdr_err[6];   // by the code of the frame check, short version codec rate length crc
	uint32_t codec_err;    // a codec this build leaves out
	uint32_t overflows, gaps, undecoded;
	uint32_t concealed;    // frames made up for packets that were lost or damaged
	sp1_btbad_t frame, latm;
	int16_t aac_err;       // last, positive is an odd frame size
	uint32_t stall_ms;     // longest wait between two packets, from zero with every stream start
	uint32_t loop_ms;      // longest wait between two calls of work while playing, the same
	uint32_t late, trim;   // late packets bridged and frames dropped at a start, since power on
} sp1_btdiag_t;

#if defined(CONFIG_SP1_BT_SINK)
// main thread, packets are dropped while the phone is not the chosen input
void sp1_btdecode_select(bool on);
void sp1_btdecode_info(sp1_btinfo_t *out);
void sp1_btdecode_diag(sp1_btdiag_t *out);
// controller thread, reset comes first, then framed audio packets and one unit of decoding at a time
void sp1_btdecode_packet(const uint8_t *frame, size_t n, uint32_t now_ms);
bool sp1_btdecode_work(uint32_t now_ms);
// how long the thread had nothing to do
void sp1_btdecode_rested(uint32_t us);
void sp1_btdecode_reset(void);
// whether the controller has to hold packets back, with hysteresis
bool sp1_btdecode_full(bool was);
// audio thread, 48 khz stereo frames written
size_t sp1_btdecode_pull(float *dst, size_t n);
// audio thread, it stops pulling now and nothing old may play when it comes back
void sp1_btdecode_leave(void);
#else
static inline void sp1_btdecode_select(bool on) { (void)on; }
static inline void sp1_btdecode_info(sp1_btinfo_t *out) { *out = (sp1_btinfo_t){0}; }
static inline void sp1_btdecode_diag(sp1_btdiag_t *out) { *out = (sp1_btdiag_t){0}; }
static inline void sp1_btdecode_rested(uint32_t us) { (void)us; }
static inline size_t sp1_btdecode_pull(float *dst, size_t n) { (void)dst; (void)n; return 0U; }
static inline void sp1_btdecode_leave(void) {}
static inline void sp1_btdecode_packet(const uint8_t *frame, size_t n, uint32_t now_ms) { (void)frame; (void)n; (void)now_ms; }
static inline bool sp1_btdecode_work(uint32_t now_ms) { (void)now_ms; return false; }
static inline void sp1_btdecode_reset(void) {}
static inline bool sp1_btdecode_full(bool was) { (void)was; return false; }
#endif

#endif
