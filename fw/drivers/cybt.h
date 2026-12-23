#ifndef SP1_DRIVERS_CYBT_H
#define SP1_DRIVERS_CYBT_H

#include "wiced.h"

int sp1_cybt_init(void);
void sp1_cybt_set_enabled(bool enable);
void sp1_cybt_poll(void);
int sp1_cybt_scan(void);
int sp1_cybt_pair_first(void);
int sp1_cybt_connect(const uint8_t bda[6]);
int sp1_cybt_disconnect(void);
int sp1_cybt_start_stream(void);
int sp1_cybt_stop_stream(void);
void sp1_cybt_load_bond(const cybt_bond_t *bond);
bool sp1_cybt_take_dirty_bond(cybt_bond_t *out);
const cybt_ctx_t *sp1_cybt_ctx(void);

struct cybt_caps;

int sp1_cybt_probe_caps(void);
const struct cybt_caps *sp1_cybt_caps(void);
void sp1_cybt_diag(uint32_t *rx_bytes, uint16_t *last_op);
int sp1_cybt_avrcp_play(void);
int sp1_cybt_avrcp_toggle(void);
int sp1_cybt_scrub(bool forward, bool begin);
int sp1_cybt_avrcp_pause(void);
int sp1_cybt_avrcp_next(void);
int sp1_cybt_avrcp_prev(void);
int sp1_cybt_avrcp_set_vol_pct(uint8_t pct);
bool sp1_cybt_avrcp_has_ct(void);
bool sp1_cybt_avrcp_has_tg(void);
bool sp1_cybt_avrcp_caps_valid(void);
bool sp1_cybt_abs_vol_confirmed(void);
bool sp1_cybt_vol_pending(void);
bool sp1_cybt_take_disconn_event(void);
bool sp1_cybt_take_vol_sync_dirty(void);
void sp1_cybt_set_auto_stream(bool on);
int sp1_cybt_auto_pair(void);
void sp1_cybt_set_tg_cbs(void (*on_media)(uint16_t opcode),
			 void (*on_vol_pct)(uint8_t pct));

#endif
