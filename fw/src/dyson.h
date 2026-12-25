#ifndef SP1_DYSON_H
#define SP1_DYSON_H

#include <stdbool.h>
#include <stdint.h>

// control link to a dyson zone, it only opens on request and once a key is stored

typedef enum { SP1_DYSON_ANC = 0, SP1_DYSON_EQ, SP1_DYSON_FAN, SP1_DYSON_COUNT } sp1_dyson_item_t;

// on_live hears what the headset reports, from the main loop
void sp1_dyson_init(void (*on_live)(sp1_dyson_item_t item, uint8_t value));
void sp1_dyson_poll(uint32_t now_ms);
// zero, ENOENT without a key, ENODEV without a controller that can, EIO without a nonce
int sp1_dyson_connect(void);
void sp1_dyson_disconnect(void);
// goes out at once or right after the link is up, open asks for the link when it is down
void sp1_dyson_set(sp1_dyson_item_t item, uint8_t value, bool open);
// off, scanning, link, find, auth or ready
const char *sp1_dyson_state(void);
// how the last attempt ended
const char *sp1_dyson_result(void);
// hci reason of the last lost link, zero when we ended it and 255 when it never started
uint8_t sp1_dyson_disc(void);

#endif
