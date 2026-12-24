#ifndef SP1_DRIVERS_HCIUART_H
#define SP1_DRIVERS_HCIUART_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define SP1_HCIUART_TX 320U

int sp1_hciuart_init(void);
// flow control stays on, so a slow reader stalls the controller instead of losing bytes
int sp1_hciuart_open(uint32_t baud);
void sp1_hciuart_close(void);
// stop the port, hold rts low and tx high until release, open or close
// keep is asked with interrupts locked, false leaves the pins alone
int sp1_hciuart_rts_strap(bool hold_low, bool (*keep)(void));
// finishes a close that had to leave dma or the clock running
void sp1_hciuart_poll_close(void);
// any thread, blocks until the bytes left or the controller held cts for timeout_ms
int sp1_hciuart_send(const uint8_t *data, size_t n, uint32_t timeout_ms);
// one reader, returns what is there
size_t sp1_hciuart_read(uint8_t *dst, size_t n);
// wakes on received bytes or a kick
void sp1_hciuart_wait(uint32_t timeout_ms);
void sp1_hciuart_kick(void);
uint32_t sp1_hciuart_bytes(void);
uint32_t sp1_hciuart_errors(void);

#endif
