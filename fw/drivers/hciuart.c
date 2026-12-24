#include "hciuart.h"
#include "bytes.h"

#include <errno.h>
#include <string.h>
#include <hal/nrf_gpio.h>
#include <zephyr/device.h>
#include <zephyr/drivers/clock_control/nrf_clock_control.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/ring_buffer.h>

#define RX_DMA      512U
#define RX_DMA_CNT  3U
#define RX_IDLE_US  1000
#define STOP_MS     50U
#define HFXO_MS     15
#define RTS_PIN     NRF_GPIO_PIN_MAP(1, 1)
#define TX_PIN      NRF_GPIO_PIN_MAP(1, 2)

static const struct device *const g_uart = DEVICE_DT_GET(DT_NODELABEL(uart0));
// the straps need a driver that disables the uarte and lets go of its pins once both directions stop
BUILD_ASSERT(IS_ENABLED(CONFIG_UART_0_ASYNC));
BUILD_ASSERT(IS_ENABLED(CONFIG_UART_0_NRF_ASYNC_LOW_POWER));
BUILD_ASSERT(!IS_ENABLED(CONFIG_PM_DEVICE));
BUILD_ASSERT(IS_ENABLED(CONFIG_PINCTRL_KEEP_SLEEP_STATE));

RING_BUF_DECLARE(g_hci_rb, 4096);
static uint8_t g_rx_dma[RX_DMA_CNT][RX_DMA] __aligned(4);
static uint8_t g_rx_used;            // dma buffers the driver holds
static bool g_open;
static bool g_strapped;              // rts and tx are plain gpios
static bool g_close_pending;         // a close still has dma or the clock to release
static volatile bool g_rx_off = true;
static volatile bool g_rx_stuck;     // a stop never finished, dma may still write
static uint32_t g_rx_bytes;
static uint32_t g_rx_err;
static K_SEM_DEFINE(g_rx_sem, 0, 1);
static K_SEM_DEFINE(g_rx_down, 0, 1);

static uint8_t g_tx[SP1_HCIUART_TX] __aligned(4);
static int g_tx_result;
static volatile bool g_tx_busy;      // dma may still read g_tx
static K_MUTEX_DEFINE(g_tx_lock);
static K_SEM_DEFINE(g_tx_done, 0, 1);

// the internal oscillator is up to 8 percent off, too far for 1 mbaud
static struct onoff_client g_hfxo;
static bool g_hfxo_on;

static int hfxo(bool on)
{
	const struct device *clk = DEVICE_DT_GET(DT_NODELABEL(hfclk));
	int res = 0;

	if (on == g_hfxo_on) return 0;
	if (!on) {
		if (g_rx_stuck) return -EBUSY;
		const int err = nrf_clock_control_cancel_or_release(clk, NULL, &g_hfxo);

		if (err >= 0) g_hfxo_on = false;
		return err < 0 ? err : 0;
	}
	sys_notify_init_spinwait(&g_hfxo.notify);
	int err = nrf_clock_control_request(clk, NULL, &g_hfxo);

	if (err < 0) return err;
	for (int i = 0; (err = sys_notify_fetch_result(&g_hfxo.notify, &res)) == -EAGAIN && i < HFXO_MS; ++i) k_msleep(1);
	if (!err) err = res;
	if (err < 0) {
		(void)nrf_clock_control_cancel_or_release(clk, NULL, &g_hfxo);
		return err == -EAGAIN ? -ETIMEDOUT : err;
	}
	g_hfxo_on = true;
	return 0;
}

// call with interrupts locked, every buffer the driver holds may still land in the ring
static uint8_t *take_dma(void)
{
	if (ring_buf_space_get(&g_hci_rb) < (POPCOUNT(g_rx_used) + 1U) * RX_DMA) return NULL;
	for (unsigned i = 0; i < RX_DMA_CNT; ++i) {
		if (g_rx_used & BIT(i)) continue;
		g_rx_used |= (uint8_t)BIT(i);
		return g_rx_dma[i];
	}
	return NULL;
}

static uint8_t dma_bit(const uint8_t *buf)
{
	for (unsigned i = 0; i < RX_DMA_CNT; ++i) {
		if (buf == g_rx_dma[i]) return (uint8_t)BIT(i);
	}
	return 0U;
}

// each run ends where the ring wraps
static size_t ring_copy(uint8_t *data, size_t n, bool in)
{
	size_t done = 0U;

	while (done < n) {
		uint8_t *at;
		const size_t left = n - done;
		const size_t run = MIN(left, in ? ring_buf_put_ptr(&g_hci_rb, &at, 0U) : ring_buf_get_ptr(&g_hci_rb, &at, 0U));

		if (!run) break;
		if (in) {
			sp1_bytes(at, data + done, run);
			ring_buf_commit(&g_hci_rb, run);
		} else {
			sp1_bytes(data + done, at, run);
			ring_buf_consume(&g_hci_rb, run);
		}
		done += run;
	}
	return done;
}

static void on_uart(const struct device *dev, struct uart_event *evt, void *user)
{
	ARG_UNUSED(user);

	switch (evt->type) {
	case UART_TX_DONE:
	case UART_TX_ABORTED:
		g_tx_result = evt->type == UART_TX_DONE ? 0 : -ETIMEDOUT;
		g_tx_busy = false;
		k_sem_give(&g_tx_done);
		if (g_close_pending) k_sem_give(&g_rx_sem);
		break;
	case UART_RX_RDY:
		(void)ring_copy(evt->data.rx.buf + evt->data.rx.offset, evt->data.rx.len, true);
		g_rx_bytes += evt->data.rx.len;
		k_sem_give(&g_rx_sem);
		break;
	case UART_RX_BUF_REQUEST: {
		const unsigned key = irq_lock();
		uint8_t *next = take_dma();

		if (next && uart_rx_buf_rsp(dev, next, RX_DMA)) g_rx_used &= (uint8_t)~dma_bit(next);
		irq_unlock(key);
		break;
	}
	case UART_RX_BUF_RELEASED:
		g_rx_used &= (uint8_t)~dma_bit(evt->data.rx_buf.buf);
		break;
	case UART_RX_STOPPED:
		g_rx_err++;
		break;
	case UART_RX_DISABLED:
		g_rx_off = true;
		g_rx_stuck = false;
		k_sem_give(&g_rx_down);
		k_sem_give(&g_rx_sem);
		break;
	default:
		break;
	}
}

static int rx_start(void)
{
	const unsigned key = irq_lock();
	uint8_t *buf = take_dma();
	int err = buf ? 0 : -ENOBUFS;

	if (buf) {
		g_rx_off = false;
		err = uart_rx_enable(g_uart, buf, RX_DMA, RX_IDLE_US);
		if (err) {
			g_rx_off = true;
			g_rx_used = 0U;
		}
	}
	irq_unlock(key);
	return err;
}

int sp1_hciuart_init(void)
{
	return device_is_ready(g_uart) ? uart_callback_set(g_uart, on_uart, NULL) : -ENODEV;
}

static bool tx_idle(uint32_t timeout_ms)
{
	if (g_tx_busy) (void)k_sem_take(&g_tx_done, K_MSEC(timeout_ms));
	return !g_tx_busy;
}

static int rx_stop_locked(void)
{
	int err = 0;

	k_sem_reset(&g_rx_down);
	if (!g_rx_off) {
		err = uart_rx_disable(g_uart);
		// out of buffers the driver stops by itself and refuses, its event is still on the way
		if (err == -EALREADY || err == -EFAULT) err = 0;
		if (!err && k_sem_take(&g_rx_down, K_MSEC(STOP_MS))) err = -ETIMEDOUT;
	}
	const unsigned key = irq_lock();

	g_rx_stuck = !g_rx_off;
	if (g_rx_off) {
		ring_buf_reset(&g_hci_rb);
		g_rx_used = 0U;
		err = 0;
	}
	irq_unlock(key);
	return err;
}

// back to the sleep state the driver left them in
static void unstrap_locked(void)
{
	if (!g_strapped) return;
	nrf_gpio_cfg_default(RTS_PIN);
	nrf_gpio_cfg_default(TX_PIN);
	g_strapped = false;
}

// call with g_tx_lock held, after a failure dma may still own its buffers
static int stop_locked(void)
{
	g_open = false;
	return tx_idle(STOP_MS) ? rx_stop_locked() : -EBUSY;
}

int sp1_hciuart_open(uint32_t baud)
{
	const struct uart_config cfg = {
		.baudrate = baud,
		.parity = UART_CFG_PARITY_NONE,
		.stop_bits = UART_CFG_STOP_BITS_1,
		.data_bits = UART_CFG_DATA_BITS_8,
		.flow_ctrl = UART_CFG_FLOW_CTRL_RTS_CTS,
	};

	k_mutex_lock(&g_tx_lock, K_FOREVER);
	int err = stop_locked();

	// tx stays high until reception takes the pin over, a gap would look like a start bit
	if (g_strapped) nrf_gpio_cfg_default(RTS_PIN);
	if (!err) err = hfxo(true);
	if (!err) {
		err = uart_configure(g_uart, &cfg);
		if (!err) err = rx_start();
		if (err) (void)hfxo(false);
	}
	if (err) unstrap_locked();
	g_strapped = false;
	g_open = !err;
	if (g_open) g_close_pending = false;
	k_mutex_unlock(&g_tx_lock);
	return err;
}

int sp1_hciuart_rts_strap(bool hold_low, bool (*keep)(void))
{
	int err = 0;

	k_mutex_lock(&g_tx_lock, K_FOREVER);
	if (hold_low) {
		err = stop_locked();
		const unsigned key = irq_lock();

		if (!err && keep && !keep()) err = -ECANCELED;
		// with both directions stopped the driver has disabled the uarte, so gpio owns the pins
		if (!err) {
			nrf_gpio_pin_clear(RTS_PIN);
			nrf_gpio_cfg_output(RTS_PIN);
			// a floating line would look like a start bit to the baud detector
			nrf_gpio_pin_set(TX_PIN);
			nrf_gpio_cfg_output(TX_PIN);
			g_strapped = true;
		}
		irq_unlock(key);
	} else {
		unstrap_locked();
	}
	k_mutex_unlock(&g_tx_lock);
	return err;
}

void sp1_hciuart_close(void)
{
	k_mutex_lock(&g_tx_lock, K_FOREVER);
	g_close_pending = true;
	unstrap_locked();
	if (stop_locked() == 0 && hfxo(false) == 0) g_close_pending = false;
	k_mutex_unlock(&g_tx_lock);
}

void sp1_hciuart_poll_close(void)
{
	// a send can hold the lock for long, the reader only waits for it with a close to finish
	if (!g_close_pending) return;
	// the mutex nests, so an open cannot slip in between the check and the close
	k_mutex_lock(&g_tx_lock, K_FOREVER);
	if (g_close_pending && !g_open && !g_rx_stuck && !g_tx_busy) sp1_hciuart_close();
	k_mutex_unlock(&g_tx_lock);
}

int sp1_hciuart_send(const uint8_t *data, size_t n, uint32_t timeout_ms)
{
	if (!data || !n || n > sizeof(g_tx)) return -EINVAL;
	k_mutex_lock(&g_tx_lock, K_FOREVER);
	int err = !g_open ? -ENODEV : tx_idle(STOP_MS) ? 0 : -EBUSY;

	if (!err) {
		memcpy(g_tx, data, n);
		k_sem_reset(&g_tx_done);
		g_tx_busy = true;
		err = uart_tx(g_uart, g_tx, n, (int32_t)(timeout_ms * 1000U));
		if (err) g_tx_busy = false;
	}
	if (!err) {
		// the driver aborts on its own timer, the slack only covers a lost event
		if (!tx_idle(timeout_ms + 20U)) {
			(void)uart_tx_abort(g_uart);
			(void)tx_idle(STOP_MS);
		}
		err = g_tx_busy ? -EIO : g_tx_result;
	}
	k_mutex_unlock(&g_tx_lock);
	return err;
}

size_t sp1_hciuart_read(uint8_t *dst, size_t n)
{
	unsigned key = irq_lock();
	const size_t got = ring_copy(dst, n, false);

	irq_unlock(key);
	// reception stops when the ring runs low or the line glitches
	if (g_open && g_rx_off) (void)rx_start();
	return got;
}

void sp1_hciuart_wait(uint32_t timeout_ms) { (void)k_sem_take(&g_rx_sem, K_MSEC(timeout_ms)); }
void sp1_hciuart_kick(void) { k_sem_give(&g_rx_sem); }
uint32_t sp1_hciuart_bytes(void) { return g_rx_bytes; }
uint32_t sp1_hciuart_errors(void) { return g_rx_err; }
