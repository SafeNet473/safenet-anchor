/*
 * SafeNet Test 1 — nRF52840 UART echo (async/DMA).
 *
 * The UARTE's EasyDMA writes received bytes straight into rx_buf[], so the CPU
 * only runs once per buffer/idle timeout instead of once per byte (the
 * interrupt-driven version overran ~36 % of bytes at 1 Mbaud).
 * RX chunks go into a ring buffer; TX drains it with uart_tx() (also DMA).
 * All callbacks run in the UARTE0 ISR, so the ring buffer has one context.
 */
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/sys/ring_buffer.h>
#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(echo, LOG_LEVEL_INF);

#define RX_CHUNK      256
#define RX_TIMEOUT_US 50    /* ~5 idle bytes at 1 Mbaud: flush a partial buffer */
#define TX_CHUNK      256

static const struct device *uart = DEVICE_DT_GET(DT_NODELABEL(uart0));
RING_BUF_DECLARE(rb, 4096);
static uint8_t rx_buf[2][RX_CHUNK];
static uint8_t next_rx;
static bool tx_busy;

static volatile uint32_t rx_bytes, tx_bytes, overflows;
/* Reasons from UART_RX_STOPPED: bytes lost/damaged in hardware. */
static volatile uint32_t err_overrun, err_framing, err_parity, err_break, rx_restarts;

static void start_tx(const struct device *dev)
{
	uint8_t *p;
	uint32_t len = ring_buf_get_claim(&rb, &p, TX_CHUNK);

	if (len == 0) {
		ring_buf_get_finish(&rb, 0);
		tx_busy = false;
		return;
	}
	tx_busy = true;
	if (uart_tx(dev, p, len, SYS_FOREVER_US) != 0) {
		ring_buf_get_finish(&rb, 0);
		tx_busy = false;
	}
}

static void uart_cb(const struct device *dev, struct uart_event *evt, void *user_data)
{
	switch (evt->type) {
	case UART_RX_RDY: {
		const uint8_t *d = evt->data.rx.buf + evt->data.rx.offset;
		uint32_t n = evt->data.rx.len;
		uint32_t put = ring_buf_put(&rb, d, n);

		rx_bytes += n;
		if (put < n) {
			overflows += n - put;
		}
		if (!tx_busy) {
			start_tx(dev);
		}
		break;
	}
	case UART_RX_BUF_REQUEST:
		/* Hand the driver the other buffer so reception never pauses. */
		uart_rx_buf_rsp(dev, rx_buf[next_rx], RX_CHUNK);
		next_rx ^= 1;
		break;
	case UART_TX_DONE:
	case UART_TX_ABORTED:
		ring_buf_get_finish(&rb, evt->data.tx.len);
		tx_bytes += evt->data.tx.len;
		start_tx(dev);
		break;
	case UART_RX_STOPPED: {
		enum uart_rx_stop_reason r = evt->data.rx_stop.reason;

		if (r & UART_ERROR_OVERRUN) err_overrun++;
		if (r & UART_ERROR_FRAMING) err_framing++;
		if (r & UART_ERROR_PARITY)  err_parity++;
		if (r & UART_BREAK)         err_break++;
		break;
	}
	case UART_RX_DISABLED:
		/* Driver stops RX after an error; restart it. */
		rx_restarts++;
		next_rx = 1;
		uart_rx_enable(dev, rx_buf[0], RX_CHUNK, RX_TIMEOUT_US);
		break;
	default:
		break;
	}
}

int main(void)
{
	if (!device_is_ready(uart)) {
		LOG_ERR("uart0 not ready");
		return 0;
	}
	uart_callback_set(uart, uart_cb, NULL);
	next_rx = 1;
	int err = uart_rx_enable(uart, rx_buf[0], RX_CHUNK, RX_TIMEOUT_US);
	if (err) {
		LOG_ERR("uart_rx_enable: %d", err);
		return 0;
	}
	LOG_INF("SafeNet UART echo ready (async/DMA)");

	uint32_t prev_rx = 0;

	while (1) {
		k_sleep(K_SECONDS(5));
		uint32_t rx = rx_bytes;
		LOG_INF("rx=%u (+%u) tx=%u overflow=%u err ovr=%u fe=%u par=%u brk=%u restarts=%u",
			rx, rx - prev_rx, tx_bytes, overflows,
			err_overrun, err_framing, err_parity, err_break, rx_restarts);
		prev_rx = rx;
	}
}
