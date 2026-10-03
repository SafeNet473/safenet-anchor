#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/sys/ring_buffer.h>
#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(echo, LOG_LEVEL_INF);

static const struct device *uart = DEVICE_DT_GET(DT_NODELABEL(uart0));
RING_BUF_DECLARE(rb, 2048);
static volatile uint32_t rx_bytes, tx_bytes, overflows;
/* UARTE hardware error flags: bytes lost/damaged before we ever read them. */
static volatile uint32_t err_overrun, err_framing, err_parity, err_break;

static void uart_cb(const struct device *dev, void *user_data)
{
	while (uart_irq_update(dev) && uart_irq_is_pending(dev)) {
		int err = uart_err_check(dev);
		if (err > 0) {
			if (err & UART_ERROR_OVERRUN) err_overrun++;
			if (err & UART_ERROR_FRAMING) err_framing++;
			if (err & UART_ERROR_PARITY)  err_parity++;
			if (err & UART_BREAK)         err_break++;
		}
		if (uart_irq_rx_ready(dev)) {
			uint8_t buf[64];
			int n = uart_fifo_read(dev, buf, sizeof(buf));
			rx_bytes += n;
			if (ring_buf_put(&rb, buf, n) < n) {
				overflows++;
			}
			uart_irq_tx_enable(dev);
		}
		if (uart_irq_tx_ready(dev)) {
			uint8_t *p;
			uint32_t len = ring_buf_get_claim(&rb, &p, 64);
			if (len == 0) {
				ring_buf_get_finish(&rb, 0);
				uart_irq_tx_disable(dev);
				continue;
			}
			int sent = uart_fifo_fill(dev, p, len);
			ring_buf_get_finish(&rb, sent);
			tx_bytes += sent;
		}
	}
}

int main(void)
{
	if (!device_is_ready(uart)) {
		LOG_ERR("uart0 not ready");
		return 0;
	}
	uart_irq_callback_set(uart, uart_cb);
	uart_irq_rx_enable(uart);
	LOG_INF("SafeNet UART echo ready");

	uint32_t prev_rx = 0;

	while (1) {
		k_sleep(K_SECONDS(5));
		uint32_t rx = rx_bytes;
		LOG_INF("rx=%u (+%u) tx=%u overflow=%u err ovr=%u fe=%u par=%u brk=%u",
			rx, rx - prev_rx, tx_bytes, overflows,
			err_overrun, err_framing, err_parity, err_break);
		prev_rx = rx;
	}
}
