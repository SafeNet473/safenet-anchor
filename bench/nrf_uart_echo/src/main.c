#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/sys/ring_buffer.h>
#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(echo, LOG_LEVEL_INF);

static const struct device *uart = DEVICE_DT_GET(DT_NODELABEL(uart0));
RING_BUF_DECLARE(rb, 2048);
static volatile uint32_t rx_bytes, tx_bytes, overflows;

static void uart_cb(const struct device *dev, void *user_data)
{
	while (uart_irq_update(dev) && uart_irq_is_pending(dev)) {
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

	while (1) {
		k_sleep(K_SECONDS(5));
		LOG_INF("rx=%u tx=%u overflow=%u", rx_bytes, tx_bytes, overflows);
	}
}
