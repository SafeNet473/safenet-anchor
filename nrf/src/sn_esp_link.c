/* Anchor nRF <-> anchor ESP over uart0 (sn_link.h framing), async/DMA both ways.
 * See sn_esp_link.h. */
#include <errno.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/sys/ring_buffer.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/logging/log.h>

#include "sn_prov.h"
#include "sn_esp_link.h"

LOG_MODULE_REGISTER(sn_esp_link, LOG_LEVEL_INF);

#define RX_CHUNK      128
#define RX_TIMEOUT_US 50   /* ~5 idle bytes at 1 Mbaud: flush a partial buffer */
#define TXQ_DEPTH     24

/* The ESP link: the sn-esp-uart alias where a board overlay sets one (the
 * nRF5340 DK's console owns uart0), uart0 otherwise. */
#if DT_NODE_EXISTS(DT_ALIAS(sn_esp_uart))
static const struct device *uart = DEVICE_DT_GET(DT_ALIAS(sn_esp_uart));
#else
static const struct device *uart = DEVICE_DT_GET(DT_NODELABEL(uart0));
#endif

struct tx_item {
	uint8_t type;
	uint8_t len;
	uint8_t payload[SN_ESP_LINK_MAX_PAYLOAD];
};
K_MSGQ_DEFINE(tx_q, sizeof(struct tx_item), TXQ_DEPTH, 1);

RING_BUF_DECLARE(rx_rb, 2048);
static uint8_t rx_buf[2][RX_CHUNK];
static uint8_t next_rx;
static sn_esp_rx_cb_t rx_cb;

static K_SEM_DEFINE(rx_sem, 0, 1);
static K_SEM_DEFINE(tx_done, 0, 1);

static struct sn_esp_link_stats st;
static uint32_t rx_overflow;

static void uart_cb(const struct device *dev, struct uart_event *evt, void *user_data)
{
	switch (evt->type) {
	case UART_RX_RDY:
		if (ring_buf_put(&rx_rb, evt->data.rx.buf + evt->data.rx.offset, evt->data.rx.len) <
		    evt->data.rx.len) {
			rx_overflow++;
		}
		k_sem_give(&rx_sem);
		break;
	case UART_RX_BUF_REQUEST:
		uart_rx_buf_rsp(dev, rx_buf[next_rx], RX_CHUNK);
		next_rx ^= 1;
		break;
	case UART_TX_DONE:
	case UART_TX_ABORTED:
		k_sem_give(&tx_done);
		break;
	case UART_RX_DISABLED:
		/* The driver stops RX after an error: restart it. */
		next_rx = 1;
		uart_rx_enable(dev, rx_buf[0], RX_CHUNK, RX_TIMEOUT_US);
		break;
	default:
		break;
	}
}

static void tx_thread(void *a, void *b, void *c)
{
	/* EasyDMA reads from RAM until TX_DONE: keep the frame static. */
	static uint8_t frame[SN_LINK_FRAME_MAX(SN_LINK_MAX_BODY)];
	static uint8_t body[SN_LINK_MAX_BODY];
	static struct tx_item it;
	uint16_t seq = 0; /* one counter for every type: (src_id, seq) stays unique */

	while (1) {
		k_msgq_get(&tx_q, &it, K_FOREVER);

		sn_hdr_t h = {
			.ver = SN_PROTO_VER,
			.src_id = sn_prov_device_id(),
			.dest_id = SN_ID_ROOT,
			.type = it.type,
			.seq = sys_cpu_to_le16(seq++),
			.len = it.len,
		};

		memcpy(body, &h, sizeof(h));
		memcpy(body + sizeof(h), it.payload, it.len);

		size_t n = sn_link_pack(body, sizeof(h) + it.len, frame);

		k_sem_reset(&tx_done);
		int err = uart_tx(uart, frame, n, SYS_FOREVER_US);

		if (err || k_sem_take(&tx_done, K_MSEC(50))) {
			if (!err) {
				uart_tx_abort(uart);
			}
			st.tx_err++;
			continue;
		}
		st.sent++;
	}
}
K_THREAD_DEFINE(esp_link_tx, 2048, tx_thread, NULL, NULL, NULL, 6, 0, -1);

/* Frames end at 0x00 (COBS), exactly as on the ESP side. */
static void rx_thread(void *a, void *b, void *c)
{
	static uint8_t frame[SN_LINK_FRAME_MAX(SN_LINK_MAX_BODY)];
	static uint8_t body[SN_LINK_MAX_BODY + 2];
	uint8_t chunk[64];
	size_t fl = 0;
	bool skipping = false;
	uint32_t n;

	while (1) {
		k_sem_take(&rx_sem, K_FOREVER);
		while ((n = ring_buf_get(&rx_rb, chunk, sizeof(chunk))) > 0) {
			for (uint32_t i = 0; i < n; i++) {
				if (chunk[i] != 0x00) {
					if (fl < sizeof(frame)) {
						frame[fl++] = chunk[i];
					} else {
						skipping = true;
					}
					continue;
				}
				if (!skipping && fl > 0) {
					size_t bl = sn_link_unpack(frame, fl, body);
					sn_hdr_t h;

					if (bl >= sizeof(h)) {
						memcpy(&h, body, sizeof(h));
					}
					if (bl >= sizeof(h) && h.ver == SN_PROTO_VER &&
					    sizeof(h) + h.len == bl) {
						st.rx_ok++;
						if (rx_cb) {
							rx_cb(&h, body, bl);
						}
					} else {
						st.rx_bad++;
					}
				}
				fl = 0;
				skipping = false;
			}
		}
	}
}
/* Big stack: the callback runs sn_voice (Bluetooth host calls on VOICE_CLOSE). */
K_THREAD_DEFINE(esp_link_rx, 4096, rx_thread, NULL, NULL, NULL, 6, 0, -1);

int sn_esp_link_init(sn_esp_rx_cb_t cb)
{
	if (!device_is_ready(uart)) {
		LOG_ERR("uart0 not ready");
		return -ENODEV;
	}
	rx_cb = cb;
	uart_callback_set(uart, uart_cb, NULL);
	next_rx = 1;
	int err = uart_rx_enable(uart, rx_buf[0], RX_CHUNK, RX_TIMEOUT_US);

	if (err) {
		LOG_ERR("uart_rx_enable: %d", err);
		return err;
	}
	k_thread_start(esp_link_tx);
	k_thread_start(esp_link_rx);
	return 0;
}

int sn_esp_link_send(uint8_t type, const void *payload, uint8_t len)
{
	struct tx_item it = {.type = type, .len = len};

	if (len > SN_ESP_LINK_MAX_PAYLOAD) {
		return -EINVAL;
	}
	memcpy(it.payload, payload, len);
	if (k_msgq_put(&tx_q, &it, K_NO_WAIT)) {
		st.dropped++;
		return -ENOMEM;
	}
	return 0;
}

void sn_esp_link_stats(struct sn_esp_link_stats *out)
{
	*out = st;
}
