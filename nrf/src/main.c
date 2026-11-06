/* SafeNet anchor, nRF52840 side.
 *
 * Scans for SafeNet wearables all the time (sn_scan) and never connects, so
 * every anchor in range hears the same wearable. Tells the ESP over UART:
 *   SN_T_SIGHTING   one per wearable heard, every SN_SIGHT_WINDOW_MS; this is
 *                   also the presence heartbeat: no sighting = not heard
 *   SN_T_ALERT      {wearable_id, kind, event_seq, rssi} when a wearable's
 *                   advertised event_seq changes (fall / SOS)
 *   SN_T_NRF_STATUS every SN_NRF_STATUS_MS, so the ESP knows our anchor ID and
 *                   that we're alive even with no wearable around
 * The ESP forwards all but NRF_STATUS through the mesh to the root.
 *
 * LED (P0.15): solid while a wearable was heard in the last window, short
 * blink every 2 s otherwise. */
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/logging/log.h>

#include "safenet_proto.h"
#include "sn_link.h"
#include "sn_scan.h"
#include "sn_sightings.h"

LOG_MODULE_REGISTER(anchor, LOG_LEVEL_INF);

static const struct device *uart = DEVICE_DT_GET(DT_NODELABEL(uart0));
static const struct gpio_dt_spec led = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);

/* ---- UART to the ESP ---------------------------------------------------- */

#define EVT_MAX MAX(MAX(sizeof(sn_sighting_t), sizeof(sn_alert_t)), sizeof(sn_nrf_status_t))

struct sn_evt {
	uint8_t type;
	uint8_t len;
	uint8_t body[EVT_MAX];
};
K_MSGQ_DEFINE(evt_q, sizeof(struct sn_evt), SN_SIGHT_MAX_WEARABLES + 4, 4);
static uint32_t n_dropped;
static K_SEM_DEFINE(tx_done, 0, 1);

static void uart_cb(const struct device *dev, struct uart_event *evt, void *user_data)
{
	if (evt->type == UART_TX_DONE || evt->type == UART_TX_ABORTED) {
		k_sem_give(&tx_done);
	}
}

static void send_evt(const struct sn_evt *e)
{
	static uint16_t seq;
	/* EasyDMA reads from RAM until TX_DONE: keep the frame static. */
	static uint8_t frame[SN_LINK_FRAME_MAX(sizeof(sn_hdr_t) + EVT_MAX)];
	uint8_t body[sizeof(sn_hdr_t) + EVT_MAX];
	sn_hdr_t h = {
		.ver = SN_PROTO_VER,
		.src_id = CONFIG_SN_ANCHOR_ID,
		.dest_id = SN_ID_ROOT,
		.type = e->type,
		.seq = sys_cpu_to_le16(seq),
		.len = e->len,
	};

	memcpy(body, &h, sizeof(h));
	memcpy(body + sizeof(h), e->body, e->len);

	size_t n = sn_link_pack(body, sizeof(h) + e->len, frame);
	int err = uart_tx(uart, frame, n, SYS_FOREVER_US);

	if (err || k_sem_take(&tx_done, K_MSEC(50))) {
		LOG_ERR("uart tx failed (%d)", err);
		return;
	}
	if (e->type == SN_T_ALERT) {
		const sn_alert_t *al = (const sn_alert_t *)e->body;

		LOG_WRN("-> ALERT wearable=%u kind=%u event_seq=%u rssi=%d seq=%u (%u B)",
			al->wearable_id, al->kind, sys_le16_to_cpu(al->event_seq), al->rssi,
			seq, n);
	} else if (e->type == SN_T_SIGHTING) {
		const sn_sighting_t *s = (const sn_sighting_t *)e->body;

		LOG_INF("-> SIGHTING wearable=%u avg=%d max=%d n=%u event_seq=%u flags=0x%02x seq=%u",
			s->wearable_id, s->rssi_avg, s->rssi_max, s->n_heard,
			sys_le16_to_cpu(s->event_seq), s->flags, seq);
	} else {
		LOG_DBG("-> type %u seq=%u (%u B)", e->type, seq, n);
	}
	LOG_HEXDUMP_DBG(frame, n, "frame");
	seq++;
}

/* BT callbacks only queue; this thread does the (blocking) UART work. */
static void tx_thread(void)
{
	struct sn_evt e;

	while (1) {
		k_msgq_get(&evt_q, &e, K_FOREVER);
		send_evt(&e);
	}
}
K_THREAD_DEFINE(tx_tid, 1024, tx_thread, NULL, NULL, NULL, 7, 0, 0);

static void queue_evt(uint8_t type, const void *body, uint8_t len)
{
	struct sn_evt e = {.type = type, .len = len};

	memcpy(e.body, body, len);
	if (k_msgq_put(&evt_q, &e, K_NO_WAIT)) {
		n_dropped++;
		LOG_WRN("event queue full, dropped type %u", type);
	}
}

/* ---- BLE: scan only, one sighting per wearable per window --------------- */

/* Last event_seq seen per wearable. The first sighting only sets the
 * baseline: an old event must not alert again after an anchor reboot. */
struct last_event {
	bool known;
	uint16_t seq;
};
static struct last_event last_event[256];

/* BT RX thread. */
static void on_heard(const struct sn_heard *h)
{
	struct last_event *le = &last_event[h->wearable_id];

	if (le->known && le->seq != h->event_seq) {
		sn_alert_t al = {
			.wearable_id = h->wearable_id,
			.kind = h->event_kind,
			.event_seq = sys_cpu_to_le16(h->event_seq),
			.rssi = h->rssi,
		};

		queue_evt(SN_T_ALERT, &al, sizeof(al));
	}
	le->known = true;
	le->seq = h->event_seq;
	sn_sightings_add(h);
}

int main(void)
{
	int err;

	if (!device_is_ready(uart) || !gpio_is_ready_dt(&led)) {
		LOG_ERR("uart0 or LED not ready");
		return 0;
	}
	uart_callback_set(uart, uart_cb, NULL);
	gpio_pin_configure_dt(&led, GPIO_OUTPUT_INACTIVE);

	err = bt_enable(NULL);
	if (err) {
		LOG_ERR("bt_enable: %d", err);
		return 0;
	}
	LOG_INF("SafeNet anchor %d ready", CONFIG_SN_ANCHOR_ID);
	sn_scan_start(on_heard);

	/* Status at boot, then every SN_NRF_STATUS_MS. */
	int64_t next_status = k_uptime_get();
	int64_t next_window = k_uptime_get() + SN_SIGHT_WINDOW_MS;
	uint32_t blink = 0;

	while (1) {
		if (k_uptime_get() >= next_status) {
			sn_nrf_status_t st = {
				.uptime_s = sys_cpu_to_le32((uint32_t)(k_uptime_get() / 1000)),
				.adv_heard = sys_cpu_to_le16((uint16_t)sn_scan_heard()),
				.link_dropped = sys_cpu_to_le16((uint16_t)n_dropped),
			};

			queue_evt(SN_T_NRF_STATUS, &st, sizeof(st));
			next_status += SN_NRF_STATUS_MS;
		}

		k_sleep(K_TIMEOUT_ABS_MS(next_window));
		next_window += SN_SIGHT_WINDOW_MS;

		sn_sighting_t s[SN_SIGHT_MAX_WEARABLES];
		size_t n = sn_sightings_take(s, ARRAY_SIZE(s));

		for (size_t i = 0; i < n; i++) {
			queue_evt(SN_T_SIGHTING, &s[i], sizeof(s[i]));
		}
		gpio_pin_set_dt(&led, n > 0 || (blink++ % 2) == 0);
		if (n == 0) {
			k_sleep(K_MSEC(50));
			gpio_pin_set_dt(&led, 0);
		}
	}
}
