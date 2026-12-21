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
 * From the root: VOICE_* (sn_voice) and SN_T_CMD reminders, which we
 * advertise until the wearable acks them (sn_remind).
 * The ESP forwards all but NRF_STATUS through the mesh to the root. It also
 * delivers the root's VOICE_* messages here.
 *
 * LED (P0.15): solid while a wearable was heard in the last window, short
 * blink every 2 s otherwise.
 *
 * Test keys on the console: + / - step the voice link's TX power, = back to
 * CONFIG_SN_ANCHOR_TX_POWER_DBM, x drop the link (retry test), s status. */
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/console/console.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/logging/log.h>

#include "sn_prov.h"
#include "safenet_proto.h"
#include "sn_esp_link.h"
#include "sn_scan.h"
#include "sn_sightings.h"
#include "sn_voice.h"
#include "sn_remind.h"
#include "sn_txpower.h"
#include "sn_bench.h"

LOG_MODULE_REGISTER(anchor, LOG_LEVEL_INF);

static const struct gpio_dt_spec led = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);

/* ---- UART to the ESP ---------------------------------------------------- */

static void queue_evt(uint8_t type, const void *body, uint8_t len)
{
	if (sn_esp_link_send(type, body, len)) {
		LOG_WRN("link queue full, dropped type %u", type);
	}
}

static void voice_state(const sn_voice_state_t *st)
{
	queue_evt(SN_T_VOICE_STATE, st, sizeof(*st));
}

static void voice_up(const uint8_t *payload, size_t n)
{
	(void)sn_esp_link_send(SN_T_VOICE_UP, payload, n); /* counted by the link */
}

/* "SN ESP ..." on the USB console: the line goes to our ESP32 (sn_prov). */
static int prov_to_esp(const char *line, size_t n)
{
	return sn_esp_link_send(SN_T_PROV, line, (uint8_t)n);
}

/* Link rx thread. Root messages, and our ESP32's SN_T_PROV replies; already checked. */
static void from_esp(const sn_hdr_t *h, const uint8_t *body, size_t n)
{
	const uint8_t *p = body + sizeof(*h);

	ARG_UNUSED(n);

	switch (h->type) {
	case SN_T_VOICE_OPEN: {
		sn_voice_open_t o;

		if (h->len == sizeof(o)) {
			memcpy(&o, p, sizeof(o));
			sn_voice_open(h->dest_id, &o);
		}
		break;
	}
	case SN_T_VOICE_DATA:
		sn_voice_data(p, h->len);
		break;
	case SN_T_PROV:
		sn_prov_from_esp((const char *)p, h->len);
		break;
	case SN_T_CMD: {
		sn_cmd_remind_t c;

		if (h->len == sizeof(c)) {
			memcpy(&c, p, sizeof(c));
			sn_remind_cmd(&c);
		}
		break;
	}
	case SN_T_BENCH_CMD:
		if (IS_ENABLED(CONFIG_SN_BENCH_LINK)) {
			sn_bench_cmd(p, h->len);
		}
		break;
	case SN_T_VOICE_CLOSE: {
		sn_voice_close_t c;

		if (h->len == sizeof(c)) {
			memcpy(&c, p, sizeof(c));
			sn_voice_close(&c);
		}
		break;
	}
	default:
		break;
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
	sn_remind_heard(h->wearable_id, h->remind_ack);
	sn_sightings_add(h);
}

static void console_thread(void *a, void *b, void *c)
{
	console_init();
	while (1) {
		int ch = console_getchar();
		int8_t rssi, cdbm;

		if (sn_prov_console_char(ch)) {
			continue; /* an "SN ..." provisioning line, not a test key */
		}
		struct sn_iso_quality q;
		sn_voice_state_t st;
		int rerr;

		switch (ch) {
		case '+':
		case '-':
			sn_voice_set_tx_power(sn_txp_step(sn_voice_tx_power(), ch == '+' ? 1 : -1));
			LOG_WRN("voice TX power %d dBm", sn_voice_tx_power());
			break;
		case '=':
			sn_voice_set_tx_power(CONFIG_SN_ANCHOR_TX_POWER_DBM);
			LOG_WRN("voice TX power %d dBm", sn_voice_tx_power());
			break;
		case 'x':
			LOG_WRN("dropping the link (test)");
			sn_voice_test_drop();
			break;
		case 's':
			sn_voice_get_state(&st);
			rerr = sn_voice_link_info(&rssi, &cdbm, &q);
			LOG_INF("stream %u state %u: wearable rssi=%d dBm (%d), our tx %d dBm (want %d)",
				st.stream_id, st.state, rssi, rerr, cdbm, sn_voice_tx_power());
			LOG_INF("reminders pending: %d", sn_remind_pending());
			LOG_INF("cis: tx_unacked=%u flushed=%u last_sub=%u retx=%u crc=%u "
				"rx_unreceived=%u dup=%u", q.tx_unacked, q.tx_flushed, q.tx_last_sub,
				q.retransmitted, q.crc_error, q.rx_unreceived, q.duplicate);
			break;
		default:
			break;
		}
	}
}
K_THREAD_DEFINE(anchor_console, 2048, console_thread, NULL, NULL, NULL, 10, 0, 1000);

int main(void)
{
	int err;

	if (!gpio_is_ready_dt(&led)) {
		LOG_ERR("LED not ready");
		return 0;
	}
	sn_prov_load(); /* before the link: frames carry our provisioned anchor ID */
	err = sn_esp_link_init(from_esp);
	if (err) {
		return 0;
	}
	sn_prov_set_esp_link(prov_to_esp);
	gpio_pin_configure_dt(&led, GPIO_OUTPUT_INACTIVE);

	err = bt_enable(NULL);
	if (err) {
		LOG_ERR("bt_enable: %d", err);
		return 0;
	}
	LOG_INF("SafeNet anchor %d ready (company 0x%04x%s)", sn_prov_device_id(),
		sn_prov_company(), sn_prov_is_provisioned() ? "" : ", not provisioned");
	sn_voice_init(voice_state, voice_up);
	if (IS_ENABLED(CONFIG_SN_VOICE_LOOPBACK)) {
		LOG_WRN("voice loopback test build: no calls, frames are echoed to the root");
	}
	sn_remind_init();
	if (IS_ENABLED(CONFIG_SN_BENCH_LINK)) {
		sn_bench_init();
	}
	sn_scan_start(on_heard);

	/* Status at boot, then every SN_NRF_STATUS_MS. */
	int64_t next_status = k_uptime_get();
	int64_t next_window = k_uptime_get() + SN_SIGHT_WINDOW_MS;
	uint32_t blink = 0;
	struct sn_esp_link_stats link;

	while (1) {
		if (k_uptime_get() >= next_status) {
			sn_esp_link_stats(&link);

			sn_nrf_status_t st = {
				.uptime_s = sys_cpu_to_le32((uint32_t)(k_uptime_get() / 1000)),
				.adv_heard = sys_cpu_to_le16((uint16_t)sn_scan_heard()),
				.link_dropped = sys_cpu_to_le16((uint16_t)link.dropped),
				.company = sys_cpu_to_le16(sn_prov_is_provisioned() ? sn_prov_company() : 0),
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
		if (IS_ENABLED(CONFIG_SN_BENCH_LINK)) {
			sn_bench_report();
		}
		gpio_pin_set_dt(&led, n > 0 || (blink++ % 2) == 0);
		if (n == 0) {
			k_sleep(K_MSEC(50));
			gpio_pin_set_dt(&led, 0);
		}
	}
}
