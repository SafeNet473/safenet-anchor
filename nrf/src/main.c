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
 * The ESP forwards all but NRF_STATUS through the mesh to the root. It also
 * delivers the root's VOICE_* messages here.
 *
 * LED (P0.15): solid while a wearable was heard in the last window, short
 * blink every 2 s otherwise. */
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/logging/log.h>

#include "safenet_proto.h"
#include "sn_esp_link.h"
#include "sn_scan.h"
#include "sn_sightings.h"
#if defined(CONFIG_SN_VOICE_LOOPBACK)
#include "sn_voice.h"
#endif

LOG_MODULE_REGISTER(anchor, LOG_LEVEL_INF);

static const struct gpio_dt_spec led = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);

/* ---- UART to the ESP ---------------------------------------------------- */

static void queue_evt(uint8_t type, const void *body, uint8_t len)
{
	if (sn_esp_link_send(type, body, len)) {
		LOG_WRN("link queue full, dropped type %u", type);
	}
}

#if defined(CONFIG_SN_VOICE_LOOPBACK)
static void voice_state(const sn_voice_state_t *st)
{
	queue_evt(SN_T_VOICE_STATE, st, sizeof(*st));
}

static void voice_up(const uint8_t *payload, size_t n)
{
	(void)sn_esp_link_send(SN_T_VOICE_UP, payload, n); /* counted by the link */
}
#endif

/* Link rx thread. Root messages only, already checked. */
static void from_esp(const sn_hdr_t *h, const uint8_t *body, size_t n)
{
#if defined(CONFIG_SN_VOICE_LOOPBACK)
	const uint8_t *p = body + sizeof(*h);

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
#else
	ARG_UNUSED(h);
	ARG_UNUSED(body);
	ARG_UNUSED(n);
#endif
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

	if (!gpio_is_ready_dt(&led)) {
		LOG_ERR("LED not ready");
		return 0;
	}
	err = sn_esp_link_init(from_esp);
	if (err) {
		return 0;
	}
	gpio_pin_configure_dt(&led, GPIO_OUTPUT_INACTIVE);

	err = bt_enable(NULL);
	if (err) {
		LOG_ERR("bt_enable: %d", err);
		return 0;
	}
	LOG_INF("SafeNet anchor %d ready", CONFIG_SN_ANCHOR_ID);
#if defined(CONFIG_SN_VOICE_LOOPBACK)
	sn_voice_init(voice_state, voice_up);
	LOG_WRN("voice loopback test build: no calls, frames are echoed to the root");
#endif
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
