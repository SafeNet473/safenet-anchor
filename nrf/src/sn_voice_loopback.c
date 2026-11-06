/* Test stand-in for sn_voice.c (CONFIG_SN_VOICE_LOOPBACK): no radio. Every
 * VOICE_DATA frame comes straight back as a VOICE_UP, so the root can measure
 * the UART and mesh path alone. Same API and state reports as the real thing. */
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/logging/log.h>

#include "sn_voice.h"

LOG_MODULE_REGISTER(sn_voice, LOG_LEVEL_INF);

static sn_voice_state_cb_t state_cb;
static sn_voice_up_cb_t up_cb;
static struct k_mutex lock;
static sn_voice_state_t st;
static uint16_t sent, up_frames;
static int64_t last_data_ms;

static void report(void)
{
	sn_voice_state_t out = st;

	out.sent = sys_cpu_to_le16(sent);
	out.up_frames = sys_cpu_to_le16(up_frames);
	if (state_cb) {
		state_cb(&out);
	}
}

static void set_state(uint8_t state, uint8_t reason)
{
	st.state = state;
	st.reason = reason;
	report();
	if (state == SN_VOICE_CLOSED) {
		st.state = SN_VOICE_IDLE;
		st.stream_id = 0;
	}
}

static void tick_handler(struct k_work *w);
static K_WORK_DELAYABLE_DEFINE(tick_work, tick_handler);

static void tick_handler(struct k_work *w)
{
	k_mutex_lock(&lock, K_FOREVER);
	if (st.state == SN_VOICE_STREAMING) {
		if (k_uptime_get() - last_data_ms > SN_VOICE_STARVE_MS) {
			set_state(SN_VOICE_CLOSED, SN_VOICE_R_STARVED);
		} else {
			report();
		}
	}
	k_mutex_unlock(&lock);
	k_work_reschedule(&tick_work, K_MSEC(SN_VOICE_STATE_MS));
}

int sn_voice_init(sn_voice_state_cb_t s, sn_voice_up_cb_t u)
{
	state_cb = s;
	up_cb = u;
	k_mutex_init(&lock);
	k_work_reschedule(&tick_work, K_MSEC(SN_VOICE_STATE_MS));
	return 0;
}

int sn_voice_open(uint8_t wearable_id, const sn_voice_open_t *o)
{
	k_mutex_lock(&lock, K_FOREVER);
	if (st.state == SN_VOICE_STREAMING && st.stream_id != o->stream_id) {
		sn_voice_state_t busy = st;

		busy.stream_id = o->stream_id;
		busy.state = SN_VOICE_CLOSED;
		busy.reason = SN_VOICE_R_BUSY;
		state_cb(&busy);
	} else if (st.state != SN_VOICE_STREAMING) {
		memset(&st, 0, sizeof(st));
		sent = 0;
		up_frames = 0;
		st.stream_id = o->stream_id;
		st.wearable_id = wearable_id;
		last_data_ms = k_uptime_get();
		set_state(SN_VOICE_CONNECTING, SN_VOICE_R_NONE);
		set_state(SN_VOICE_STREAMING, SN_VOICE_R_NONE);
		LOG_INF("stream %u open, wearable %u", o->stream_id, wearable_id);
	}
	k_mutex_unlock(&lock);
	return 0;
}

int sn_voice_data(const uint8_t *payload, size_t n)
{
	sn_voice_data_t d;
	uint8_t out[sizeof(d) + UINT8_MAX];

	if (n < sizeof(d)) {
		return -EINVAL;
	}
	memcpy(&d, payload, sizeof(d));
	if (d.frame_len == 0 || sizeof(d) + d.frame_len > sizeof(out) ||
	    sizeof(d) + (size_t)d.n_frames * d.frame_len != n) {
		return -EINVAL;
	}
	k_mutex_lock(&lock, K_FOREVER);
	if (st.state != SN_VOICE_STREAMING || st.stream_id != d.stream_id) {
		k_mutex_unlock(&lock);
		return 0;
	}
	last_data_ms = k_uptime_get();
	sent += d.n_frames;
	k_mutex_unlock(&lock);

	uint16_t first = sys_le16_to_cpu(d.first_frame);

	for (uint8_t i = 0; i < d.n_frames; i++) {
		sn_voice_data_t one = d;

		one.n_frames = 1;
		one.first_frame = sys_cpu_to_le16(first + i);
		memcpy(out, &one, sizeof(one));
		memcpy(out + sizeof(one), payload + sizeof(d) + (size_t)i * d.frame_len,
		       d.frame_len);
		up_frames++;
		up_cb(out, sizeof(one) + d.frame_len);
	}
	return 0;
}

int sn_voice_close(const sn_voice_close_t *c)
{
	k_mutex_lock(&lock, K_FOREVER);
	if (st.state == SN_VOICE_STREAMING && st.stream_id == c->stream_id) {
		set_state(SN_VOICE_CLOSED, SN_VOICE_R_ROOT_CLOSED);
	}
	k_mutex_unlock(&lock);
	return 0;
}

void sn_voice_get_state(sn_voice_state_t *out)
{
	*out = st;
}

void sn_voice_set_tx_power(int8_t dbm) {}
int8_t sn_voice_tx_power(void) { return 0; }
int sn_voice_link_info(int8_t *rssi, int8_t *conn_dbm, struct sn_iso_quality *q)
{
	*rssi = 0;
	*conn_dbm = INT8_MIN;
	memset(q, 0, sizeof(*q));
	return -ENOTCONN;
}
void sn_voice_test_drop(void) {}
