/* Voice link, anchor side: see sn_voice.h. Built on LE_Audio's cis_duplex
 * central: plain ISO API, a new CIG per link, Wi-Fi channel kept out of the
 * channel map, short join interval then a longer call interval. */
#include <errno.h>
#include <stdlib.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gap.h>
#include <zephyr/bluetooth/hci_types.h>
#include <zephyr/bluetooth/iso.h>
#include <zephyr/net_buf.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/logging/log.h>

#include "sn_voice.h"
#include "sn_scan.h"
#include "sn_txpower.h"

LOG_MODULE_REGISTER(sn_voice, LOG_LEVEL_INF);

#define POLL_MS          20
#define TX_SDUS_QUEUED   2
#define CIS_SETUP_MS     2000
#define ATTEMPT_GAP_MS   50
#define ADDR_MAX_AGE_MS  5000
#define JOIN_INTERVAL    12  /* x 1.25 ms: a failed attempt ends after 6 of these */
#define CALL_INTERVAL    48
#define SUPERVISION      (SN_VOICE_SUPERVISION_MS / 10)
#define CREATE_TIMEOUT   100 /* x 10 ms: first join, give the scanner back after 1 s */
/* Rejoining: the wearable advertises every 30 ms once it notices the loss, so a
 * short attempt that misses it is better retried than waited out. */
#define REJOIN_TIMEOUT   30
#define MTU              CONFIG_BT_ISO_TX_MTU
#define JB               SN_VOICE_JBUF_FRAMES

NET_BUF_POOL_FIXED_DEFINE(tx_pool, TX_SDUS_QUEUED, BT_ISO_SDU_BUF_SIZE(MTU),
			  CONFIG_BT_CONN_TX_USER_DATA_SIZE, NULL);
static K_SEM_DEFINE(tx_slots, 0, TX_SDUS_QUEUED);

static sn_voice_state_cb_t state_cb;
static sn_voice_up_cb_t up_cb;

static struct bt_iso_chan iso_chan;
static struct bt_iso_chan_io_qos tx_qos, rx_qos;
static struct bt_iso_chan_qos qos = {.tx = &tx_qos, .rx = &rx_qos};
static struct bt_iso_cig *cig;
static struct bt_conn *volatile conn_ref;
static volatile bool acl_up, cis_up, connecting;
static bool scan_paused; /* supervisor thread only */
static volatile int8_t link_dbm = CONFIG_SN_ANCHOR_TX_POWER_DBM;
static volatile bool txp_dirty;
static volatile int8_t sel_conn = SN_TXP_NONE;
static volatile uint8_t last_disc_reason;
static uint16_t tx_seq;

/* The stream the root asked for. lock covers it, except the counters, which
 * only the BT and TX threads bump. */
static K_MUTEX_DEFINE(lock);
static struct {
	bool want;
	uint8_t stream_id, wearable_id, frame_len, prebuffer, dirs;
	uint8_t state, reason, attempts, reconnects;
	int64_t deadline_ms, next_attempt_ms, next_report_ms;
	int64_t last_data_ms;
	bool cis_requested;
	int64_t cis_deadline_ms;
	bool close_req;
	uint8_t close_reason;
} s;
static volatile int64_t last_valid_rx_ms;
static volatile uint16_t n_sent, n_late, n_under, n_up, n_up_missing, up_next;

/* ---- Jitter buffer (root frames by frame number) ------------------------ */

static struct {
	bool full;
	uint16_t num;
	uint8_t data[MTU];
} jb[JB];
static bool jb_playing;
static uint16_t jb_next;
static uint8_t jb_count;
static uint8_t jb_late_run; /* consecutive late frames */
static volatile uint16_t n_resync;

/* After this many late frames in a row, playback is behind for good (the mesh
 * delay grew after the start): start over with a fresh prebuffer. */
#define JB_LATE_RESYNC 8
static struct k_spinlock jb_lock;

static void jb_reset(void)
{
	k_spinlock_key_t key = k_spin_lock(&jb_lock);

	memset(jb, 0, sizeof(jb));
	jb_playing = false;
	jb_count = 0;
	jb_late_run = 0;
	k_spin_unlock(&jb_lock, key);
}

static void jb_put(uint16_t num, const uint8_t *data, uint8_t len, uint8_t prebuffer)
{
	k_spinlock_key_t key = k_spin_lock(&jb_lock);

	if (jb_playing) {
		int16_t ahead = (int16_t)(num - jb_next);

		if (ahead < 0) {
			n_late++;
			if (++jb_late_run < JB_LATE_RESYNC) {
				goto out;
			}
			/* Behind for good: refill from this frame. */
			memset(jb, 0, sizeof(jb));
			jb_playing = false;
			jb_count = 0;
			jb_next = num;
			n_resync++;
		}
		jb_late_run = 0;
		if (ahead >= JB) {
			/* The root restarted or we fell far behind: follow it. */
			memset(jb, 0, sizeof(jb));
			jb_next = num;
		}
	} else if (jb_count == 0 || (int16_t)(num - jb_next) < 0) {
		jb_next = num;
	}
	if (!jb[num % JB].full) {
		jb_count++;
	}
	jb[num % JB].full = true;
	jb[num % JB].num = num;
	memcpy(jb[num % JB].data, data, len);
	if (!jb_playing && jb_count >= MAX(prebuffer, 1)) {
		jb_playing = true;
	}
out:
	k_spin_unlock(&jb_lock, key);
}

/* One SDU slot: the frame due now, if it arrived. */
static bool jb_take(uint8_t *out, uint8_t len)
{
	bool ok = false;
	k_spinlock_key_t key = k_spin_lock(&jb_lock);

	if (jb_playing) {
		uint8_t i = jb_next % JB;

		if (jb[i].full && jb[i].num == jb_next) {
			memcpy(out, jb[i].data, len);
			ok = true;
		} else {
			n_under++;
		}
		if (jb[i].full) {
			jb[i].full = false;
			jb_count--;
		}
		jb_next++;
	}
	k_spin_unlock(&jb_lock, key);
	return ok;
}

/* ---- State reports ------------------------------------------------------ */

static void report(void)
{
	sn_voice_state_t st = {
		.stream_id = s.stream_id,
		.wearable_id = s.wearable_id,
		.state = s.state,
		.reason = s.reason,
		.sent = sys_cpu_to_le16(n_sent),
		.late = sys_cpu_to_le16(n_late),
		.underruns = sys_cpu_to_le16(n_under),
		.up_frames = sys_cpu_to_le16(n_up),
		.up_missing = sys_cpu_to_le16(n_up_missing),
		.attempts = s.attempts,
		.reconnects = s.reconnects,
	};

	if (state_cb) {
		state_cb(&st);
	}
}

static void set_state(uint8_t state, uint8_t reason)
{
	if (s.state == state && s.reason == reason) {
		return;
	}
	LOG_INF("stream %u: state %u -> %u reason %u (resyncs %u)", s.stream_id, s.state, state,
		reason, n_resync);
	s.state = state;
	s.reason = reason;
	report();
}

/* ---- ISO ---------------------------------------------------------------- */

static void iso_recv(struct bt_iso_chan *chan, const struct bt_iso_recv_info *info,
		     struct net_buf *buf)
{
	uint8_t p[sizeof(sn_voice_data_t) + MTU];
	uint8_t len = s.frame_len;
	uint16_t num = up_next++;

	if (!(info->flags & BT_ISO_FLAGS_VALID) || buf->len != len) {
		n_up_missing++;
		return;
	}
	last_valid_rx_ms = k_uptime_get();
	n_up++;

	sn_voice_data_t d = {
		.stream_id = s.stream_id, .n_frames = 1, .frame_len = len,
		.first_frame = sys_cpu_to_le16(num),
	};

	memcpy(p, &d, sizeof(d));
	memcpy(p + sizeof(d), buf->data, len);
	if (up_cb && (s.dirs & SN_VOICE_DIR_UP)) {
		up_cb(p, sizeof(d) + len);
	}
}

static void iso_sent(struct bt_iso_chan *chan)
{
	k_sem_give(&tx_slots);
}

static void iso_connected(struct bt_iso_chan *chan)
{
	const struct bt_iso_chan_path path = {
		.pid = BT_ISO_DATA_PATH_HCI,
		.format = BT_HCI_CODING_FORMAT_TRANSPARENT,
	};

	if (bt_iso_setup_data_path(chan, BT_HCI_DATAPATH_DIR_HOST_TO_CTLR, &path) ||
	    bt_iso_setup_data_path(chan, BT_HCI_DATAPATH_DIR_CTLR_TO_HOST, &path)) {
		LOG_ERR("CIS data path failed");
	}
	tx_seq = 0;
	last_valid_rx_ms = k_uptime_get();
	cis_up = true;
	k_sem_reset(&tx_slots);
	for (int i = 0; i < TX_SDUS_QUEUED; i++) {
		k_sem_give(&tx_slots);
	}
	LOG_INF("CIS up");
}

static void iso_disconnected(struct bt_iso_chan *chan, uint8_t reason)
{
	LOG_INF("CIS down: 0x%02x", reason);
	cis_up = false;
	/* A path left in place carries over to the next link and loses its packets. */
	(void)bt_iso_remove_data_path(chan, BT_HCI_DATAPATH_DIR_HOST_TO_CTLR);
	(void)bt_iso_remove_data_path(chan, BT_HCI_DATAPATH_DIR_CTLR_TO_HOST);
}

static struct bt_iso_chan_ops iso_ops = {
	.recv = iso_recv,
	.sent = iso_sent,
	.connected = iso_connected,
	.disconnected = iso_disconnected,
};

/* One frame slot every 10 ms on the local clock, which is the controller's
 * clock too. Pacing on the "sent" callbacks instead let playback run ahead
 * after every send and left nearly every root frame late. The slots only bound
 * how many SDUs wait in the controller. */
static void tx_thread(void *a, void *b, void *c)
{
	static uint8_t sdu[MTU];
	const k_ticks_t period = k_us_to_ticks_ceil64(10000);
	k_ticks_t next = 0;
	uint32_t n_err = 0;

	while (1) {
		if (!cis_up) {
			next = 0;
			k_sleep(K_MSEC(POLL_MS));
			continue;
		}
		if (next == 0) {
			next = k_uptime_ticks();
		}
		next += period;
		k_sleep(K_TIMEOUT_ABS_TICKS(next));

		uint8_t len = s.frame_len;

		if (!jb_take(sdu, len)) {
			memset(sdu, 0, len); /* filler: keeps the wearable's silence check meaningful */
		}
		if (k_sem_take(&tx_slots, K_NO_WAIT)) {
			tx_seq++; /* controller still holds two: drop this one */
			continue;
		}

		struct net_buf *buf = net_buf_alloc(&tx_pool, K_NO_WAIT);
		int err = -ENOMEM;

		if (buf) {
			net_buf_reserve(buf, BT_ISO_CHAN_SEND_RESERVE);
			net_buf_add_mem(buf, sdu, len);
			err = bt_iso_chan_send(&iso_chan, buf, tx_seq++);
			if (err >= 0) {
				n_sent++;
				continue;
			}
			net_buf_unref(buf);
		}
		if (n_err++ % 500 == 0) {
			LOG_WRN("ISO send: %d (%u errors)", err, n_err);
		}
		k_sem_give(&tx_slots);
	}
}
K_THREAD_DEFINE(voice_tx, 2048, tx_thread, NULL, NULL, NULL, 5, 0, 0);

/* ---- ACL ---------------------------------------------------------------- */

static void connected(struct bt_conn *conn, uint8_t err)
{
	if (conn != conn_ref) {
		return; /* not ours */
	}
	connecting = false;
	if (err) {
		LOG_INF("connect failed: 0x%02x", err);
		bt_conn_unref(conn_ref);
		conn_ref = NULL;
		return;
	}
	acl_up = true;
	if (!s.want) {
		/* The stream was closed while this attempt was in flight (a cancel
		 * or a move to another anchor): drop it before the wearable takes
		 * it for a new call. No lock here: s.want is a plain flag, and the
		 * supervisor drops any leftover link as a backstop. */
		LOG_WRN("ACL up after the stream closed: dropping it");
		(void)bt_conn_disconnect(conn, SN_VOICE_DISC_ENDED);
		return;
	}
	LOG_INF("ACL up");
}

static void disconnected(struct bt_conn *conn, uint8_t reason)
{
	if (conn != conn_ref) {
		return;
	}
	LOG_INF("ACL down: 0x%02x", reason);
	last_disc_reason = reason;
	acl_up = false;
	bt_conn_unref(conn_ref);
	conn_ref = NULL;
}

BT_CONN_CB_DEFINE(voice_conn_cbs) = {
	.connected = connected,
	.disconnected = disconnected,
};

static void avoid_wifi_channel(void)
{
	if (CONFIG_SN_WIFI_CHANNEL == 0) {
		return;
	}

	const int wifi_mhz = 2407 + 5 * CONFIG_SN_WIFI_CHANNEL;
	uint8_t map[5] = {0};
	int kept = 0;

	for (int ch = 0; ch < 37; ch++) {
		const int mhz = ch <= 10 ? 2404 + 2 * ch : 2428 + 2 * (ch - 11);

		if (abs(mhz - wifi_mhz) > 12) {
			map[ch / 8] |= BIT(ch % 8);
			kept++;
		}
	}
	LOG_INF("BLE channels kept: %d of 37, avoiding Wi-Fi channel %d: %d", kept,
		CONFIG_SN_WIFI_CHANNEL, bt_le_set_chan_map(map));
}

/* Lock held. */
static void start_attempt(int64_t now)
{
	bt_addr_le_t addr;
	struct bt_iso_chan *chans[] = {&iso_chan};
	struct bt_iso_cig_param cig_param = {
		.cis_channels = chans,
		.num_cis = 1,
		.sca = BT_GAP_SCA_UNKNOWN,
		.c_to_p_latency = CONFIG_SN_VOICE_MAX_LATENCY_MS,
		.p_to_c_latency = CONFIG_SN_VOICE_MAX_LATENCY_MS,
		.c_to_p_interval = 10000,
		.p_to_c_interval = 10000,
	};
	struct bt_conn_le_create_param create = BT_CONN_LE_CREATE_PARAM_INIT(
		BT_CONN_LE_OPT_NONE, BT_GAP_SCAN_FAST_INTERVAL, BT_GAP_SCAN_FAST_INTERVAL);
	const struct bt_le_conn_param *param =
		BT_LE_CONN_PARAM(JOIN_INTERVAL, JOIN_INTERVAL, 0, SUPERVISION);
	struct bt_conn *conn = NULL;
	int err;

	s.next_attempt_ms = now + ATTEMPT_GAP_MS;
	if (sn_scan_addr(s.wearable_id, ADDR_MAX_AGE_MS, &addr)) {
		return; /* not heard lately: wait for its beacon */
	}
	/* Each link gets a new CIG: one reused after a link loss leaves the
	 * peripheral-to-central direction losing nearly every packet. */
	if (cig) {
		if (bt_iso_cig_terminate(cig)) {
			return;
		}
		cig = NULL;
	}
	tx_qos.sdu = s.frame_len;
	rx_qos.sdu = s.frame_len;
	if (bt_iso_cig_create(&cig_param, &cig)) {
		cig = NULL;
		return;
	}
	(void)sn_scan_stop(); /* the controller can't scan and initiate at once */
	scan_paused = true;
	create.timeout = s.state == SN_VOICE_RECONNECTING ? REJOIN_TIMEOUT : CREATE_TIMEOUT;
	connecting = true;
	err = bt_conn_le_create(&addr, &create, param, &conn);
	if (err) {
		connecting = false;
		LOG_WRN("connect: %d", err);
		return; /* the supervisor resumes the scan */
	}
	conn_ref = conn;
	s.cis_requested = false;
	if (s.attempts < UINT8_MAX) {
		s.attempts++;
	}
}

/* Lock held. */
static void end_stream(uint8_t reason, uint8_t disc)
{
	s.want = false;
	if (conn_ref) {
		/* Also while the connect attempt is still in flight: Zephyr then
		 * cancels the create, and connected() reports the error. Skipping
		 * that case left a link nobody owned (review F-10). */
		(void)bt_conn_disconnect(conn_ref, disc);
	}
	jb_reset();
	set_state(SN_VOICE_CLOSED, reason);
	s.state = SN_VOICE_IDLE;
	s.reason = SN_VOICE_R_NONE;
}

static void supervisor(void *a, void *b, void *c)
{
	while (1) {
		k_sleep(K_MSEC(POLL_MS));

		int64_t now = k_uptime_get();

		/* The scanner pauses while initiating. Restarting it right after a
		 * timed-out attempt can fail while the controller winds down, and
		 * the anchor then stayed deaf: keep trying until it runs. */
		if (scan_paused && !connecting && sn_scan_resume() == 0) {
			scan_paused = false;
		}

		k_mutex_lock(&lock, K_FOREVER);
		if (s.close_req) {
			s.close_req = false;
			if (s.want) {
				end_stream(s.close_reason, s.close_reason == SN_VOICE_R_MOVING
								   ? SN_VOICE_DISC_MOVING
								   : SN_VOICE_DISC_ENDED);
			}
		}
		if (!s.want) {
			/* Backstop for F-10: no stream, so no link should be up. */
			static int64_t last_drop_ms;

			if (conn_ref && acl_up && now - last_drop_ms >= 1000) {
				last_drop_ms = now;
				LOG_WRN("leftover link with no stream: dropping it");
				(void)bt_conn_disconnect(conn_ref, SN_VOICE_DISC_ENDED);
			}
			k_mutex_unlock(&lock);
			continue;
		}
		if (!conn_ref) {
			if (s.state == SN_VOICE_STREAMING) {
				set_state(SN_VOICE_RECONNECTING, SN_VOICE_R_NONE);
				s.deadline_ms = now + SN_VOICE_RETRY_MS;
			}
			if (now >= s.deadline_ms) {
				end_stream(s.state == SN_VOICE_RECONNECTING ? SN_VOICE_R_LINK_LOST
									     : SN_VOICE_R_CONN_FAILED,
					   SN_VOICE_DISC_ENDED);
			} else if (!connecting && now >= s.next_attempt_ms) {
				start_attempt(now);
			}
		} else if (acl_up && !cis_up && !s.cis_requested) {
			struct bt_iso_connect_param p = {.acl = conn_ref, .iso_chan = &iso_chan};

			s.cis_requested = true;
			s.cis_deadline_ms = now + CIS_SETUP_MS;
			if (bt_iso_chan_connect(&p, 1)) {
				(void)bt_conn_disconnect(conn_ref, SN_VOICE_DISC_MOVING);
			}
		} else if (acl_up && !cis_up && now >= s.cis_deadline_ms) {
			LOG_WRN("CIS setup timed out");
			s.cis_deadline_ms = now + CIS_SETUP_MS;
			(void)bt_conn_disconnect(conn_ref, SN_VOICE_DISC_MOVING);
		} else if (cis_up && s.state != SN_VOICE_STREAMING) {
			if (s.state == SN_VOICE_RECONNECTING && s.reconnects < UINT8_MAX) {
				s.reconnects++;
			}
			s.last_data_ms = now;
			set_state(SN_VOICE_STREAMING, SN_VOICE_R_NONE);
			(void)bt_conn_le_param_update(
				conn_ref, BT_LE_CONN_PARAM(CALL_INTERVAL, CALL_INTERVAL, 0, SUPERVISION));
			txp_dirty = true;
		} else if (cis_up) {
			if ((s.dirs & SN_VOICE_DIR_DOWN) && now - s.last_data_ms > SN_VOICE_STARVE_MS) {
				end_stream(SN_VOICE_R_STARVED, SN_VOICE_DISC_ENDED);
			} else if (now - last_valid_rx_ms > SN_VOICE_SILENT_MS) {
				/* Quicker than the supervision timeout, and the wearable keeps
				 * answering: it reconnects through the RECONNECTING path. */
				LOG_WRN("link silent, dropping it");
				(void)bt_conn_disconnect(conn_ref, SN_VOICE_DISC_MOVING);
			}
		}
		if (txp_dirty && cis_up && conn_ref) {
			int8_t sel;

			txp_dirty = false;
			if (sn_txp_conn(conn_ref, link_dbm, &sel) == 0) {
				sel_conn = sel;
			}
		}
		if (s.want && now >= s.next_report_ms) {
			s.next_report_ms = now + SN_VOICE_STATE_MS;
			report();
		}
		k_mutex_unlock(&lock);
	}
}
K_THREAD_DEFINE(voice_sup, 2048, supervisor, NULL, NULL, NULL, 7, 0, 0);

/* ---- API ---------------------------------------------------------------- */

int sn_voice_init(sn_voice_state_cb_t sc, sn_voice_up_cb_t uc)
{
	state_cb = sc;
	up_cb = uc;
	tx_qos.phy = rx_qos.phy = BT_GAP_LE_PHY_2M;
	tx_qos.rtn = rx_qos.rtn = CONFIG_SN_VOICE_RTN;
	tx_qos.sdu = rx_qos.sdu = SN_VOICE_FRAME_OCTETS;
	iso_chan.ops = &iso_ops;
	iso_chan.qos = &qos;
	avoid_wifi_channel();
	return 0;
}

int sn_voice_open(uint8_t wearable_id, const sn_voice_open_t *o)
{
	bt_addr_le_t addr;
	int ret = 0;

	k_mutex_lock(&lock, K_FOREVER);
	if (s.want) {
		if (o->stream_id != s.stream_id) {
			sn_voice_state_t busy = {
				.stream_id = o->stream_id, .wearable_id = wearable_id,
				.state = SN_VOICE_CLOSED, .reason = SN_VOICE_R_BUSY,
			};

			state_cb(&busy);
		}
		goto out; /* a repeat of the open stream */
	}
	memset(&s, 0, sizeof(s));
	s.stream_id = o->stream_id;
	s.wearable_id = wearable_id;
	if (o->octets == 0 || o->octets > MTU || sys_le16_to_cpu(o->frame_us) != 10000) {
		set_state(SN_VOICE_CLOSED, SN_VOICE_R_BAD_CONFIG);
		s.state = SN_VOICE_IDLE;
		ret = -EINVAL;
		goto out;
	}
	if (sn_scan_addr(wearable_id, ADDR_MAX_AGE_MS, &addr)) {
		set_state(SN_VOICE_CLOSED, SN_VOICE_R_NOT_HEARD);
		s.state = SN_VOICE_IDLE;
		goto out;
	}
	s.frame_len = o->octets;
	s.prebuffer = MIN(o->prebuffer, JB - 1);
	s.dirs = o->dirs;
	s.want = true;
	s.deadline_ms = k_uptime_get() + SN_VOICE_RETRY_MS;
	n_sent = n_late = n_under = n_up = n_up_missing = 0;
	jb_reset();
	set_state(SN_VOICE_CONNECTING, SN_VOICE_R_NONE);
out:
	k_mutex_unlock(&lock);
	return ret;
}

int sn_voice_data(const uint8_t *payload, size_t n)
{
	sn_voice_data_t d;

	if (n < sizeof(d)) {
		return -EINVAL;
	}
	memcpy(&d, payload, sizeof(d));
	if (d.frame_len != s.frame_len || sizeof(d) + (size_t)d.n_frames * d.frame_len != n) {
		return -EINVAL;
	}
	if (!s.want || d.stream_id != s.stream_id) {
		return 0;
	}
	s.last_data_ms = k_uptime_get();

	uint16_t first = sys_le16_to_cpu(d.first_frame);

	for (uint8_t i = 0; i < d.n_frames; i++) {
		jb_put(first + i, payload + sizeof(d) + (size_t)i * d.frame_len, d.frame_len,
		       s.prebuffer);
	}
	return 0;
}

int sn_voice_close(const sn_voice_close_t *c)
{
	k_mutex_lock(&lock, K_FOREVER);
	if (s.want && c->stream_id == s.stream_id) {
		s.close_req = true;
		s.close_reason = c->reason == SN_VOICE_R_NONE ? SN_VOICE_R_ROOT_CLOSED : c->reason;
	}
	k_mutex_unlock(&lock);
	return 0;
}

void sn_voice_set_tx_power(int8_t dbm)
{
	link_dbm = dbm;
	txp_dirty = true;
}

int8_t sn_voice_tx_power(void)
{
	return link_dbm;
}

int sn_voice_link_info(int8_t *rssi, int8_t *conn_dbm, struct sn_iso_quality *q)
{
	struct bt_conn *c = NULL;
	int err = -ENOTCONN;

	k_mutex_lock(&lock, K_FOREVER);
	if (conn_ref && acl_up) {
		c = bt_conn_ref(conn_ref);
	}
	k_mutex_unlock(&lock);
	*rssi = 0;
	if (c) {
		err = sn_txp_rssi(c, rssi);
		bt_conn_unref(c);
	}
	*conn_dbm = sel_conn;
	memset(q, 0, sizeof(*q));
	if (cis_up) {
		(void)sn_txp_iso_quality(&iso_chan, q);
	}
	return err;
}

void sn_voice_test_drop(void)
{
	k_mutex_lock(&lock, K_FOREVER);
	if (conn_ref && acl_up) {
		/* MOVING: the wearable keeps answering, so this exercises our retry. */
		(void)bt_conn_disconnect(conn_ref, SN_VOICE_DISC_MOVING);
	}
	k_mutex_unlock(&lock);
}

void sn_voice_get_state(sn_voice_state_t *out)
{
	k_mutex_lock(&lock, K_FOREVER);
	*out = (sn_voice_state_t){
		.stream_id = s.want ? s.stream_id : 0,
		.wearable_id = s.wearable_id,
		.state = s.want ? s.state : SN_VOICE_IDLE,
	};
	k_mutex_unlock(&lock);
}
