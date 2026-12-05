/* Continuous passive scan for SafeNet wearables. See sn_scan.h. */
#include <errno.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/gap.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/logging/log.h>

#if defined(CONFIG_SN_SCAN_CHAN_TEST)
#include <bluetooth/hci_vs_sdc.h>
#endif

#include "sn_prov.h"
#include "safenet_proto.h"
#include "sn_scan.h"

LOG_MODULE_REGISTER(sn_scan, LOG_LEVEL_INF);

/* Window = interval: the radio listens all the time. No duplicate filter:
 * every advertisement counts for n_heard and the RSSI average. */
#define SCAN_PARAM BT_LE_SCAN_PARAM(BT_LE_SCAN_TYPE_PASSIVE, BT_LE_SCAN_OPT_NONE, \
				    BT_GAP_SCAN_FAST_INTERVAL, BT_GAP_SCAN_FAST_INTERVAL)

struct last_addr {
	bt_addr_le_t addr;
	uint32_t t_ms; /* 0 = never heard */
};

static sn_scan_cb_t user_cb;
static struct last_addr last_addr[SN_ID_WEAR_MAX + 1];
static struct k_spinlock lock;
static atomic_t heard;

#if defined(CONFIG_SN_SCAN_CHAN_TEST)
#define CHAN_PHASE_MS 20000

/* Byte 4 of the 40-bit map holds channels 32-39; bits 5, 6, 7 = 37, 38, 39. */
static const struct {
	const char *name;
	uint8_t hi;
} chan_sets[] = {
	{"all", 0xff},
	{"38", 0x5f},     /* 37 and 39 off */
	{"37+39", 0xbf},  /* 38 off */
};

static K_MUTEX_DEFINE(scan_lock);
static bool scanning;
static int chan_set;
static int64_t phase_start;
static uint32_t phase_n;
static int32_t phase_rssi_sum;

static void chan_phase_add(int8_t rssi)
{
	k_spinlock_key_t key = k_spin_lock(&lock);

	phase_n++;
	phase_rssi_sum += rssi;
	k_spin_unlock(&lock, key);
}

static int chan_map_apply(int set)
{
	sdc_hci_cmd_vs_scan_channel_map_set_t p = {
		.channel_map = {0xff, 0xff, 0xff, 0xff, chan_sets[set].hi},
	};

	return hci_vs_sdc_scan_channel_map_set(&p);
}

static void device_found(const bt_addr_le_t *addr, int8_t rssi, uint8_t type,
			 struct net_buf_simple *ad);

/* Own thread, not the system work queue: scan stop/start wait on HCI. */
static K_SEM_DEFINE(chan_go, 0, 1);

static void chan_next(void)
{
	k_mutex_lock(&scan_lock, K_FOREVER);

	int64_t now = k_uptime_get();
	k_spinlock_key_t key = k_spin_lock(&lock);
	uint32_t n = phase_n;
	int32_t sum = phase_rssi_sum;

	phase_n = 0;
	phase_rssi_sum = 0;
	k_spin_unlock(&lock, key);

	int32_t ms = (int32_t)(now - phase_start);

	/* Phases cut short by a connection pause are logged but marked. */
	LOG_INF("CHANTEST set=%s n=%u ms=%d per_s_x100=%d rssi=%d%s", chan_sets[chan_set].name,
		n, ms, ms > 0 ? (int)(n * 100000LL / ms) : 0, n ? (int)(sum / (int32_t)n) : 0,
		scanning ? "" : " (paused)");

	chan_set = (chan_set + 1) % ARRAY_SIZE(chan_sets);
	if (scanning) {
		(void)bt_le_scan_stop();
	}
	int err = chan_map_apply(chan_set);

	if (err) {
		LOG_ERR("scan channel map: %d", err);
	}
	if (scanning) {
		err = bt_le_scan_start(SCAN_PARAM, device_found);
		if (err) {
			LOG_ERR("scan restart: %d", err);
			scanning = false;
		}
	}
	key = k_spin_lock(&lock);
	phase_n = 0;
	phase_rssi_sum = 0;
	k_spin_unlock(&lock, key);
	phase_start = k_uptime_get();
	k_mutex_unlock(&scan_lock);
}

static void chan_thread(void *a, void *b, void *c)
{
	k_sem_take(&chan_go, K_FOREVER);
	for (;;) {
		k_msleep(CHAN_PHASE_MS);
		chan_next();
	}
}
K_THREAD_DEFINE(sn_chan_test, 1024, chan_thread, NULL, NULL, NULL, 10, 0, 0);
#endif

struct parsed {
	sn_adv_t adv;
	sn_batt_ad_t batt; /* uuid 0 if absent */
};

/* Wearables put the battery Service Data after sn_adv_t, so keep parsing past it.
 * Only exactly 8 bytes of manufacturer data is a wearable: other anchors'
 * reminder advertisements (sn_remind_adv_t, 3 + 3n bytes) never are. Those are
 * ADV_NONCONN_IND too, and sn_remind_adv_t's 'R' is a valid wearable ID. */
static bool parse_ad(struct bt_data *d, void *user_data)
{
	struct parsed *p = user_data;

	if (d->type == BT_DATA_MANUFACTURER_DATA && d->data_len == sizeof(sn_adv_t)) {
		memcpy(&p->adv, d->data, sizeof(p->adv));
	} else if (d->type == BT_DATA_SVC_DATA16 && d->data_len >= sizeof(sn_batt_ad_t) &&
		   sys_get_le16(d->data) == SN_BATT_UUID16) {
		memcpy(&p->batt, d->data, sizeof(p->batt));
	}
	return true;
}

static void device_found(const bt_addr_le_t *addr, int8_t rssi, uint8_t type,
			 struct net_buf_simple *ad)
{
	struct parsed p = {0};
	sn_adv_t adv;

	if ((type != BT_GAP_ADV_TYPE_ADV_IND && type != BT_GAP_ADV_TYPE_ADV_NONCONN_IND) ||
	    rssi < CONFIG_SN_ANCHOR_MIN_RSSI) {
		return;
	}
	bt_data_parse(ad, parse_ad, &p);
	adv = p.adv;
	if (sys_le16_to_cpu(adv.company) != sn_prov_company() ||
	    adv.wearable_id < SN_ID_WEAR_MIN || adv.wearable_id > SN_ID_WEAR_MAX) {
		return; /* not a SafeNet wearable */
	}
	atomic_inc(&heard);
#if defined(CONFIG_SN_SCAN_CHAN_TEST)
	chan_phase_add(rssi);
#endif

	k_spinlock_key_t key = k_spin_lock(&lock);

	bt_addr_le_copy(&last_addr[adv.wearable_id].addr, addr);
	last_addr[adv.wearable_id].t_ms = k_uptime_get_32() | 1; /* never 0 */
	k_spin_unlock(&lock, key);

	const struct sn_heard h = {
		.wearable_id = adv.wearable_id,
		.rssi = rssi,
		.event_seq = sys_le16_to_cpu(adv.event_seq),
		.event_kind = adv.event_kind & SN_EVT_KIND_MASK,
		.flags = adv.event_kind & SN_WEAR_F_MASK,
		.remind_ack = adv.remind_ack,
		.has_batt = p.batt.uuid != 0,
		.batt = p.batt.batt,
	};

	if (user_cb) {
		user_cb(&h);
	}
}

int sn_scan_start(sn_scan_cb_t cb)
{
	user_cb = cb;

#if defined(CONFIG_SN_SCAN_CHAN_TEST)
	k_mutex_lock(&scan_lock, K_FOREVER);
	if (phase_start == 0) {
		(void)chan_map_apply(chan_set);
		phase_start = k_uptime_get();
		k_sem_give(&chan_go);
		LOG_WRN("scan channel test: %d s per channel set", CHAN_PHASE_MS / 1000);
	}
#endif
	int err = bt_le_scan_start(SCAN_PARAM, device_found);

#if defined(CONFIG_SN_SCAN_CHAN_TEST)
	scanning = !err || err == -EALREADY;
	k_mutex_unlock(&scan_lock);
#endif
	if (err && err != -EALREADY) {
		LOG_ERR("scan start: %d", err);
		return err;
	}
	LOG_INF("scanning");
	return 0;
}

int sn_scan_resume(void)
{
	return sn_scan_start(user_cb);
}

int sn_scan_stop(void)
{
#if defined(CONFIG_SN_SCAN_CHAN_TEST)
	k_mutex_lock(&scan_lock, K_FOREVER);
	scanning = false;
	int err = bt_le_scan_stop();

	k_mutex_unlock(&scan_lock);
	return err;
#else
	return bt_le_scan_stop();
#endif
}

int sn_scan_addr(uint8_t wearable_id, uint32_t max_age_ms, bt_addr_le_t *out)
{
	int ret = -ENOENT;
	k_spinlock_key_t key = k_spin_lock(&lock);
	const struct last_addr *la = &last_addr[wearable_id];

	if (wearable_id >= SN_ID_WEAR_MIN && wearable_id <= SN_ID_WEAR_MAX && la->t_ms &&
	    k_uptime_get_32() - la->t_ms <= max_age_ms) {
		bt_addr_le_copy(out, &la->addr);
		ret = 0;
	}
	k_spin_unlock(&lock, key);
	return ret;
}

uint32_t sn_scan_heard(void)
{
	return (uint32_t)atomic_get(&heard);
}
