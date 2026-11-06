/* Continuous passive scan for SafeNet wearables. See sn_scan.h. */
#include <errno.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/gap.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/logging/log.h>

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

static bool parse_ad(struct bt_data *d, void *user_data)
{
	sn_adv_t *adv = user_data;

	if (d->type == BT_DATA_MANUFACTURER_DATA && d->data_len == sizeof(sn_adv_t)) {
		memcpy(adv, d->data, sizeof(*adv));
		return false; /* stop parsing */
	}
	return true;
}

static void device_found(const bt_addr_le_t *addr, int8_t rssi, uint8_t type,
			 struct net_buf_simple *ad)
{
	sn_adv_t adv = {0};

	if ((type != BT_GAP_ADV_TYPE_ADV_IND && type != BT_GAP_ADV_TYPE_ADV_NONCONN_IND) ||
	    rssi < CONFIG_SN_ANCHOR_MIN_RSSI) {
		return;
	}
	bt_data_parse(ad, parse_ad, &adv);
	if (sys_le16_to_cpu(adv.company) != SN_COMPANY_ID ||
	    adv.wearable_id < SN_ID_WEAR_MIN || adv.wearable_id > SN_ID_WEAR_MAX) {
		return; /* not a SafeNet wearable */
	}
	atomic_inc(&heard);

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
	};

	if (user_cb) {
		user_cb(&h);
	}
}

int sn_scan_start(sn_scan_cb_t cb)
{
	user_cb = cb;

	int err = bt_le_scan_start(SCAN_PARAM, device_found);

	if (err && err != -EALREADY) {
		LOG_ERR("scan start: %d", err);
		return err;
	}
	LOG_INF("scanning");
	return 0;
}

int sn_scan_stop(void)
{
	return bt_le_scan_stop();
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
