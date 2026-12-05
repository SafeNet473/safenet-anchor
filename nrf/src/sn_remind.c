/* Anchor reminder advertising. See sn_remind.h. */
#include <errno.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/logging/log.h>

#include "sn_prov.h"
#include "sn_txpower.h"
#include "sn_remind.h"

LOG_MODULE_REGISTER(sn_remind, LOG_LEVEL_INF);

/* 20 ms is the shortest legacy non-connectable interval. The controller adds
 * 0-10 ms of advDelay, so events are 20-30 ms apart and a wearable scan
 * window of 30 ms (CONFIG_SN_REMIND_SCAN_WINDOW_MS) nearly always holds one. */
#define ADV_INT    32 /* 0.625 ms units: 20 ms */
#define RETRY_MS   100
/* Mains powered, and it must reach a wearable as far away as we hear it. */
#define ADV_DBM    8

struct entry {
	sn_cmd_remind_t c;
	int64_t until; /* 0 = free */
};

static struct entry tab[SN_REMIND_ADV_MAX];
static struct k_spinlock lock;
static bool advertising;

static void adv_handler(struct k_work *w);
static K_WORK_DELAYABLE_DEFINE(adv_work, adv_handler);

/* System work queue: rebuilds the advertisement from the table, and runs again
 * at the next deadline. */
static void adv_handler(struct k_work *w)
{
	static uint8_t buf[SN_REMIND_ADV_LEN(SN_REMIND_ADV_MAX)];
	sn_remind_adv_t *a = (sn_remind_adv_t *)buf;
	int64_t now = k_uptime_get(), next = INT64_MAX;
	size_t n = 0;
	k_spinlock_key_t key = k_spin_lock(&lock);

	for (size_t i = 0; i < ARRAY_SIZE(tab); i++) {
		struct entry *e = &tab[i];

		if (!e->until) {
			continue;
		}
		if (now >= e->until) {
			LOG_WRN("REMIND w=%u seq=%u: no ack in %d s, stopped", e->c.wearable_id,
				e->c.seq, SN_REMIND_TIMEOUT_MS / 1000);
			e->until = 0;
			continue;
		}
		a->e[n++] = e->c;
		next = MIN(next, e->until);
	}
	k_spin_unlock(&lock, key);

	if (advertising) {
		(void)bt_le_adv_stop();
		advertising = false;
	}
	if (n == 0) {
		return;
	}
	a->company = sys_cpu_to_le16(sn_prov_company());
	a->magic = SN_REMIND_MAGIC;

	/* No flags AD: not discoverable, not connectable, so the reminder is the
	 * first AD structure and wearables can check it at fixed offsets. */
	const struct bt_data ad[] = {
		BT_DATA(BT_DATA_MANUFACTURER_DATA, buf, SN_REMIND_ADV_LEN(n)),
	};
	const struct bt_le_adv_param param =
		BT_LE_ADV_PARAM_INIT(BT_LE_ADV_OPT_USE_IDENTITY, ADV_INT, ADV_INT, NULL);
	int err = bt_le_adv_start(&param, ad, ARRAY_SIZE(ad), NULL, 0);

	if (err) {
		/* e.g. while the voice link is being set up */
		LOG_WRN("reminder advertising: %d, retrying", err);
		k_work_reschedule(&adv_work, K_MSEC(RETRY_MS));
		return;
	}
	advertising = true;
	(void)sn_txp_adv(ADV_DBM, NULL);
	k_work_reschedule(&adv_work, K_MSEC(next - now + 1));
}

void sn_remind_init(void)
{
	memset(tab, 0, sizeof(tab));
}

void sn_remind_cmd(const sn_cmd_remind_t *c)
{
	struct entry *slot = NULL, *oldest = NULL;
	bool dup = false;

	if (c->wearable_id < SN_ID_WEAR_MIN || c->wearable_id > SN_ID_WEAR_MAX || c->seq == 0) {
		return;
	}
	k_spinlock_key_t key = k_spin_lock(&lock);

	for (size_t i = 0; i < ARRAY_SIZE(tab); i++) {
		struct entry *e = &tab[i];

		if (e->until && e->c.wearable_id == c->wearable_id) {
			slot = e; /* one per wearable: the newer replaces it */
			dup = e->c.seq == c->seq;
			break;
		}
		if (!e->until && !slot) {
			slot = e;
		}
		if (e->until && (!oldest || e->until < oldest->until)) {
			oldest = e;
		}
	}
	if (!slot) {
		slot = oldest; /* full: drop the one closest to timing out */
	}
	if (!dup) {
		/* A repeat of the pending seq keeps its deadline. */
		slot->c = *c;
		slot->until = k_uptime_get() + SN_REMIND_TIMEOUT_MS;
	}
	k_spin_unlock(&lock, key);
	if (!dup) {
		LOG_INF("REMIND w=%u id=%u seq=%u: advertising", c->wearable_id, c->id, c->seq);
		k_work_reschedule(&adv_work, K_NO_WAIT);
	}
}

void sn_remind_heard(uint8_t wearable_id, uint8_t remind_ack)
{
	bool hit = false;

	if (remind_ack == 0) {
		return;
	}
	k_spinlock_key_t key = k_spin_lock(&lock);

	for (size_t i = 0; i < ARRAY_SIZE(tab); i++) {
		struct entry *e = &tab[i];

		if (e->until && e->c.wearable_id == wearable_id && e->c.seq == remind_ack) {
			e->until = 0;
			hit = true;
		}
	}
	k_spin_unlock(&lock, key);
	if (hit) {
		LOG_INF("REMIND w=%u seq=%u: acked by the wearable", wearable_id, remind_ack);
		k_work_reschedule(&adv_work, K_NO_WAIT);
	}
}

int sn_remind_pending(void)
{
	int n = 0;
	k_spinlock_key_t key = k_spin_lock(&lock);

	for (size_t i = 0; i < ARRAY_SIZE(tab); i++) {
		n += tab[i].until != 0;
	}
	k_spin_unlock(&lock, key);
	return n;
}
