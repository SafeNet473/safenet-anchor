/* Per-window summary of heard advertisements. See sn_sightings.h. */
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

#include "sn_sightings.h"

struct acc {
	uint8_t  wearable_id;
	int32_t  rssi_sum;
	int8_t   rssi_max;
	uint16_t n;          /* not saturated here: the average needs the real count */
	uint16_t event_seq;
	uint8_t  flags;      /* latest */
	uint8_t  remind_ack; /* latest */
	bool     has_batt;
	sn_batt_t batt;      /* latest that carried one */
};

static struct acc win[SN_SIGHT_MAX_WEARABLES];
static size_t n_win;
static uint32_t overflow;
static struct k_spinlock lock;

void sn_sightings_add(const struct sn_heard *h)
{
	k_spinlock_key_t key = k_spin_lock(&lock);
	struct acc *a = NULL;

	for (size_t i = 0; i < n_win; i++) {
		if (win[i].wearable_id == h->wearable_id) {
			a = &win[i];
			break;
		}
	}
	if (!a) {
		if (n_win == ARRAY_SIZE(win)) {
			overflow++;
			k_spin_unlock(&lock, key);
			return;
		}
		a = &win[n_win++];
		*a = (struct acc){.wearable_id = h->wearable_id, .rssi_max = INT8_MIN};
	}
	if (a->n < UINT16_MAX) {
		a->rssi_sum += h->rssi;
		a->n++;
	}
	a->rssi_max = MAX(a->rssi_max, h->rssi);
	a->event_seq = h->event_seq;
	a->flags = h->flags;
	a->remind_ack = h->remind_ack;
	if (h->has_batt) {
		a->has_batt = true;
		a->batt = h->batt;
	}
	k_spin_unlock(&lock, key);
}

size_t sn_sightings_take(sn_sighting_t *out, size_t max)
{
	k_spinlock_key_t key = k_spin_lock(&lock);
	size_t n = MIN(n_win, max);

	for (size_t i = 0; i < n; i++) {
		const struct acc *a = &win[i];

		out[i] = (sn_sighting_t){
			.wearable_id = a->wearable_id,
			.rssi_avg = (int8_t)(a->rssi_sum / a->n),
			.rssi_max = a->rssi_max,
			.n_heard = (uint8_t)MIN(a->n, 255),
			.event_seq = sys_cpu_to_le16(a->event_seq),
			.flags = a->flags,
			.batt_pct = a->has_batt ? a->batt.pct : SN_BATT_PCT_UNKNOWN,
			.batt_state = a->has_batt ? a->batt.state : SN_BATT_ST_UNKNOWN,
			.batt_vbat20 = a->has_batt ? a->batt.vbat20 : 0,
			.remind_ack = a->remind_ack,
		};
	}
	n_win = 0;
	k_spin_unlock(&lock, key);
	return n;
}

uint32_t sn_sightings_overflow(void)
{
	return overflow;
}
