/*
 * Particle Argon BLE antenna switch test.
 *
 * Scans passively for BLE advertisements and switches the SKY13351 between the
 * PCB antenna and the U.FL connector every 500 ms. For every advertiser heard
 * on both, it reports the mean RSSI on each antenna, then the median
 * difference across all of them. Output goes to RTT.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdlib.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(ant, LOG_LEVEL_INF);

/* vctl1 (P0.25) low selects U.FL; vctl2 (P0.02) low selects the PCB antenna.
 * Both are active-low in the board devicetree. Particle's Device OS drives the
 * same levels.
 */
static const struct gpio_dt_spec ufl_n = GPIO_DT_SPEC_GET(DT_NODELABEL(sky13351), vctl1_gpios);
static const struct gpio_dt_spec pcb_n = GPIO_DT_SPEC_GET(DT_NODELABEL(sky13351), vctl2_gpios);

enum { ANT_PCB, ANT_UFL, ANT_COUNT };

#define SLOT_MS      500
/* Reports reach the host a little after reception; skip any near a switch. */
#define GUARD_MS     30
#define ROUND_MS     20000
#define MIN_SAMPLES  5
#define MAX_DEVS     64

struct dev {
	bt_addr_le_t addr;
	int32_t sum[ANT_COUNT];
	uint16_t n[ANT_COUNT];
};

static struct dev devs[MAX_DEVS];
static int ndevs;
static K_MUTEX_DEFINE(devs_lock);

static volatile int cur_ant;
static volatile int64_t switched_at;

static void select_antenna(int ant)
{
	gpio_pin_set_dt(&ufl_n, ant == ANT_UFL);
	gpio_pin_set_dt(&pcb_n, ant == ANT_PCB);
	cur_ant = ant;
	switched_at = k_uptime_get();
}

static void scan_cb(const bt_addr_le_t *addr, int8_t rssi, uint8_t type, struct net_buf_simple *ad)
{
	ARG_UNUSED(type);
	ARG_UNUSED(ad);

	int ant = cur_ant;

	if (k_uptime_get() - switched_at < GUARD_MS || rssi == 127) {
		return;
	}

	k_mutex_lock(&devs_lock, K_FOREVER);
	struct dev *d = NULL;

	for (int i = 0; i < ndevs; i++) {
		if (bt_addr_le_eq(&devs[i].addr, addr)) {
			d = &devs[i];
			break;
		}
	}
	if (d == NULL && ndevs < MAX_DEVS) {
		d = &devs[ndevs++];
		*d = (struct dev){0};
		bt_addr_le_copy(&d->addr, addr);
	}
	if (d != NULL) {
		d->sum[ant] += rssi;
		d->n[ant]++;
	}
	k_mutex_unlock(&devs_lock);
}

static int cmp_int(const void *a, const void *b)
{
	return *(const int *)a - *(const int *)b;
}

static void report(int round)
{
	int deltas[MAX_DEVS];
	int nd = 0;
	char s[BT_ADDR_LE_STR_LEN];

	k_mutex_lock(&devs_lock, K_FOREVER);
	LOG_INF("Round %d: %d advertisers heard", round, ndevs);
	for (int i = 0; i < ndevs; i++) {
		struct dev *d = &devs[i];

		bt_addr_le_to_str(&d->addr, s, sizeof(s));
		if (d->n[ANT_PCB] >= MIN_SAMPLES && d->n[ANT_UFL] >= MIN_SAMPLES) {
			/* Tenths of a dB, so the integer means keep one decimal. */
			int pcb = d->sum[ANT_PCB] * 10 / d->n[ANT_PCB];
			int ufl = d->sum[ANT_UFL] * 10 / d->n[ANT_UFL];

			deltas[nd++] = ufl - pcb;
			LOG_INF("  %s  PCB %4d.%d dBm (n=%3u)  U.FL %4d.%d dBm (n=%3u)  U.FL-PCB %+d.%d",
				s, pcb / 10, abs(pcb % 10), d->n[ANT_PCB], ufl / 10, abs(ufl % 10),
				d->n[ANT_UFL], (ufl - pcb) / 10, abs((ufl - pcb) % 10));
		} else if (d->n[ANT_PCB] + d->n[ANT_UFL] >= MIN_SAMPLES) {
			LOG_INF("  %s  only on %s (PCB n=%u, U.FL n=%u)", s,
				d->n[ANT_PCB] > d->n[ANT_UFL] ? "PCB" : "U.FL", d->n[ANT_PCB],
				d->n[ANT_UFL]);
		}
	}
	ndevs = 0;
	k_mutex_unlock(&devs_lock);

	if (nd > 0) {
		qsort(deltas, nd, sizeof(int), cmp_int);
		int med = deltas[nd / 2];

		LOG_INF("Round %d: median U.FL-PCB %+d.%d dB over %d advertisers", round, med / 10,
			abs(med % 10), nd);
	} else {
		LOG_INF("Round %d: no advertiser heard on both antennas", round);
	}
}

int main(void)
{
	int err;

	if (!gpio_is_ready_dt(&ufl_n) || !gpio_is_ready_dt(&pcb_n)) {
		LOG_ERR("Antenna switch GPIO not ready");
		return 0;
	}
	gpio_pin_configure_dt(&ufl_n, GPIO_OUTPUT_INACTIVE);
	gpio_pin_configure_dt(&pcb_n, GPIO_OUTPUT_ACTIVE);
	select_antenna(ANT_PCB);

	err = bt_enable(NULL);
	if (err) {
		LOG_ERR("bt_enable failed: %d", err);
		return 0;
	}

	struct bt_le_scan_param param = {
		.type = BT_LE_SCAN_TYPE_PASSIVE,
		.options = BT_LE_SCAN_OPT_NONE,
		.interval = BT_GAP_SCAN_FAST_INTERVAL_MIN,
		.window = BT_GAP_SCAN_FAST_INTERVAL_MIN,
	};

	err = bt_le_scan_start(&param, scan_cb);
	if (err) {
		LOG_ERR("Scan start failed: %d", err);
		return 0;
	}
	LOG_INF("Antenna test running: %d ms per antenna, %d s rounds", SLOT_MS, ROUND_MS / 1000);

	for (int round = 1;; round++) {
		int64_t end = k_uptime_get() + ROUND_MS;

		while (k_uptime_get() < end) {
			k_msleep(SLOT_MS);
			select_antenna(cur_ant == ANT_PCB ? ANT_UFL : ANT_PCB);
		}
		report(round);
	}
	return 0;
}
