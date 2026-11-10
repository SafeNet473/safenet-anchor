/* Test (CONFIG_SN_ESP_COEX_TEST, Particle Argon only): does the board's own
 * ESP32 cost the nRF's scanner adverts?
 *
 * Cycles the ESP32 through: JOIN (released from reset, rejoining the mesh,
 * not counted), ON (running, counted), OFF (held in reset through ESPEN,
 * counted after it settles). For each counted phase it logs how many
 * advertisements the scanner reported from SafeNet wearables and from every
 * other device, per second, with their mean RSSI:
 *
 *   COEX phase=ON ms=60000 wear=203 wear_x100=338 wear_rssi=-54 other=4210 other_x100=7016 other_rssi=-81
 *
 * The wearable sends about 4.76 adverts/s (200 ms interval plus the random
 * delay), so wear_x100 / 4.76 is the share caught. Other devices give a second
 * measure that doesn't depend on the wearable.
 *
 * While the ESP32 is off the anchor is out of the mesh: its children lose
 * their parent, and nothing it hears reaches the root. Don't run calls.
 */
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/logging/log.h>

#include "sn_coex_test.h"
#include "sn_argon.h"

LOG_MODULE_REGISTER(sn_coex, LOG_LEVEL_INF);

BUILD_ASSERT(IS_ENABLED(CONFIG_BOARD_PARTICLE_ARGON), "ESPEN on P0.24 is the Argon's");

#define ESPEN_PIN 24 /* P0.24, open-drain, high runs (see particle_argon.overlay) */
#define JOIN_MS   20000
#define ON_MS     60000
#define OFF_MS    60000
#define OFF_SETTLE_MS 2000

static const struct device *const gpio0 = DEVICE_DT_GET(DT_NODELABEL(gpio0));

static atomic_t counting;
static atomic_t wear_n, wear_rssi, other_n, other_rssi;

void sn_coex_test_heard(bool wearable, int8_t rssi)
{
	if (!atomic_get(&counting)) {
		return;
	}
	if (wearable) {
		atomic_inc(&wear_n);
		atomic_add(&wear_rssi, rssi);
	} else {
		atomic_inc(&other_n);
		atomic_add(&other_rssi, rssi);
	}
}

static __maybe_unused void esp_run(bool run)
{
	/* The pin is a gpio-hog at boot; reconfiguring it here takes it over. */
	int err = gpio_pin_configure(gpio0, ESPEN_PIN,
				     GPIO_OPEN_DRAIN | (run ? GPIO_OUTPUT_HIGH : GPIO_OUTPUT_LOW));

	if (err) {
		LOG_ERR("ESPEN: %d", err);
	}
}

static void count_start(void)
{
	atomic_set(&wear_n, 0);
	atomic_set(&wear_rssi, 0);
	atomic_set(&other_n, 0);
	atomic_set(&other_rssi, 0);
	atomic_set(&counting, 1);
}

static void count_end(const char *phase, int64_t start)
{
	atomic_set(&counting, 0);

	int32_t ms = (int32_t)(k_uptime_get() - start);
	int32_t wn = atomic_get(&wear_n), on = atomic_get(&other_n);

	LOG_INF("COEX phase=%s ms=%d wear=%d wear_x100=%d wear_rssi=%d other=%d other_x100=%d "
		"other_rssi=%d buf=%d/%d", phase, ms, wn, ms > 0 ? (int)(wn * 100000LL / ms) : 0,
		wn ? (int)(atomic_get(&wear_rssi) / wn) : 0, on,
		ms > 0 ? (int)(on * 100000LL / ms) : 0, on ? (int)(atomic_get(&other_rssi) / on) : 0,
		CONFIG_BT_CTLR_SDC_SCAN_BUFFER_COUNT, CONFIG_BT_BUF_EVT_DISCARDABLE_COUNT);
}

#if defined(CONFIG_SN_ANT_AB_TEST)
/* Antenna A/B instead (CONFIG_SN_ANT_AB_TEST): the ESP32 stays on, and the
 * nRF alternates between the U.FL antenna and the weaker PCB antenna. The PCB
 * antenna hears fewer distant devices; if the wearable (strong either way) is
 * caught more often on it, the scanner is losing reports to the room's load,
 * not to weak signal. Each line also records the two report buffer pools. */
#define ANT_MS 60000
#define ANT_SETTLE_MS 1000

static void coex_thread(void *a, void *b, void *c)
{
	LOG_WRN("antenna A/B test: U.FL and PCB, %d s each, ESP32 on; scan buffers %d, "
		"discardable event buffers %d", ANT_MS / 1000, CONFIG_BT_CTLR_SDC_SCAN_BUFFER_COUNT,
		CONFIG_BT_BUF_EVT_DISCARDABLE_COUNT);
	for (int cycle = 1;; cycle++) {
		for (int ufl = 1; ufl >= 0; ufl--) {
			int64_t t;

			sn_argon_antenna(ufl);
			k_msleep(ANT_SETTLE_MS);
			t = k_uptime_get();
			count_start();
			k_msleep(ANT_MS - ANT_SETTLE_MS);
			count_end(ufl ? "UFL" : "PCB", t);
		}
	}
}
#else
static void coex_thread(void *a, void *b, void *c)
{
	if (!device_is_ready(gpio0)) {
		LOG_ERR("gpio0 not ready: test off");
		return;
	}
	LOG_WRN("ESP32 coexistence test: JOIN %d s, ON %d s, OFF %d s, repeating",
		JOIN_MS / 1000, ON_MS / 1000, OFF_MS / 1000);
	for (int cycle = 1;; cycle++) {
		int64_t t;

		esp_run(true);
		LOG_INF("COEX cycle=%d phase=JOIN (ESP32 on, not counted)", cycle);
		k_msleep(JOIN_MS);

		t = k_uptime_get();
		count_start();
		k_msleep(ON_MS);
		count_end("ON", t);

		esp_run(false);
		k_msleep(OFF_SETTLE_MS);
		t = k_uptime_get();
		count_start();
		k_msleep(OFF_MS - OFF_SETTLE_MS);
		count_end("OFF", t);
	}
}

#endif /* CONFIG_SN_ANT_AB_TEST */

/* Starts after boot has settled (USB console up, scanning started). */
K_THREAD_DEFINE(sn_coex_test, 1024, coex_thread, NULL, NULL, NULL, 10, 0, 5000);
