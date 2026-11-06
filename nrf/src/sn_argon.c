/* Particle Argon: route the nRF52840's radio to the U.FL connector.
 *
 * The board's SKY13351 switch picks the PCB antenna or the U.FL connector.
 * Zephyr's board code selects the PCB antenna at POST_KERNEL; this runs later
 * and selects U.FL, which measured about 3 dB better with the external BT
 * antenna fitted (median over ~55 advertisers, 2026-11-06). vctl1 (P0.25)
 * low selects U.FL and vctl2 (P0.02) low selects the PCB antenna; both are
 * active-low in the board devicetree, and Device OS drives the same levels.
 */
#include <zephyr/drivers/gpio.h>
#include <zephyr/init.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(sn_argon, LOG_LEVEL_INF);

static int argon_select_ufl(void)
{
	const struct gpio_dt_spec ufl_n = GPIO_DT_SPEC_GET(DT_NODELABEL(sky13351), vctl1_gpios);
	const struct gpio_dt_spec pcb_n = GPIO_DT_SPEC_GET(DT_NODELABEL(sky13351), vctl2_gpios);

	if (!gpio_is_ready_dt(&ufl_n) || !gpio_is_ready_dt(&pcb_n)) {
		LOG_ERR("antenna switch GPIO not ready");
		return 0;
	}
	gpio_pin_configure_dt(&pcb_n, GPIO_OUTPUT_INACTIVE);
	gpio_pin_configure_dt(&ufl_n, GPIO_OUTPUT_ACTIVE);
	LOG_INF("BLE antenna: U.FL");
	return 0;
}

SYS_INIT(argon_select_ufl, APPLICATION, 0);
