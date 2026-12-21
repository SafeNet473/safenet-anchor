/* Bench control over the ESP link. See sn_bench.h. */
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/logging/log.h>

#include "sn_bench.h"
#include "sn_esp_link.h"
#include "sn_txpower.h"
#include "sn_voice.h"

LOG_MODULE_REGISTER(sn_bench, LOG_LEVEL_INF);

static const struct gpio_dt_spec ant_sel =
	GPIO_DT_SPEC_GET_OR(DT_PATH(zephyr_user), ant_sel_gpios, {0});
static uint8_t ant;
static int8_t adv_dbm = 127;

void sn_bench_init(void)
{
	if (ant_sel.port) {
		gpio_pin_configure_dt(&ant_sel, GPIO_OUTPUT_INACTIVE);
	}
}

void sn_bench_cmd(const uint8_t *payload, size_t n)
{
	sn_bench_cmd_t c;

	if (n != sizeof(c)) {
		return;
	}
	memcpy(&c, payload, sizeof(c));
	switch (c.op) {
	case SN_BENCH_VOICE_DBM:
		/* Never above the build's own setting, the certified maximum. */
		sn_voice_set_tx_power(CLAMP(c.val, -40, CONFIG_SN_ANCHOR_TX_POWER_DBM));
		break;
	case SN_BENCH_ADV_DBM: {
		int8_t sel = 127;
		int err = sn_txp_adv(CLAMP(c.val, -40, CONFIG_SN_ANCHOR_TX_POWER_DBM), &sel);

		adv_dbm = err ? 127 : sel;
		LOG_INF("adv power %d: err %d, chose %d", c.val, err, sel);
		break;
	}
	case SN_BENCH_ANT:
		if (ant_sel.port) {
			ant = c.val != 0;
			gpio_pin_set_dt(&ant_sel, ant);
		}
		break;
	case SN_BENCH_PHY:
		sn_voice_set_phy(c.val);
		break;
	default:
		break;
	}
}

void sn_bench_report(void)
{
	struct sn_iso_quality q;
	struct sn_esp_link_stats link;
	sn_bench_stat_t s = {.want_dbm = sn_voice_tx_power(), .adv_dbm = adv_dbm, .ant = ant};
	int8_t rssi, dbm;

	s.rssi_ok = sn_voice_link_info(&rssi, &dbm, &q) == 0;
	s.rssi = rssi;
	s.conn_dbm = dbm;
	s.tx_unacked = sys_cpu_to_le32(q.tx_unacked);
	s.tx_flushed = sys_cpu_to_le32(q.tx_flushed);
	s.retx = sys_cpu_to_le32(q.retransmitted);
	s.crc_err = sys_cpu_to_le32(q.crc_error);
	s.rx_unreceived = sys_cpu_to_le32(q.rx_unreceived);
	sn_esp_link_stats(&link);
	s.link_bad = sys_cpu_to_le16((uint16_t)link.rx_bad);
	sn_voice_phys(&s.acl_phy, &s.cis_phy);
	(void)sn_esp_link_send(SN_T_BENCH_STAT, &s, sizeof(s));
}
