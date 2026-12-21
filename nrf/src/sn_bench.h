#pragma once
/* Bench only (CONFIG_SN_BENCH_LINK): a laptop on the ESP link sets TX power and
 * antenna, and gets the radio's own numbers every second. These two types are
 * between this firmware and bench/bt40_call only; no ESP or root knows them. */
#include <stddef.h>
#include <stdint.h>

#define SN_T_BENCH_CMD  0x70 /* laptop -> nRF: sn_bench_cmd_t */
#define SN_T_BENCH_STAT 0x71 /* nRF -> laptop: sn_bench_stat_t, every SN_SIGHT_WINDOW_MS */

enum sn_bench_op {
	SN_BENCH_VOICE_DBM = 1, /* power at the antenna for the voice link */
	SN_BENCH_ADV_DBM   = 2, /* same, for a reminder advertisement now on air */
	SN_BENCH_ANT       = 3, /* nRF21540 ANT_SEL level, 0 or 1 */
	SN_BENCH_PHY       = 4, /* 1 or 2 (LE 1M / 2M), from the next link on */
};

typedef struct __attribute__((packed)) {
	uint8_t op;
	int8_t  val;
} sn_bench_cmd_t;

typedef struct __attribute__((packed)) {
	int8_t   want_dbm;  /* voice link power asked for */
	int8_t   conn_dbm;  /* what the controller chose (-128 = none yet) */
	int8_t   adv_dbm;   /* last SN_BENCH_ADV_DBM result (127 = none) */
	int8_t   rssi;      /* of the wearable's packets; valid if rssi_ok */
	uint8_t  rssi_ok;
	uint8_t  ant;
	uint32_t tx_unacked, tx_flushed, retx, crc_err, rx_unreceived; /* CIS, since it came up */
	uint16_t link_bad;  /* damaged frames from the laptop (wraps) */
	uint8_t  acl_phy, cis_phy; /* in use now: 1 = 1M, 2 = 2M, 0 = no link */
} sn_bench_stat_t;

void sn_bench_init(void);
void sn_bench_cmd(const uint8_t *payload, size_t n);
void sn_bench_report(void); /* from a thread: sends HCI commands */
