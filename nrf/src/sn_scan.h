#pragma once
/* Wearable -> anchor over BLE: continuous passive scan. Scanning itself
 * never connects; sn_voice connects on demand with the cached address.
 *
 * Accepts only advertisements whose manufacturer data is an sn_adv_t with
 * sn_prov_company() (the provisioned company ID, else SN_COMPANY_ID), a wearable-range ID and RSSI >= CONFIG_SN_ANCHOR_MIN_RSSI,
 * and hands each one to the callback. Every anchor in range hears the same
 * advertisement, which is what lets the root compare them. */
#include <stdbool.h>
#include <stdint.h>
#include <zephyr/bluetooth/addr.h>

#include "safenet_proto.h"

struct sn_heard {
	uint8_t  wearable_id;
	int8_t   rssi;      /* dBm */
	uint16_t event_seq; /* from sn_adv_t, host byte order */
	uint8_t  event_kind; /* enum sn_event_kind of event_seq (SN_EVT_KIND_MASK applied) */
	uint8_t  flags;      /* SN_WEAR_F_* from the advertisement */
	uint8_t  remind_ack; /* sn_adv_t.remind_ack: last reminder seq played, 0 = none */
	bool     has_batt;   /* the advertisement carried the battery Service Data */
	sn_batt_t batt;      /* valid if has_batt */
};

/* Called from the BT RX thread for every accepted advertisement: must not
 * block (sn_sightings_add() is fine). */
typedef void (*sn_scan_cb_t)(const struct sn_heard *h);

/* Call after bt_enable(). Returns 0 or a negative errno from bt_le_scan_start(). */
int sn_scan_start(sn_scan_cb_t cb);
int sn_scan_stop(void);
/* Restart with the callback from sn_scan_start(), after a pause to connect. */
int sn_scan_resume(void);

/* Address the wearable last advertised from, for connecting on demand (voice).
 * Returns 0, or -ENOENT if not heard within max_age_ms. */
int sn_scan_addr(uint8_t wearable_id, uint32_t max_age_ms, bt_addr_le_t *out);

/* SafeNet advertisements accepted since boot (wraps). */
uint32_t sn_scan_heard(void);
