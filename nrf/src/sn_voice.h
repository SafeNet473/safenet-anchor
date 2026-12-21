#pragma once
/* Voice link, anchor nRF <-> wearable: one bidirectional CIS through the Zephyr
 * ISO API. This anchor is the central, the wearable the peripheral. No BAP: its
 * ASE characteristics require encryption, which the nRF52840 rejects on a CIS.
 *
 * Frames are opaque here (session | counter | payload). This module runs no
 * codec and holds no key, and it cannot tell a probe from audio.
 *   VOICE_OPEN   look up the wearable's address (sn_scan_addr), connect at the
 *                join interval, open the CIS, report STREAMING, then move the
 *                ACL to the call interval.
 *   VOICE_DATA   frames go into a jitter buffer indexed by frame number. One
 *                SDU per frame_us; a frame that arrives after its slot is
 *                dropped (late), an empty slot sends an all-zero frame (a
 *                probe with session 0, played as silence), so the wearable
 *                hears every slot and silence means a lost link.
 *   up           each valid SDU is passed on as one frame; the anchor ESP does
 *                the batching. A missing SDU is counted, not filled.
 *   link lost    report RECONNECTING and retry alone, without the root, for
 *                SN_VOICE_RETRY_MS, keeping the stream and its frame numbers.
 *                Then report CLOSED / SN_VOICE_R_LINK_LOST.
 *   VOICE_CLOSE  disconnect with SN_VOICE_DISC_MOVING if the reason is
 *                SN_VOICE_R_MOVING, otherwise SN_VOICE_DISC_ENDED.
 * With SN_VOICE_DIR_DOWN, no VOICE_DATA for SN_VOICE_STARVE_MS also closes the
 * stream (the root is gone). The root sends probes during grace and silence
 * in a quiet call, so a live stream is never idle.
 *
 * Link settings come from LE_Audio's cis_duplex: LE 2M, RTN 4, 40 ms maximum
 * transport latency, a new CIG per link, Wi-Fi channel kept out of the channel
 * map, join interval 15 ms, call interval 60 ms. The supervision timeout starts
 * at SN_VOICE_SUPERVISION_MS instead of 4 s, because detection is the largest
 * part of a reconnect.
 *
 * One stream at a time: a second VOICE_OPEN reports SN_VOICE_R_BUSY. State goes
 * through the callback on every change and every SN_VOICE_STATE_MS. */
#include <stddef.h>
#include <stdint.h>

#include "safenet_proto.h"
#include "sn_txpower.h"

/* Jitter buffer depth; caps sn_voice_open_t.prebuffer. */
#define SN_VOICE_JBUF_FRAMES 16

/* Starting values, to be tuned against spurious drops on real links. */
#define SN_VOICE_SUPERVISION_MS 1000

/* Called from the BT or a work-queue thread: queue, don't block. Multi-byte
 * fields are little-endian, ready to send. */
typedef void (*sn_voice_state_cb_t)(const sn_voice_state_t *s);

/* A VOICE_UP payload holding one frame (sn_voice_data_t + frame, little-endian);
 * the caller sends it with sn_esp_link_send(SN_T_VOICE_UP, ...). Called from the
 * ISO RX path: queue, don't block. */
typedef void (*sn_voice_up_cb_t)(const uint8_t *payload, size_t n);

/* Call after bt_enable(). */
int sn_voice_init(sn_voice_state_cb_t state_cb, sn_voice_up_cb_t up_cb);

/* The three root messages, payload only (after sn_hdr_t), as received.
 * wearable_id is the header's dest_id. They return at once; the outcome comes
 * through the state callback. Returns 0, or -EINVAL for a malformed payload
 * (also reported as CLOSED / SN_VOICE_R_BAD_CONFIG for OPEN). */
int sn_voice_open(uint8_t wearable_id, const sn_voice_open_t *o);
int sn_voice_data(const uint8_t *payload, size_t n);
int sn_voice_close(const sn_voice_close_t *c);

/* Current stream's state; stream_id 0 and SN_VOICE_IDLE when none. */
void sn_voice_get_state(sn_voice_state_t *out);

/* TX power for the link (ACL and CIS), dBm, from CONFIG_SN_ANCHOR_TX_POWER_DBM.
 * Applied to the current link and each new one. */
void sn_voice_set_tx_power(int8_t dbm);
int8_t sn_voice_tx_power(void);

/* PHY for the next links, 1 (1M) or 2 (2M), from CONFIG_SN_VOICE_PHY. A link
 * already up keeps its own. */
void sn_voice_set_phy(uint8_t phy);
/* PHYs in use now, as BT_GAP_LE_PHY_*; 0 without a link. */
void sn_voice_phys(uint8_t *acl, uint8_t *cis);

/* RSSI of the wearable's packets, the level the controller chose for us, and
 * the CIS's quality counters (zero without a CIS). Returns the RSSI read's
 * result. Sends HCI commands: call from a thread. */
int sn_voice_link_info(int8_t *rssi, int8_t *conn_dbm, struct sn_iso_quality *q);

/* Test: drop the link without ending the stream, so the retry path runs. */
void sn_voice_test_drop(void);
