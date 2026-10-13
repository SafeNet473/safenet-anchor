#pragma once
/* Voice call, anchor nRF <-> wearable over LE Audio unicast: this anchor is
 * the BAP unicast client, the wearable the unicast server (speaker sink, mic
 * source) on one bidirectional CIS.
 *
 * LC3 is encoded and decoded only at the ends; this module never runs a codec.
 *   VOICE_OPEN   look up the wearable's address (sn_scan_addr), connect,
 *                configure and enable the sink and/or source ASE (dirs) with
 *                the requested frame interval and SDU size, then report
 *                STREAMING. The wearable auto-answers.
 *   VOICE_DATA   frames go into a jitter buffer indexed by frame number. One
 *                SDU per frame_us; a frame that arrives after its slot is
 *                dropped (late), an empty slot sends nothing (underrun) and
 *                the wearable's decoder conceals it.
 *   mic (up)     each valid SDU from the wearable is one frame; every
 *                up_batch frames go to the up callback as a VOICE_UP payload.
 *                A missing SDU is counted, not filled: the root conceals it.
 *   VOICE_CLOSE  tear down the CIS and the connection; back to scan-only.
 * With SN_VOICE_DIR_DOWN, no VOICE_DATA for SN_VOICE_STARVE_MS also closes
 * the stream (the root is gone); the root keeps a quiet call alive by sending
 * silence frames.
 *
 * One stream at a time. Every state change is reported through the callback,
 * which the caller sends to the root as SN_T_VOICE_STATE. */
#include <stddef.h>
#include <stdint.h>

#include "safenet_proto.h"

/* Jitter buffer depth; caps sn_voice_open_t.prebuffer. */
#define SN_VOICE_JBUF_FRAMES 16

/* Called from the BT or a work-queue thread: queue, don't block. Multi-byte
 * fields are little-endian, ready to send. */
typedef void (*sn_voice_state_cb_t)(const sn_voice_state_t *s);

/* A ready VOICE_UP payload (sn_voice_data_t + frames, little-endian); the
 * caller sends it with sn_esp_link_send(SN_T_VOICE_UP, ...). Called from the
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
