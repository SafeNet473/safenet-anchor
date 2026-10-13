#pragma once
/* Anchor ESP <-> anchor nRF over UART2 (sn_link.h framing).
 *
 * Owns the UART, an rx task and a tx task. Each received frame is
 * COBS/CRC-checked and its sn_hdr_t validated (ver, len matches the body)
 * before the callback sees it. SN_T_NRF_STATUS is consumed here and never
 * reaches the callback. */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "safenet_proto.h"

/* body is the whole body (header + payload), ready to forward unchanged;
 * the payload starts at body + sizeof(*h). Runs in the rx task: may block
 * briefly, but every ms spent here is UART backlog. */
typedef void (*sn_nrf_rx_cb_t)(const sn_hdr_t *h, const uint8_t *body, size_t n);

void sn_nrf_link_start(sn_nrf_rx_cb_t cb);

/* ESP -> nRF: queues a copy of an already headed body (a root downlink such as
 * VOICE_DATA, forwarded unchanged). Never blocks. Returns 0, or -1 if n is
 * over SN_LINK_MAX_BODY or the queue is full (counted). */
int sn_nrf_link_send(const void *body, size_t n);

/* Anchor ID from the nRF's frames; SN_ID_BCAST until the first valid one. */
uint8_t sn_nrf_link_anchor_id(void);

/* Last SN_T_NRF_STATUS. Returns false if none arrived within
 * 3 * SN_NRF_STATUS_MS (nRF off, rebooting or unwired). */
bool sn_nrf_link_status(sn_nrf_status_t *out);

struct sn_nrf_link_stats {
	uint32_t bytes;
	uint32_t ok;       /* frames passed to the callback or consumed */
	uint32_t bad;      /* COBS, CRC or header check failed */
	uint32_t overlong; /* longer than SN_LINK_FRAME_MAX(SN_LINK_MAX_BODY) */
	uint32_t nrf_reboots; /* status uptime went backwards */
	uint32_t tx_ok;
	uint32_t tx_dropped; /* queue full */
};

void sn_nrf_link_stats(struct sn_nrf_link_stats *out);
