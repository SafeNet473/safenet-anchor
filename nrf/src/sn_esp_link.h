#pragma once
/* Anchor nRF <-> anchor ESP over UART0 (sn_link.h framing: COBS + CRC16,
 * 0x00 delimited), async/DMA in both directions.
 *
 * Up (nRF -> ESP -> root): sn_esp_link_send() fills sn_hdr_t for the
 * caller: ver, src_id = sn_prov_device_id() (provisioned, else CONFIG_SN_ANCHOR_ID), dest_id = SN_ID_ROOT, and one seq
 * counter shared by every type, so (src_id, seq) stays unique for the root's
 * de-duplication. */
#include <stddef.h>
#include <stdint.h>

#include "safenet_proto.h"
#include "sn_link.h"

#define SN_ESP_LINK_MAX_PAYLOAD (SN_LINK_MAX_BODY - sizeof(sn_hdr_t))

/* Down (root -> ESP -> nRF): bodies addressed to a wearable, e.g. the voice
 * messages. Checked (COBS, CRC, sn_hdr_t) before the callback sees them;
 * payload starts at body + sizeof(*h). Runs in the link's rx thread, not an
 * ISR: may take a mutex, must not wait on the radio. */
typedef void (*sn_esp_rx_cb_t)(const sn_hdr_t *h, const uint8_t *body, size_t n);

/* Starts the TX and RX threads. Returns 0 or -ENODEV if uart0 is not ready. */
int sn_esp_link_init(sn_esp_rx_cb_t rx_cb);

/* Queues one message; never blocks, safe from any thread. payload is copied
 * and must already be little-endian. Returns 0, -EINVAL if len is over
 * SN_ESP_LINK_MAX_PAYLOAD, or -ENOMEM if the queue is full (counted). */
int sn_esp_link_send(uint8_t type, const void *payload, uint8_t len);

struct sn_esp_link_stats {
	uint32_t sent;    /* frames that finished TX */
	uint32_t dropped; /* queue full */
	uint32_t tx_err;  /* uart_tx() error or TX_DONE timeout */
	uint32_t rx_ok;   /* bodies passed to the callback */
	uint32_t rx_bad;  /* COBS, CRC or header check failed */
};

void sn_esp_link_stats(struct sn_esp_link_stats *out);
