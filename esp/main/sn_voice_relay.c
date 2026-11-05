/* Anchor ESP voice relay: see sn_voice_relay.h. */
#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include "esp_mesh.h"
#include "esp_timer.h"

#include "sn_esp.h"
#include "sn_voice_batch.h"
#include "sn_voice_relay.h"

static struct sn_voice_batch batch; /* only the UART rx task touches it */
static volatile uint8_t new_target; /* set by VOICE_OPEN in the mesh task */
static uint32_t up_sent, up_dropped, down_open, down_data, down_close;
static uint16_t up_seq;

static void send_up(uint8_t src_id, const uint8_t *payload, size_t n)
{
	static uint8_t body[sizeof(sn_hdr_t) + 255];
	sn_hdr_t h = {
		.ver = SN_PROTO_VER, .src_id = src_id, .dest_id = SN_ID_ROOT,
		.type = SN_T_VOICE_UP, .seq = up_seq++, .len = n,
	};

	/* Frames sent before the root knows the route are stranded (M2a). */
	if (!sn_parent_ok || esp_timer_get_time() - sn_parent_up_us < SN_SETTLE_US) {
		up_dropped++;
		return;
	}
	memcpy(body, &h, sizeof(h));
	memcpy(body + sizeof(h), payload, n);

	mesh_data_t d = {
		.data = body, .size = sizeof(h) + n,
		.proto = MESH_PROTO_BIN, .tos = MESH_TOS_DEF,
	};

	if (esp_mesh_send(NULL, &d, MESH_DATA_NONBLOCK, NULL, 0) == ESP_OK) { /* NULL = root */
		up_sent++;
	} else {
		up_dropped++;
	}
}

bool sn_voice_relay_from_nrf(const sn_hdr_t *h, const uint8_t *body, size_t n)
{
	static uint8_t out[255];

	if (h->type != SN_T_VOICE_UP) {
		return false;
	}

	uint8_t target = new_target;

	if (target) {
		new_target = 0;
		sn_voice_batch_open(&batch, target);
	}

	size_t len = sn_voice_batch_add(&batch, body + sizeof(*h), n - sizeof(*h), out);

	if (len) {
		send_up(h->src_id, out, len);
	}
	if (sn_voice_batch_full(&batch)) {
		send_up(h->src_id, out, sn_voice_batch_take(&batch, out));
	}
	return true;
}

bool sn_voice_relay_from_root(const sn_hdr_t *h, const uint8_t *body, size_t n)
{
	switch (h->type) {
	case SN_T_VOICE_OPEN:
		if (h->len == sizeof(sn_voice_open_t)) {
			sn_voice_open_t o;

			memcpy(&o, body + sizeof(*h), sizeof(o));
			new_target = o.up_batch ? o.up_batch : 1;
		}
		down_open++;
		printf("voice: <- root VOICE_OPEN wearable=%u\n", h->dest_id);
		break;
	case SN_T_VOICE_DATA:
		down_data++;
		break;
	case SN_T_VOICE_CLOSE:
		down_close++;
		printf("voice: <- root VOICE_CLOSE wearable=%u\n", h->dest_id);
		break;
	default:
		return false;
	}
	anchor_nrf_send(body, n);
	sn_led_flicker();
	return true;
}

void sn_voice_relay_print(void)
{
	if (down_open || up_sent || up_dropped) {
		printf("VOICE up sent=%" PRIu32 " drop=%" PRIu32 " down open=%" PRIu32
		       " data=%" PRIu32 " close=%" PRIu32 "\n",
		       up_sent, up_dropped, down_open, down_data, down_close);
	}
}
