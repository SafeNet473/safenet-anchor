/* Anchor ESP voice relay: see sn_voice_relay.h. */
#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "esp_mesh.h"
#include "esp_timer.h"
#include "esp_err.h"
#include "sdkconfig.h"

#include "sn_esp.h"
#include "sn_anchor.h"
#include "sn_voice_batch.h"
#include "sn_voice_relay.h"

static struct sn_voice_batch batch; /* only the UART rx task touches it */
static volatile uint8_t new_target; /* set by VOICE_OPEN in the mesh task */
static uint32_t up_sent, up_dropped, down_open, down_data, down_close;
static uint16_t up_seq;

/* Upstream to the root must use MESH_TOS_P2P (ESP_ERR_MESH_ARGUMENT otherwise,
 * IDF 6.1), which blocks and retries. So batches go through a short queue to
 * their own task, and the UART rx task never waits on the mesh. Late audio is
 * lost audio: when the queue is full the new batch is dropped. */
#define UP_DEPTH 4

struct up_item {
	uint8_t len;
	uint8_t body[sizeof(sn_hdr_t) + 255];
};

static QueueHandle_t up_q;
static uint32_t up_full;

static void up_task(void *arg)
{
	static struct up_item it;

	while (1) {
		xQueueReceive(up_q, &it, portMAX_DELAY);

		mesh_data_t d = {
			.data = it.body, .size = it.len,
			.proto = MESH_PROTO_BIN, .tos = MESH_TOS_P2P,
		};
		esp_err_t err = esp_mesh_send(NULL, &d, 0, NULL, 0); /* NULL = root */

		if (err == ESP_OK) {
			up_sent++;
		} else {
			if (up_dropped < 5 || up_dropped % 1000 == 0) {
				printf("voice: up send failed: %s (0x%x)\n", esp_err_to_name(err), err);
			}
			up_dropped++;
		}
	}
}

static void send_up(uint8_t src_id, const uint8_t *payload, size_t n)
{
	static struct up_item it;
	sn_hdr_t h = {
		.ver = SN_PROTO_VER, .src_id = src_id, .dest_id = SN_ID_ROOT,
		.type = SN_T_VOICE_UP, .seq = up_seq++, .len = n,
	};

	/* Frames sent before the root knows the route are stranded (M2a). */
	if (!sn_parent_ok || esp_timer_get_time() - sn_parent_up_us < SN_SETTLE_US) {
		up_dropped++;
		return;
	}
	if (!up_q) {
		up_q = xQueueCreate(UP_DEPTH, sizeof(struct up_item));
		xTaskCreate(up_task, "voice_up", 3072, NULL, 8, NULL);
	}
	it.len = sizeof(h) + n;
	memcpy(it.body, &h, sizeof(h));
	memcpy(it.body + sizeof(h), payload, n);
	if (xQueueSend(up_q, &it, 0) != pdTRUE) {
		up_full++;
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
		printf("VOICE up sent=%" PRIu32 " drop=%" PRIu32 " full=%" PRIu32 " down open=%" PRIu32
		       " data=%" PRIu32 " close=%" PRIu32 "\n",
		       up_sent, up_dropped, up_full, down_open, down_data, down_close);
	}
}
