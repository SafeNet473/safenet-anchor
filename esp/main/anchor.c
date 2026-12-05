/*
 * Anchor role: nRF --UART2--> this ESP --mesh--> root.
 *
 * rx_task reads sn_link frames (COBS + CRC16, 0x00 delimited) from the nRF,
 * checks them and queues the body (sn_hdr_t + payload). fwd_task sends each
 * body unchanged to the root as soon as the mesh is up and settled, so an
 * ATTACH that arrives while the mesh is still forming waits instead of being
 * lost. The root learns which anchor ESP relayed it from the mesh source MAC.
 *
 * Voice takes its own way through sn_voice_relay.c in both directions.
 * Root -> nRF: VOICE_* (sn_voice_relay.c) and SN_T_CMD reminders, forwarded
 * unchanged.
 */
#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include "sn_prov_esp.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/uart.h"
#include "esp_mesh.h"
#include "esp_wifi.h"
#include "esp_timer.h"
#include "esp_log.h"

#include "safenet_proto.h"
#include "sn_link.h"
#include "sn_prov/sn_prov_proto.h"
#include "sn_esp.h"
#include "sn_anchor.h"
#include "sn_voice_relay.h"

static const char *TAG = "anchor";

#define UART_PORT  UART_NUM_2
#define FRAME_MAX  SN_LINK_FRAME_MAX(SN_LINK_MAX_BODY)
#define FWD_DEPTH  16

typedef struct {
	uint8_t len;
	uint8_t body[SN_LINK_MAX_BODY];
} fwd_item_t;

static QueueHandle_t fwd_q;
static uint32_t n_bytes, n_ok, n_bad, n_overlong;
static uint32_t n_fwd, n_fwd_retry, n_fwd_drop, n_hello;
static volatile uint8_t my_anchor_id = SN_ID_BCAST; /* learned from the nRF's frames */

static const char *type_name(uint8_t t)
{
	switch (t) {
	case SN_T_ATTACH: return "ATTACH";
	case SN_T_DETACH: return "DETACH";
	case SN_T_ALERT:  return "ALERT";
	case SN_T_CMD:    return "CMD";
	case SN_T_SIGHTING: return "SIGHTING";
	case SN_T_VOICE_STATE: return "VOICE_STATE";
	default:          return "?";
	}
}

/* One provisioning reply to our nRF, which prints it on its USB console. Sent
 * before returning: SET and ERASE reboot 300 ms later. Its own frame buffer:
 * down_task may be writing at the same time (uart_write_bytes keeps whole
 * writes apart). */
static void prov_reply(const char *line)
{
	static uint8_t body[sizeof(sn_hdr_t) + SN_PROV_LINE_MAX];
	static uint8_t frame[SN_LINK_FRAME_MAX(sizeof(body))];
	size_t len = strnlen(line, SN_PROV_LINE_MAX);
	sn_hdr_t h = {
		.ver = SN_PROTO_VER, .src_id = my_anchor_id, .dest_id = my_anchor_id,
		.type = SN_T_PROV, .len = (uint8_t)len,
	};

	memcpy(body, &h, sizeof(h));
	memcpy(body + sizeof(h), line, len);
	len = sn_link_pack(body, sizeof(h) + len, frame);
	if (len) {
		uart_write_bytes(UART_PORT, frame, len);
		uart_wait_tx_done(UART_PORT, pdMS_TO_TICKS(100));
	}
	ESP_LOGI(TAG, "-> PROV %s", line);
}

static void handle_body(const uint8_t *b, size_t n)
{
	sn_hdr_t h;

	if (n < sizeof(h)) {
		n_bad++;
		return;
	}
	memcpy(&h, b, sizeof(h));
	if (h.ver != SN_PROTO_VER || sizeof(h) + h.len != n) {
		ESP_LOGW(TAG, "bad header: ver=%u len=%u body=%u", h.ver, h.len, (unsigned)n);
		n_bad++;
		return;
	}
	n_ok++;
	my_anchor_id = h.src_id;

	if (h.type == SN_T_NRF_STATUS) {
		/* Only for us: it tells us our anchor ID with no wearable around. */
		if (h.len == sizeof(sn_nrf_status_t) || h.len == SN_NRF_STATUS_LEN_V1) {
			sn_nrf_status_t st = {0};

			memcpy(&st, b + sizeof(h), h.len);
			ESP_LOGD(TAG, "<- NRF_STATUS anchor=%u up=%" PRIu32 " heard=%u dropped=%u",
				 h.src_id, st.uptime_s, st.adv_heard, st.link_dropped);
			/* A provisioned nRF sets our company ID too (reboots once). */
			sn_prov_esp_from_nrf(st.company);
		}
		return;
	}

	if (h.type == SN_T_PROV) {
		/* "SN ESP ..." from the host, through our nRF: never on the mesh. */
		char line[SN_PROV_LINE_MAX + 1];

		if (h.len <= SN_PROV_LINE_MAX) {
			memcpy(line, b + sizeof(h), h.len);
			line[h.len] = '\0';
			ESP_LOGI(TAG, "<- PROV %s", line);
			if (!sn_prov_esp_line_to(line, prov_reply)) {
				prov_reply("SN-ERR not a provisioning line");
			}
		}
		return;
	}

	if (sn_voice_relay_from_nrf(&h, b, n)) {
		return;
	}

	if ((h.type == SN_T_ATTACH || h.type == SN_T_DETACH) && h.len == sizeof(sn_attach_t)) {
		sn_attach_t a;

		memcpy(&a, b + sizeof(h), sizeof(a));
		ESP_LOGI(TAG, "<- %s anchor=%u wearable=%u conn_cnt=%u rssi=%d seq=%u",
			 type_name(h.type), h.src_id, a.wearable_id, a.conn_cnt, a.rssi, h.seq);
	} else {
		ESP_LOGI(TAG, "<- %s src=%u dest=%u seq=%u len=%u",
			 type_name(h.type), h.src_id, h.dest_id, h.seq, h.len);
	}

	fwd_item_t it = { .len = n };

	memcpy(it.body, b, n);
	if (xQueueSend(fwd_q, &it, 0) != pdTRUE) {
		n_fwd_drop++;
		ESP_LOGW(TAG, "forward queue full, dropped seq=%u", h.seq);
	}
}

static void rx_task(void *arg)
{
	static uint8_t frame[FRAME_MAX], body[SN_LINK_MAX_BODY + 2], chunk[128];
	size_t fl = 0;
	bool skipping = false; /* overlong frame: drop bytes until the next 0x00 */

	while (1) {
		int n = uart_read_bytes(UART_PORT, chunk, sizeof(chunk), pdMS_TO_TICKS(100));

		if (n > 0) {
			n_bytes += n;
		}
		for (int i = 0; i < n; i++) {
			uint8_t c = chunk[i];

			if (c != 0x00) {
				if (fl < sizeof(frame)) {
					frame[fl++] = c;
				} else if (!skipping) {
					skipping = true;
					n_overlong++;
				}
				continue;
			}
			/* Delimiter: one complete frame (or line noise) in frame[0..fl). */
			if (!skipping && fl > 0) {
				size_t bl = sn_link_unpack(frame, fl, body);

				if (bl) {
					handle_body(body, bl);
				} else {
					n_bad++;
					ESP_LOGW(TAG, "dropped %u B frame (COBS/CRC)", (unsigned)fl);
				}
			}
			fl = 0;
			skipping = false;
		}
	}
}

static bool mesh_ready(void)
{
	return sn_parent_ok && esp_timer_get_time() - sn_parent_up_us >= SN_SETTLE_US;
}

static void fwd_task(void *arg)
{
	fwd_item_t it;

	while (1) {
		xQueueReceive(fwd_q, &it, portMAX_DELAY);

		/* Hold the frame until it can actually reach the root. */
		while (1) {
			while (!mesh_ready()) {
				vTaskDelay(pdMS_TO_TICKS(200));
			}
			mesh_data_t d = {
				.data = it.body, .size = it.len,
				.proto = MESH_PROTO_BIN, .tos = MESH_TOS_P2P,
			};
			esp_err_t err = esp_mesh_send(NULL, &d, 0, NULL, 0); /* NULL = root */

			if (err == ESP_OK) {
				break;
			}
			n_fwd_retry++;
			ESP_LOGW(TAG, "mesh send: %s, retrying", esp_err_to_name(err));
			vTaskDelay(pdMS_TO_TICKS(500));
		}
		n_fwd++;
		sn_led_flicker();

		sn_hdr_t h;

		memcpy(&h, it.body, sizeof(h));
		ESP_LOGI(TAG, "-> root %s seq=%u", type_name(h.type), h.seq);
	}
}

/* ESP -> nRF. Only down_task writes, so the UART needs no lock. */
void anchor_nrf_send(const void *body, size_t n)
{
	static uint8_t frame[FRAME_MAX];
	size_t len = sn_link_pack(body, n, frame);

	if (len) {
		uart_write_bytes(UART_PORT, frame, len);
	}
}

static void down_task(void *arg)
{
	static uint8_t buf[MESH_MTU];
	mesh_addr_t from;
	mesh_data_t d;
	int flag;

	while (1) {
		d.data = buf;
		d.size = sizeof(buf);
		if (esp_mesh_recv(&from, &d, portMAX_DELAY, &flag, NULL, 0) != ESP_OK) {
			continue;
		}
		sn_hdr_t h;

		if (d.size < sizeof(h)) {
			n_bad++;
			continue;
		}
		memcpy(&h, buf, sizeof(h));
		if (h.ver != SN_PROTO_VER || sizeof(h) + h.len != d.size) {
			n_bad++;
		} else if (h.type == SN_T_CMD) {
			/* A reminder for wearable dest_id: our nRF advertises it. */
			ESP_LOGI(TAG, "<- root CMD wearable=%u len=%u", h.dest_id, h.len);
			anchor_nrf_send(buf, d.size);
			sn_led_flicker();
		} else if (!sn_voice_relay_from_root(&h, buf, d.size)) {
			n_bad++;
		}
	}
}

/* The root drops children that send nothing for 10 s (assoc expire), and an
 * idle anchor would also keep re-entering the post-join settle wait. */
#define HELLO_MS 3000

static void hello_task(void *arg)
{
	uint16_t seq = 0;

	while (1) {
		vTaskDelay(pdMS_TO_TICKS(HELLO_MS));
		if (!sn_parent_ok) {
			continue;
		}
		struct __attribute__((packed)) {
			sn_hdr_t h;
			sn_hello_t b;
		} m = {
			.h = {
				.ver = SN_PROTO_VER, .src_id = my_anchor_id, .dest_id = SN_ID_ROOT,
				.type = SN_T_HELLO, .seq = seq++, .len = sizeof(sn_hello_t),
			},
		};
		wifi_ap_record_t ap;
		UBaseType_t q = uxQueueMessagesWaiting(fwd_q);

		m.b.layer = esp_mesh_get_layer();
		m.b.parent_rssi = esp_wifi_sta_get_ap_info(&ap) == ESP_OK ? ap.rssi : 0;
		m.b.queued = q > 255 ? 255 : q;
		m.b.uptime_s = (uint32_t)(esp_timer_get_time() / 1000000);
		m.b.uart_ok = n_ok;
		m.b.uart_bad = n_bad;
		mesh_addr_t parent;

		if (esp_mesh_get_parent_bssid(&parent) == ESP_OK) {
			memcpy(m.b.parent, parent.addr, sizeof(m.b.parent));
		}

		mesh_data_t d = {
			.data = (uint8_t *)&m, .size = sizeof(m),
			.proto = MESH_PROTO_BIN, .tos = MESH_TOS_P2P,
		};

		if (esp_mesh_send(NULL, &d, 0, NULL, 0) == ESP_OK) {
			n_hello++;
		}
	}
}

static void stats_task(void *arg)
{
	while (1) {
		vTaskDelay(pdMS_TO_TICKS(30000));

		wifi_ap_record_t ap;
		int rssi = sn_parent_ok && esp_wifi_sta_get_ap_info(&ap) == ESP_OK ? ap.rssi : 0;

		printf("STAT t=%" PRIu32 "s role=ANCHOR layer=%d parent=%s rssi=%d "
		       "uart bytes=%" PRIu32 " ok=%" PRIu32 " bad=%" PRIu32 " overlong=%" PRIu32 " "
		       "fwd ok=%" PRIu32 " retry=%" PRIu32 " drop=%" PRIu32 " queued=%u hello=%" PRIu32 "\n",
		       (uint32_t)(esp_timer_get_time() / 1000000), esp_mesh_get_layer(),
		       sn_parent_ok ? "up" : "down", rssi,
		       n_bytes, n_ok, n_bad, n_overlong, n_fwd, n_fwd_retry, n_fwd_drop,
		       (unsigned)uxQueueMessagesWaiting(fwd_q), n_hello);
		sn_voice_relay_print();
	}
}

void anchor_start(void)
{
	const uart_config_t cfg = {
		.baud_rate = CONFIG_ANCHOR_UART_BAUD,
		.data_bits = UART_DATA_8_BITS,
		.parity = UART_PARITY_DISABLE,
		.stop_bits = UART_STOP_BITS_1,
		.flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
		.source_clk = UART_SCLK_DEFAULT,
	};

	ESP_ERROR_CHECK(uart_driver_install(UART_PORT, 2048, 4096, 0, NULL, 0));
	ESP_ERROR_CHECK(uart_param_config(UART_PORT, &cfg));
	ESP_ERROR_CHECK(uart_set_pin(UART_PORT, CONFIG_ANCHOR_UART_TX_GPIO,
				     CONFIG_ANCHOR_UART_RX_GPIO,
				     UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
	uart_flush_input(UART_PORT);
	ESP_LOGI(TAG, "UART2 TX=%d RX=%d %d 8N1, waiting for nRF frames",
		 CONFIG_ANCHOR_UART_TX_GPIO, CONFIG_ANCHOR_UART_RX_GPIO, CONFIG_ANCHOR_UART_BAUD);

	sn_prov_esp_console_start(); /* "SN ..." commands on a DevKit anchor's USB */
	fwd_q = xQueueCreate(FWD_DEPTH, sizeof(fwd_item_t));
	xTaskCreate(rx_task, "rx", 4096, NULL, 10, NULL);
	xTaskCreate(fwd_task, "fwd", 4096, NULL, 6, NULL);
	xTaskCreate(down_task, "down", 4096, NULL, 9, NULL);
	xTaskCreate(hello_task, "hello", 3072, NULL, 4, NULL);
	xTaskCreate(stats_task, "stats", 3072, NULL, 2, NULL);
}

/* This image is an anchor (sn_esp.h): the core calls this once the mesh is up. */
const bool sn_image_is_root = false;

void sn_image_start(void)
{
	anchor_start();
}
