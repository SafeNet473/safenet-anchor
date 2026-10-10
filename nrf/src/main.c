/* SafeNet anchor, nRF52840 side.
 *
 * Scans for SafeNet wearables (manufacturer data with SN_COMPANY_ID and an ID
 * in the wearable range), connects straight from the advertisement it just
 * received, and tells the ESP over UART:
 *   SN_T_ATTACH {wearable_id, conn_cnt, rssi} on connect
 *   SN_T_DETACH {same}                         on disconnect
 * The ESP forwards these through the mesh to the root.
 *
 * LED (P0.15): short blink every 2 s while scanning, solid while connected. */
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/logging/log.h>

#include "safenet_proto.h"
#include "sn_link.h"

LOG_MODULE_REGISTER(anchor, LOG_LEVEL_INF);

static const struct device *uart = DEVICE_DT_GET(DT_NODELABEL(uart0));
static const struct gpio_dt_spec led = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);

static struct bt_conn *wear_conn;
static sn_attach_t pending; /* from the advertisement we are connecting from */
static sn_attach_t cur;     /* the wearable currently connected */

/* ---- UART to the ESP ---------------------------------------------------- */

struct sn_evt {
	uint8_t type;
	sn_attach_t a;
};
K_MSGQ_DEFINE(evt_q, sizeof(struct sn_evt), 8, 4);
static K_SEM_DEFINE(tx_done, 0, 1);

static void uart_cb(const struct device *dev, struct uart_event *evt, void *user_data)
{
	if (evt->type == UART_TX_DONE || evt->type == UART_TX_ABORTED) {
		k_sem_give(&tx_done);
	}
}

static void send_evt(const struct sn_evt *e)
{
	static uint16_t seq;
	/* EasyDMA reads from RAM until TX_DONE: keep the frame static. */
	static uint8_t frame[SN_LINK_FRAME_MAX(sizeof(sn_hdr_t) + sizeof(sn_attach_t))];
	uint8_t body[sizeof(sn_hdr_t) + sizeof(sn_attach_t)];
	sn_hdr_t h = {
		.ver = SN_PROTO_VER,
		.src_id = CONFIG_SN_ANCHOR_ID,
		.dest_id = SN_ID_ROOT,
		.type = e->type,
		.seq = sys_cpu_to_le16(seq),
		.len = sizeof(sn_attach_t),
	};

	memcpy(body, &h, sizeof(h));
	memcpy(body + sizeof(h), &e->a, sizeof(e->a));

	size_t n = sn_link_pack(body, sizeof(body), frame);
	int err = uart_tx(uart, frame, n, SYS_FOREVER_US);

	if (err || k_sem_take(&tx_done, K_MSEC(50))) {
		LOG_ERR("uart tx failed (%d)", err);
		return;
	}
	LOG_INF("-> %s wearable=%u conn_cnt=%u rssi=%d seq=%u (%u B)",
		e->type == SN_T_ATTACH ? "ATTACH" : "DETACH", e->a.wearable_id,
		sys_le16_to_cpu(e->a.conn_cnt), e->a.rssi, seq, n);
	LOG_HEXDUMP_DBG(frame, n, "frame");
	seq++;
}

/* BT callbacks only queue; this thread does the (blocking) UART work. */
static void tx_thread(void)
{
	struct sn_evt e;

	while (1) {
		k_msgq_get(&evt_q, &e, K_FOREVER);
		send_evt(&e);
	}
}
K_THREAD_DEFINE(tx_tid, 1024, tx_thread, NULL, NULL, NULL, 7, 0, 0);

static void queue_evt(uint8_t type, const sn_attach_t *a)
{
	struct sn_evt e = {.type = type, .a = *a};

	if (k_msgq_put(&evt_q, &e, K_NO_WAIT)) {
		LOG_WRN("event queue full, dropped type %u", type);
	}
}

/* ---- BLE: scan, filter, connect ----------------------------------------- */

static void scan_start(void);

static bool parse_ad(struct bt_data *d, void *user_data)
{
	sn_adv_t *adv = user_data;

	if (d->type == BT_DATA_MANUFACTURER_DATA && d->data_len == sizeof(sn_adv_t)) {
		memcpy(adv, d->data, sizeof(*adv));
		return false; /* stop parsing */
	}
	return true;
}

static void device_found(const bt_addr_le_t *addr, int8_t rssi, uint8_t type,
			 struct net_buf_simple *ad)
{
	sn_adv_t adv = {0};
	int err;

	if (wear_conn || type != BT_GAP_ADV_TYPE_ADV_IND || rssi < CONFIG_SN_ANCHOR_MIN_RSSI) {
		return;
	}
	bt_data_parse(ad, parse_ad, &adv);
	if (sys_le16_to_cpu(adv.company) != SN_COMPANY_ID ||
	    adv.wearable_id < SN_ID_WEAR_MIN || adv.wearable_id > SN_ID_WEAR_MAX) {
		return; /* not a SafeNet wearable: never connect */
	}

	if (bt_le_scan_stop()) {
		return;
	}
	/* conn_cnt comes from this very advertisement, never a cached one. */
	pending = (sn_attach_t){
		.wearable_id = adv.wearable_id,
		.conn_cnt = adv.conn_cnt,
		.rssi = rssi,
	};
	LOG_INF("wearable %u seen (conn_cnt=%u, %d dBm), connecting", adv.wearable_id,
		sys_le16_to_cpu(adv.conn_cnt), rssi);

	err = bt_conn_le_create(addr, BT_CONN_LE_CREATE_CONN, BT_LE_CONN_PARAM_DEFAULT,
				&wear_conn);
	if (err) {
		LOG_WRN("create conn: %d", err);
		wear_conn = NULL;
		scan_start();
	}
}

static void scan_work_handler(struct k_work *work)
{
	int err = bt_le_scan_start(BT_LE_SCAN_PASSIVE, device_found);

	if (err && err != -EALREADY) {
		LOG_ERR("scan start: %d", err);
		return;
	}
	LOG_INF("scanning");
}
static K_WORK_DEFINE(scan_work, scan_work_handler);

static void scan_start(void)
{
	k_work_submit(&scan_work);
}

static void connected(struct bt_conn *conn, uint8_t err)
{
	if (conn != wear_conn) {
		return;
	}
	if (err) {
		/* Wearable vanished or the attempt timed out; recycled() rescans. */
		LOG_WRN("connect failed: 0x%02x", err);
		bt_conn_unref(wear_conn);
		wear_conn = NULL;
		return;
	}
	cur = pending;
	LOG_INF("connected to wearable %u", cur.wearable_id);
	queue_evt(SN_T_ATTACH, &cur);
}

static void disconnected(struct bt_conn *conn, uint8_t reason)
{
	if (conn != wear_conn) {
		return;
	}
	LOG_INF("wearable %u disconnected (reason 0x%02x)", cur.wearable_id, reason);
	queue_evt(SN_T_DETACH, &cur);
	bt_conn_unref(wear_conn);
	wear_conn = NULL;
}

/* Connection slot free again: back to scanning. */
static void recycled(void)
{
	scan_start();
}

BT_CONN_CB_DEFINE(conn_cb) = {
	.connected = connected,
	.disconnected = disconnected,
	.recycled = recycled,
};

int main(void)
{
	int err;

	if (!device_is_ready(uart) || !gpio_is_ready_dt(&led)) {
		LOG_ERR("uart0 or LED not ready");
		return 0;
	}
	uart_callback_set(uart, uart_cb, NULL);
	gpio_pin_configure_dt(&led, GPIO_OUTPUT_INACTIVE);

	err = bt_enable(NULL);
	if (err) {
		LOG_ERR("bt_enable: %d", err);
		return 0;
	}
	LOG_INF("SafeNet anchor %d ready", CONFIG_SN_ANCHOR_ID);
	scan_start();

	while (1) {
		if (wear_conn) {
			gpio_pin_set_dt(&led, 1);
			k_sleep(K_MSEC(500));
		} else {
			gpio_pin_set_dt(&led, 1);
			k_sleep(K_MSEC(50));
			gpio_pin_set_dt(&led, 0);
			k_sleep(K_MSEC(1950));
		}
	}
}
