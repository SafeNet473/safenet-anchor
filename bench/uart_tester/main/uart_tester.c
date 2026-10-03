/*
 * SafeNet Test 1 — ESP32 UART2 <-> nRF52840 echo tester.
 *
 * Frame (little-endian): [0xA5][len][seq u16][t_us u32][payload len B][crc16]
 * CRC16 (esp_rom_crc16_le) covers len..payload, not the sync byte.
 * The nRF echoes bytes verbatim, so RTT = now - t_us on reception.
 */
#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/uart.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "esp_log.h"
#include "esp_rom_crc.h"

static const char *TAG = "uart_tester";

#define UART_PORT     UART_NUM_2
#define SYNC          0xA5
#define HDR_LEN       8                     /* sync + len + seq + t_us */
#define FRAME_LEN(n)  (HDR_LEN + (n) + 2)
#define MAX_FRAME     FRAME_LEN(240)
#define RX_TIMEOUT    pdMS_TO_TICKS(50)

#define BIN_US        100
#define N_BINS        500                   /* 0..50 ms, last bin = overflow */

static volatile uint32_t sent, recv, lost, crc_err, trunc, junk;
static volatile uint32_t rtt_max;
static uint64_t rtt_sum_us;
static uint32_t hist[N_BINS];
static TaskHandle_t tx_h, rx_h, stats_h;

/* Driver-level error events: tell us whether bytes die in the ESP itself. */
static QueueHandle_t uart_evq;
static volatile uint32_t ev_fifo_ovf, ev_buf_full, ev_frame_err, ev_parity_err;

static void tx_task(void *arg)
{
	const uint8_t n = CONFIG_TESTER_PAYLOAD_LEN;
	uint8_t f[MAX_FRAME];
	uint16_t seq = 0;
	TickType_t last = xTaskGetTickCount();

	for (;;) {
		f[0] = SYNC;
		f[1] = n;
		memcpy(&f[2], &seq, 2);
		for (int i = 0; i < n; i++) {
			f[HDR_LEN + i] = (uint8_t)(seq + i);
		}
		/* Timestamp as late as possible so RTT excludes frame building. */
		uint32_t t = (uint32_t)esp_timer_get_time();
		memcpy(&f[4], &t, 4);
		uint16_t crc = esp_rom_crc16_le(0, &f[1], HDR_LEN - 1 + n);
		memcpy(&f[HDR_LEN + n], &crc, 2);

		uart_write_bytes(UART_PORT, f, FRAME_LEN(n));
		sent++;
		seq++;

		if (CONFIG_TESTER_PERIOD_MS > 0) {
			vTaskDelayUntil(&last, pdMS_TO_TICKS(CONFIG_TESTER_PERIOD_MS));
		}
	}
}

static void rx_task(void *arg)
{
	uint8_t f[MAX_FRAME];
	bool have_seq = false;
	uint16_t expect = 0;

	for (;;) {
		/* 1. Hunt for the sync byte; anything else is junk. */
		if (uart_read_bytes(UART_PORT, &f[0], 1, portMAX_DELAY) != 1) {
			continue;
		}
		if (f[0] != SYNC) {
			junk++;
			continue;
		}
		/* 2. Length byte tells us how much more to read. */
		if (uart_read_bytes(UART_PORT, &f[1], 1, RX_TIMEOUT) != 1) {
			trunc++;
			continue;
		}
		uint8_t n = f[1];
		if (n == 0 || n > 240) {
			junk++;          /* 0xA5 inside a payload, not a real header */
			continue;
		}
		int rest = FRAME_LEN(n) - 2;
		if (uart_read_bytes(UART_PORT, &f[2], rest, RX_TIMEOUT) != rest) {
			trunc++;
			continue;
		}
		uint32_t now = (uint32_t)esp_timer_get_time();

		/* 3. Integrity. */
		uint16_t crc, calc = esp_rom_crc16_le(0, &f[1], HDR_LEN - 1 + n);
		memcpy(&crc, &f[HDR_LEN + n], 2);
		if (crc != calc) {
			crc_err++;
			continue;
		}

		/* 4. Sequence gaps = frames lost somewhere in the loop. */
		uint16_t seq;
		uint32_t t;
		memcpy(&seq, &f[2], 2);
		memcpy(&t, &f[4], 4);
		if (have_seq && seq != expect) {
			uint16_t gap = (uint16_t)(seq - expect);
			if (gap < 0x8000) {
				lost += gap;
			}
		}
		have_seq = true;
		expect = seq + 1;

		/* 5. Latency. */
		uint32_t rtt = now - t;
		rtt_sum_us += rtt;
		if (rtt > rtt_max) {
			rtt_max = rtt;
		}
		uint32_t bin = rtt / BIN_US;
		hist[bin < N_BINS ? bin : N_BINS - 1]++;
		recv++;
	}
}

static void event_task(void *arg)
{
	uart_event_t ev;

	for (;;) {
		if (xQueueReceive(uart_evq, &ev, portMAX_DELAY) != pdTRUE) {
			continue;
		}
		switch (ev.type) {
		case UART_FIFO_OVF:    ev_fifo_ovf++;   break; /* HW FIFO overran: ISR too late */
		case UART_BUFFER_FULL: ev_buf_full++;   break; /* driver ring buffer full */
		case UART_FRAME_ERR:   ev_frame_err++;  break; /* bad stop bit: wire/baud issue */
		case UART_PARITY_ERR:  ev_parity_err++; break;
		default:               break;
		}
	}
}

static uint32_t p99_us(void)
{
	uint32_t total = 0, acc = 0;
	for (int i = 0; i < N_BINS; i++) {
		total += hist[i];
	}
	if (total == 0) {
		return 0;
	}
	uint32_t target = total - total / 100; /* 99th percentile rank */
	for (int i = 0; i < N_BINS; i++) {
		acc += hist[i];
		if (acc >= target) {
			/* Last bin collects everything >= 50 ms: no upper edge. */
			return i == N_BINS - 1 ? UINT32_MAX : (i + 1) * BIN_US;
		}
	}
	return UINT32_MAX;
}

static void stats_task(void *arg)
{
	static char rt_buf[1024];
	TaskStatus_t st[24];
	uint32_t prev_idle[2] = {0}, prev_total = 0;

	for (;;) {
		vTaskDelay(pdMS_TO_TICKS(5000));

		/* Per-core load over the last window: 100 - idle share of wall time.
		 * The run-time counter is esp_timer based, so total is wall-clock us. */
		uint32_t total;
		UBaseType_t nt = uxTaskGetSystemState(st, 24, &total);
		uint32_t idle[2] = {0};
		UBaseType_t tx_hw = 0, rx_hw = 0, stats_hw = 0;
		for (UBaseType_t i = 0; i < nt; i++) {
			if (strcmp(st[i].pcTaskName, "IDLE0") == 0) idle[0] = st[i].ulRunTimeCounter;
			if (strcmp(st[i].pcTaskName, "IDLE1") == 0) idle[1] = st[i].ulRunTimeCounter;
			if (st[i].xHandle == tx_h)    tx_hw = st[i].usStackHighWaterMark;
			if (st[i].xHandle == rx_h)    rx_hw = st[i].usStackHighWaterMark;
			if (st[i].xHandle == stats_h) stats_hw = st[i].usStackHighWaterMark;
		}
		uint32_t dt = total - prev_total;
		float cpu0 = 100.0f - 100.0f * (idle[0] - prev_idle[0]) / dt;
		float cpu1 = 100.0f - 100.0f * (idle[1] - prev_idle[1]) / dt;
		prev_total = total;
		prev_idle[0] = idle[0];
		prev_idle[1] = idle[1];

		uint32_t r = recv;
		printf("\n== STATS t=%llds baud=%d payload=%d period=%dms ==\n",
		       esp_timer_get_time() / 1000000, CONFIG_TESTER_BAUD,
		       CONFIG_TESTER_PAYLOAD_LEN, CONFIG_TESTER_PERIOD_MS);
		printf("sent=%" PRIu32 " recv=%" PRIu32 " lost=%" PRIu32 " crc=%" PRIu32
		       " trunc=%" PRIu32 " junk=%" PRIu32 " inflight=%" PRId32 "\n",
		       sent, r, lost, crc_err, trunc, junk, (int32_t)(sent - r - lost));
		uint32_t p99 = p99_us();
		char p99s[16];
		if (p99 == UINT32_MAX) {
			snprintf(p99s, sizeof(p99s), ">%d", N_BINS * BIN_US);
		} else {
			snprintf(p99s, sizeof(p99s), "<=%" PRIu32, p99);
		}
		printf("rtt_us avg=%" PRIu32 " p99%s max=%" PRIu32 "\n",
		       r ? (uint32_t)(rtt_sum_us / r) : 0, p99s, rtt_max);
		printf("uart_ev fifo_ovf=%" PRIu32 " buf_full=%" PRIu32 " frame_err=%" PRIu32
		       " parity_err=%" PRIu32 "\n",
		       ev_fifo_ovf, ev_buf_full, ev_frame_err, ev_parity_err);
		printf("cpu0=%.1f%% cpu1=%.1f%% heap_free=%" PRIu32 " heap_min=%" PRIu32 "\n",
		       cpu0, cpu1, esp_get_free_heap_size(), esp_get_minimum_free_heap_size());
		printf("stack_free_B tx=%u rx=%u stats=%u\n", tx_hw, rx_hw, stats_hw);
		vTaskGetRunTimeStats(rt_buf);
		printf("%s", rt_buf);
	}
}

void app_main(void)
{
	const uart_config_t cfg = {
		.baud_rate = CONFIG_TESTER_BAUD,
		.data_bits = UART_DATA_8_BITS,
		.parity = UART_PARITY_DISABLE,
		.stop_bits = UART_STOP_BITS_1,
		.flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
		.source_clk = UART_SCLK_DEFAULT,
	};
	ESP_ERROR_CHECK(uart_driver_install(UART_PORT, 4096, 2048, 64, &uart_evq, 0));
	ESP_ERROR_CHECK(uart_param_config(UART_PORT, &cfg));
	ESP_ERROR_CHECK(uart_set_pin(UART_PORT, CONFIG_TESTER_TX_GPIO, CONFIG_TESTER_RX_GPIO,
				     UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
	uart_flush_input(UART_PORT);

	ESP_LOGI(TAG, "UART2 TX=%d RX=%d %d 8N1, payload=%d B, frame=%d B, period=%d ms",
		 CONFIG_TESTER_TX_GPIO, CONFIG_TESTER_RX_GPIO, CONFIG_TESTER_BAUD,
		 CONFIG_TESTER_PAYLOAD_LEN, FRAME_LEN(CONFIG_TESTER_PAYLOAD_LEN),
		 CONFIG_TESTER_PERIOD_MS);

	/* RX gets core 1 and the highest priority so timestamps are taken promptly;
	 * TX and stats share core 0 with the UART ISR. */
	xTaskCreatePinnedToCore(rx_task, "rx", 4096, NULL, 10, &rx_h, 1);
	xTaskCreatePinnedToCore(tx_task, "tx", 4096, NULL, 9, &tx_h, 0);
	xTaskCreatePinnedToCore(event_task, "uart_ev", 3072, NULL, 8, NULL, 1);
	xTaskCreatePinnedToCore(stats_task, "stats", 4096, NULL, 2, &stats_h, 0);
}
