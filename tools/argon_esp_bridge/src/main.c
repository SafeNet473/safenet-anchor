/*
 * USB to ESP32 serial bridge for the Particle Argon.
 *
 * The nRF52840's USB port appears as a CDC ACM serial port. Bytes pass both
 * ways between it and UART1, which is wired to the ESP32's UART0 (GPIO1/GPIO3),
 * the port the ESP32 ROM bootloader listens on. The host's baud rate is copied
 * to UART1, and the host's DTR/RTS drive the ESP32's EN and GPIO0 the way the
 * usual two-transistor auto-reset circuit does, so esptool works unchanged.
 * Setting 1200 baud reboots into the UF2 bootloader (see to_bootloader).
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <sample_usbd.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/ring_buffer.h>
#include <zephyr/usb/usbd.h>
#include <zephyr/sys/reboot.h>
#include <hal/nrf_power.h>

LOG_MODULE_REGISTER(bridge, LOG_LEVEL_INF);

static const struct device *const cdc = DEVICE_DT_GET_ONE(zephyr_cdc_acm_uart);
static const struct device *const esp = DEVICE_DT_GET(DT_NODELABEL(uart1));

static const struct gpio_dt_spec esp_en = GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), esp_en_gpios);
static const struct gpio_dt_spec esp_boot =
	GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), esp_boot_gpios);
static const struct gpio_dt_spec led = GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), led_gpios);

/* USB -> ESP32 and ESP32 -> USB byte queues. Each has one producer and one
 * consumer, but a lock keeps them safe if that ever changes.
 */
RING_BUF_DECLARE(u2e, 2048);
RING_BUF_DECLARE(e2u, 8192);
static struct k_spinlock u2e_lock;
static struct k_spinlock e2u_lock;

static volatile bool cdc_rx_throttled;
static atomic_t e2u_dropped;
static atomic_t u2e_bytes;
static atomic_t e2u_bytes;
static atomic_t rx_errors;

/* UART1 async RX buffers, handed to the driver in turn. */
#define RX_BUF_LEN   256
#define RX_BUF_COUNT 3
#define RX_TIMEOUT_US 100
static uint8_t rx_bufs[RX_BUF_COUNT][RX_BUF_LEN];
static uint8_t rx_next;

static K_SEM_DEFINE(tx_kick, 0, 1);
static K_SEM_DEFINE(tx_done, 0, 1);
static K_SEM_DEFINE(rx_off, 0, 1);
/* Held while UART1 transmits or is being reconfigured. */
static K_MUTEX_DEFINE(esp_lock);

static uint32_t want_baud = 115200;
/* Set while baud_apply has RX stopped on purpose. */
static volatile bool reconfiguring;

static int esp_rx_start(void);

static uint32_t rb_put(struct ring_buf *rb, struct k_spinlock *lock, const uint8_t *d, uint32_t n)
{
	k_spinlock_key_t key = k_spin_lock(lock);
	uint32_t put = ring_buf_put(rb, d, n);

	k_spin_unlock(lock, key);
	return put;
}

static uint32_t rb_get(struct ring_buf *rb, struct k_spinlock *lock, uint8_t *d, uint32_t n)
{
	k_spinlock_key_t key = k_spin_lock(lock);
	uint32_t got = ring_buf_get(rb, d, n);

	k_spin_unlock(lock, key);
	return got;
}

static bool rb_empty(struct ring_buf *rb, struct k_spinlock *lock)
{
	k_spinlock_key_t key = k_spin_lock(lock);
	bool empty = ring_buf_is_empty(rb);

	k_spin_unlock(lock, key);
	return empty;
}

static uint32_t rb_space(struct ring_buf *rb, struct k_spinlock *lock)
{
	k_spinlock_key_t key = k_spin_lock(lock);
	uint32_t space = ring_buf_space_get(rb);

	k_spin_unlock(lock, key);
	return space;
}

/* ---- ESP32 control lines ---------------------------------------------- */

static void esp_set(bool run, bool boot_normal)
{
	/* Set GPIO0 before EN, so the strap is in place when the chip leaves reset. */
	gpio_pin_set_dt(&esp_boot, boot_normal);
	gpio_pin_set_dt(&esp_en, run);
}

/* The two-transistor circuit: EN is pulled low only when RTS is set and DTR
 * is not, and GPIO0 is pulled low only when DTR is set and RTS is not.
 * pyserial often changes DTR and RTS in two separate requests, and the
 * in-between state (both set) would release reset with GPIO0 still high. A
 * short settle time skips that state, as the RC on a real EN pin does.
 */
static void ctrl_apply(struct k_work *work)
{
	uint32_t dtr = 0, rts = 0;

	ARG_UNUSED(work);
	uart_line_ctrl_get(cdc, UART_LINE_CTRL_DTR, &dtr);
	uart_line_ctrl_get(cdc, UART_LINE_CTRL_RTS, &rts);

	bool run = !(rts && !dtr);
	bool boot_normal = !(dtr && !rts);

	esp_set(run, boot_normal);
	gpio_pin_set_dt(&led, dtr || rts);
	LOG_INF("DTR=%u RTS=%u -> EN=%s GPIO0=%s", dtr, rts, run ? "run" : "reset",
		boot_normal ? "high" : "low");
}
static K_WORK_DELAYABLE_DEFINE(ctrl_work, ctrl_apply);

/* ---- UART1 (ESP32) ----------------------------------------------------- */

static void esp_uart_cb(const struct device *dev, struct uart_event *evt, void *user_data)
{
	ARG_UNUSED(user_data);

	switch (evt->type) {
	case UART_TX_DONE:
	case UART_TX_ABORTED:
		k_sem_give(&tx_done);
		break;
	case UART_RX_RDY: {
		const uint8_t *p = evt->data.rx.buf + evt->data.rx.offset;
		uint32_t n = evt->data.rx.len;
		uint32_t put = rb_put(&e2u, &e2u_lock, p, n);

		atomic_add(&e2u_bytes, put);
		if (put < n) {
			atomic_add(&e2u_dropped, n - put);
		}
		uart_irq_tx_enable(cdc);
		break;
	}
	case UART_RX_BUF_REQUEST:
		uart_rx_buf_rsp(dev, rx_bufs[rx_next], RX_BUF_LEN);
		rx_next = (rx_next + 1) % RX_BUF_COUNT;
		break;
	case UART_RX_STOPPED:
		atomic_inc(&rx_errors);
		break;
	case UART_RX_DISABLED:
		/* After a line error, the driver stops RX; start it again. */
		if (reconfiguring) {
			k_sem_give(&rx_off);
		} else {
			esp_rx_start();
		}
		break;
	default:
		break;
	}
}

static int esp_rx_start(void)
{
	rx_next = 1;
	return uart_rx_enable(esp, rx_bufs[0], RX_BUF_LEN, RX_TIMEOUT_US);
}

/* Copy the host's baud rate to UART1. RX has to be stopped to change it. */
static void baud_apply(struct k_work *work)
{
	struct uart_config cfg;
	uint32_t baud = want_baud;
	int err;

	ARG_UNUSED(work);
	k_mutex_lock(&esp_lock, K_FOREVER);
	err = uart_config_get(esp, &cfg);
	if (err || cfg.baudrate == baud) {
		k_mutex_unlock(&esp_lock);
		return;
	}

	k_sem_reset(&rx_off);
	reconfiguring = true;
	if (uart_rx_disable(esp) == 0) {
		k_sem_take(&rx_off, K_MSEC(100));
	}

	uint32_t old = cfg.baudrate;

	cfg.baudrate = baud;
	cfg.flow_ctrl = UART_CFG_FLOW_CTRL_NONE;
	err = uart_configure(esp, &cfg);
	if (err) {
		cfg.baudrate = old;
		uart_configure(esp, &cfg);
		LOG_WRN("Baud %u not supported (%d), staying at %u", baud, err, old);
	} else {
		LOG_INF("ESP32 UART baud %u", baud);
	}
	reconfiguring = false;
	err = esp_rx_start();
	if (err) {
		LOG_ERR("RX restart failed: %d", err);
	}
	k_mutex_unlock(&esp_lock);
}
static K_WORK_DEFINE(baud_work, baud_apply);

/* "1200-baud touch", as on Arduino boards: a host that sets 1200 baud asks for
 * the UF2 bootloader (GPREGRET 0x57), so the anchor app goes back on with no
 * button press. esptool never uses 1200. The delay lets the USB control
 * transfer finish before the reboot. */
#define TOUCH_BAUD 1200
static void to_bootloader(struct k_work *work)
{
	ARG_UNUSED(work);
	LOG_WRN("1200-baud touch: to the UF2 bootloader");
	NRF_POWER->GPREGRET = 0x57;
	sys_reboot(SYS_REBOOT_WARM);
}
static K_WORK_DELAYABLE_DEFINE(boot_work, to_bootloader);

/* Drains the USB -> ESP32 queue into UART1. */
static void esp_tx_thread(void *a, void *b, void *c)
{
	static uint8_t buf[256];

	ARG_UNUSED(a);
	ARG_UNUSED(b);
	ARG_UNUSED(c);

	for (;;) {
		k_sem_take(&tx_kick, K_FOREVER);
		for (;;) {
			uint32_t n = rb_get(&u2e, &u2e_lock, buf, sizeof(buf));

			if (n == 0) {
				break;
			}
			if (cdc_rx_throttled) {
				cdc_rx_throttled = false;
				uart_irq_rx_enable(cdc);
			}
			k_mutex_lock(&esp_lock, K_FOREVER);
			k_sem_reset(&tx_done);
			if (uart_tx(esp, buf, n, SYS_FOREVER_US) == 0) {
				k_sem_take(&tx_done, K_FOREVER);
				atomic_add(&u2e_bytes, n);
			}
			k_mutex_unlock(&esp_lock);
		}
	}
}
K_THREAD_DEFINE(esp_tx_tid, 1024, esp_tx_thread, NULL, NULL, NULL, 2, 0, 0);

/* ---- USB CDC ACM ------------------------------------------------------- */

static void cdc_irq_cb(const struct device *dev, void *user_data)
{
	ARG_UNUSED(user_data);

	while (uart_irq_update(dev) && uart_irq_is_pending(dev)) {
		if (!cdc_rx_throttled && uart_irq_rx_ready(dev)) {
			uint8_t buf[64];
			uint32_t space = rb_space(&u2e, &u2e_lock);

			if (space == 0) {
				uart_irq_rx_disable(dev);
				cdc_rx_throttled = true;
			} else {
				int n = uart_fifo_read(dev, buf, MIN(space, sizeof(buf)));

				if (n > 0) {
					rb_put(&u2e, &u2e_lock, buf, n);
					k_sem_give(&tx_kick);
				}
			}
		}

		if (uart_irq_tx_ready(dev)) {
			uint8_t buf[64];
			uint32_t n = rb_get(&e2u, &e2u_lock, buf, sizeof(buf));

			if (n == 0) {
				uart_irq_tx_disable(dev);
				/* Data may have arrived between the get and the disable. */
				if (!rb_empty(&e2u, &e2u_lock)) {
					uart_irq_tx_enable(dev);
				}
			} else {
				int sent = uart_fifo_fill(dev, buf, n);

				if (sent < (int)n) {
					atomic_add(&e2u_dropped, n - MAX(sent, 0));
				}
			}
		}
	}
}

static void usbd_msg_cb(struct usbd_context *const ctx, const struct usbd_msg *msg)
{
	if (usbd_can_detect_vbus(ctx)) {
		if (msg->type == USBD_MSG_VBUS_READY) {
			int err = usbd_enable(ctx);

			if (err && err != -EALREADY) {
				LOG_ERR("USB enable failed: %d", err);
			}
		}
		if (msg->type == USBD_MSG_VBUS_REMOVED && usbd_disable(ctx)) {
			LOG_ERR("USB disable failed");
		}
	}

	if (msg->type == USBD_MSG_CDC_ACM_CONTROL_LINE_STATE) {
		k_work_reschedule(&ctrl_work, K_MSEC(5));
	}

	if (msg->type == USBD_MSG_CDC_ACM_LINE_CODING) {
		uint32_t baud = 0;

		if (uart_line_ctrl_get(msg->dev, UART_LINE_CTRL_BAUD_RATE, &baud) == 0 &&
		    baud == TOUCH_BAUD) {
			k_work_reschedule(&boot_work, K_MSEC(100));
		} else if (baud) {
			want_baud = baud;
			k_work_submit(&baud_work);
		}
	}
}

int main(void)
{
	struct usbd_context *usbd;
	struct uart_config cfg;
	int err;

	if (!gpio_is_ready_dt(&esp_en) || !gpio_is_ready_dt(&esp_boot) || !gpio_is_ready_dt(&led)) {
		LOG_ERR("GPIO not ready");
		return 0;
	}
	/* ESP32 runs its own firmware until the host asks for a reset. */
	gpio_pin_configure_dt(&esp_boot, GPIO_OUTPUT_ACTIVE);
	gpio_pin_configure_dt(&esp_en, GPIO_OUTPUT_ACTIVE);
	gpio_pin_configure_dt(&led, GPIO_OUTPUT_INACTIVE);

	if (!device_is_ready(cdc) || !device_is_ready(esp)) {
		LOG_ERR("UART not ready");
		return 0;
	}

	if (uart_config_get(esp, &cfg) == 0) {
		cfg.flow_ctrl = UART_CFG_FLOW_CTRL_NONE;
		uart_configure(esp, &cfg);
	}
	uart_callback_set(esp, esp_uart_cb, NULL);
	err = esp_rx_start();
	if (err) {
		LOG_ERR("ESP32 RX start failed: %d", err);
		return 0;
	}

	uart_irq_callback_set(cdc, cdc_irq_cb);

	usbd = sample_usbd_init_device(usbd_msg_cb);
	if (usbd == NULL) {
		LOG_ERR("USB init failed");
		return 0;
	}
	/* Started by the UF2 bootloader, VBUS is already there and its detect event
	 * came and went before this app ran: no VBUS_READY would follow. */
	if (!usbd_can_detect_vbus(usbd) || nrf_power_usbregstatus_vbusdet_get(NRF_POWER)) {
		err = usbd_enable(usbd);
		if (err && err != -EALREADY) {
			LOG_ERR("USB enable failed: %d", err);
			return 0;
		}
	}
	uart_irq_rx_enable(cdc);
	LOG_INF("Argon ESP32 bridge ready");

	for (;;) {
		k_sleep(K_SECONDS(5));
		LOG_INF("usb->esp %ld, esp->usb %ld, dropped %ld, rx errors %ld",
			atomic_get(&u2e_bytes), atomic_get(&e2u_bytes), atomic_get(&e2u_dropped),
			atomic_get(&rx_errors));
	}
	return 0;
}
