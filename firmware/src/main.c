/*
 * Copyright (c) 2026 Parker Reed
 * SPDX-License-Identifier: Apache-2.0
 *
 * framepad — host both Steam Frame controllers on a nice!nano (nRF52840) and present them to USB
 * as a single gamepad: an Xbox 360 wired controller, or an SInput pad with the grips as paddles.
 * Hold View + Menu ~2 s to swap. The USB side lives in usb_pad.c, the report layouts in pad_reports.h.
 *
 * Reverse-engineered BLE protocol (see docs/PROTOCOL.md):
 *   - Controllers advertise name "Frame Controller", Valve service 75c276c3-..., mfr company
 *     0x055D with role byte 0x04=right / 0x05=left.
 *   - Char d3d46a35-... [notify] streams [type][len][payload] messages: 0x14 (8B) input,
 *     0x1e (22B) IMU, plus housekeeping. No encryption needed to subscribe.
 *
 * Flow: scan -> connect directly at 2 ms LLPM -> discover -> subscribe -> merge both controllers
 * into one XInput report streamed over USB. Builds for board nice_nano/nrf52840.
 */
#include <zephyr/kernel.h>
#include <string.h>
#include <zephyr/bluetooth/addr.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/logging/log.h>
#include <bluetooth/scan.h>
#include <bluetooth/gatt_dm.h>
#include <bluetooth/hci_vs_sdc.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/fs/nvs.h>
#include <zephyr/storage/flash_map.h>
#include <zephyr/sys/reboot.h>
#include <hal/nrf_power.h>
#include "usb_pad.h"

LOG_MODULE_REGISTER(frame_central, LOG_LEVEL_INF);

static const struct bt_uuid_128 valve_svc = BT_UUID_INIT_128(
	BT_UUID_128_ENCODE(0x75c276c3, 0x8f97, 0x20bc, 0xa143, 0xb354244886d4));
static const struct bt_uuid_128 report_chr = BT_UUID_INIT_128(
	BT_UUID_128_ENCODE(0xd3d46a35, 0x4394, 0xe9aa, 0x5a43, 0xe7921120aaed));

#define VALVE_COMPANY_ID 0x055D
/* Nordic proprietary LLPM connection intervals: 0x0D01=1 ms, 0x0D02=2 ms, ... 0x0D06=6 ms.
 * Connect directly at 2 ms: two LLPM links at the SAME interval must be anchored 1 ms apart, and
 * the SDC only spaces them when they're ESTABLISHED at that interval. Connecting at 1 ms then
 * stretching both to 2 ms (the old path) left both anchors ~0.5 ms apart in a 2 ms frame, so they
 * fired together and collided every event — combined rate fell below a single controller. */
#define INTERVAL_LLPM 0x0D02   /* 2 ms LLPM: room for two controllers interleaved 1 ms apart */

struct ctrl {
	struct bt_conn *conn;
	char role;                 /* 'L' / 'R' / '?' */
	struct bt_gatt_subscribe_params sub;
	struct bt_gatt_exchange_params mtu;  /* raise ATT MTU so the 24-byte IMU report fits */
	uint32_t rx;               /* reports since last stats tick */
	uint16_t last_buttons;
	uint8_t buf[256];          /* reassembly across notifications */
	uint16_t buf_len;
};
static struct ctrl ctrls[CONFIG_BT_MAX_CONN];
static char pending_role = '?';   /* set at scan-match, consumed at connect (one at a time) */

/* Latest input from both controllers. Each half is kept separately so a drop on one doesn't clear the
 * other. Written from the BLE RX callback, copied by the pad thread. */
static struct pad pad;
static struct k_spinlock pad_lock;

static struct ctrl *ctrl_for(struct bt_conn *conn)
{
	for (int i = 0; i < ARRAY_SIZE(ctrls); i++) {
		if (ctrls[i].conn == conn) {
			return &ctrls[i];
		}
	}
	return NULL;
}

/* ---- report parsing ---- */
static struct half *half_for(const struct ctrl *c)
{
	return (c->role == 'L') ? &pad.l : (c->role == 'R') ? &pad.r : NULL;
}

static void on_input(struct ctrl *c, const uint8_t *p) /* 0x14, 8 bytes */
{
	/* Keep latest buttons (logged by the stats thread); IMU count is the rate metric. Per-report
	 * logging floods USB-CDC and stalls the BLE RX callback. */
	c->last_buttons = p[0] | (p[1] << 8);

	struct half *h = half_for(c);
	if (h) {
		k_spinlock_key_t key = k_spin_lock(&pad_lock);
		half_parse(h, p);
		k_spin_unlock(&pad_lock, key);
	}
}

static void on_imu(struct ctrl *c, const uint8_t *p) /* 0x1e, 22 bytes */
{
	c->rx++;   /* IMU streams continuously (~220 Hz) -> true connection throughput */
	ARG_UNUSED(p);
}

static void parse_stream(struct ctrl *c)
{
	uint16_t i = 0;
	while (i + 2 <= c->buf_len) {
		uint8_t t = c->buf[i], len = c->buf[i + 1];
		if (i + 2 + len > c->buf_len) {
			break;
		}
		if (t == 0x14 && len == 8) {
			on_input(c, &c->buf[i + 2]);
		} else if (t == 0x1e && len == 22) {
			on_imu(c, &c->buf[i + 2]);
		}
		i += 2 + len;
	}
	memmove(c->buf, &c->buf[i], c->buf_len - i);
	c->buf_len -= i;
}

static uint8_t on_notify(struct bt_conn *conn, struct bt_gatt_subscribe_params *params,
			 const void *data, uint16_t length)
{
	struct ctrl *c = ctrl_for(conn);
	if (!c || !data) {
		return BT_GATT_ITER_CONTINUE;
	}
	if (c->buf_len + length <= sizeof(c->buf)) {
		memcpy(&c->buf[c->buf_len], data, length);
		c->buf_len += length;
	} else {
		c->buf_len = 0;
	}
	parse_stream(c);
	return BT_GATT_ITER_CONTINUE;
}

/* ---- LLPM ---- */
static int enable_llpm_mode(void)
{
	sdc_hci_cmd_vs_llpm_mode_set_t cmd = { .enable = true };
	int err = hci_vs_sdc_llpm_mode_set(&cmd);
	LOG_INF("LLPM mode enable: %d", err);
	return err;
}

/* ---- GATT discovery ---- */
static void dm_completed(struct bt_gatt_dm *dm, void *ctx)
{
	struct ctrl *c = ctx;
	const struct bt_gatt_dm_attr *chr = bt_gatt_dm_char_by_uuid(dm, &report_chr.uuid);
	const struct bt_gatt_dm_attr *val = chr ? bt_gatt_dm_desc_by_uuid(dm, chr, &report_chr.uuid) : NULL;
	const struct bt_gatt_dm_attr *ccc = chr ? bt_gatt_dm_desc_by_uuid(dm, chr, BT_UUID_GATT_CCC) : NULL;
	if (!val || !ccc) {
		LOG_ERR("%c: report char/ccc not found", c->role);
		bt_gatt_dm_data_release(dm);
		return;
	}
	c->sub.notify = on_notify;
	c->sub.value = BT_GATT_CCC_NOTIFY;
	c->sub.value_handle = val->handle;
	c->sub.ccc_handle = ccc->handle;
	atomic_set_bit(c->sub.flags, BT_GATT_SUBSCRIBE_FLAG_VOLATILE);
	LOG_INF("%c: subscribe %d", c->role, bt_gatt_subscribe(c->conn, &c->sub));
	bt_gatt_dm_data_release(dm);
}

static void dm_service_not_found(struct bt_conn *conn, void *ctx) { LOG_ERR("valve service not found"); }
static void dm_error(struct bt_conn *conn, int err, void *ctx) { LOG_ERR("discovery error %d", err); }

static const struct bt_gatt_dm_cb dm_cb = {
	.completed = dm_completed,
	.service_not_found = dm_service_not_found,
	.error_found = dm_error,
};

static void mtu_cb(struct bt_conn *conn, uint8_t err, struct bt_gatt_exchange_params *params)
{
	struct ctrl *c = ctrl_for(conn);
	LOG_INF("%c MTU %u (err %u)", c ? c->role : '?', bt_gatt_get_mtu(conn), err);
}

/* ---- connection ---- */
static void connected(struct bt_conn *conn, uint8_t err)
{
	if (err) {
		LOG_WRN("connect failed 0x%02x", err);
		bt_scan_start(BT_SCAN_TYPE_SCAN_ACTIVE);
		return;
	}
	struct ctrl *c = NULL;
	for (int i = 0; i < ARRAY_SIZE(ctrls); i++) {
		if (!ctrls[i].conn) { c = &ctrls[i]; break; }
	}
	if (!c) { bt_conn_disconnect(conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN); return; }
	c->conn = bt_conn_ref(conn);
	c->role = pending_role;
	c->buf_len = 0;
	LOG_INF("connected (%c)", c->role);
	/* raise the ATT MTU so the 24-byte IMU notification (0x1e + 22) fits — otherwise only the small
	 * input reports get through and the IMU is silently dropped. */
	c->mtu.func = mtu_cb;
	bt_gatt_exchange_mtu(conn, &c->mtu);
	int derr = bt_gatt_dm_start(conn, &valve_svc.uuid, &dm_cb, c);
	if (derr) {
		LOG_ERR("dm_start %d", derr);
	}
	bt_scan_start(BT_SCAN_TYPE_SCAN_ACTIVE); /* look for the other controller */
}

static void disconnected(struct bt_conn *conn, uint8_t reason)
{
	struct ctrl *c = ctrl_for(conn);
	LOG_INF("disconnected 0x%02x", reason);
	if (c) {
		struct half *h = half_for(c);
		if (h) {
			k_spinlock_key_t key = k_spin_lock(&pad_lock);
			half_clear(h);
			k_spin_unlock(&pad_lock, key);
		}
		bt_conn_unref(c->conn);
		c->conn = NULL;
	}
	bt_scan_start(BT_SCAN_TYPE_SCAN_ACTIVE);
}

/* Diagnostic: fires if a *standard* LE connection-update completes. LLPM moves go through the
 * vendor HCI path and may not raise this — so silence here + a standard interval in the stats
 * readback means that connection never actually took the LLPM interval. */
static void le_param_updated(struct bt_conn *conn, uint16_t interval, uint16_t latency,
			     uint16_t timeout)
{
	struct ctrl *c = ctrl_for(conn);
	LOG_INF("%c param-updated: interval=%u (%u.%02u ms) latency=%u timeout=%u",
		c ? c->role : '?', interval, interval * 125 / 100, (interval * 125) % 100,
		latency, timeout);
}

BT_CONN_CB_DEFINE(conn_cb) = {
	.connected = connected,
	.disconnected = disconnected,
	.le_param_updated = le_param_updated,
};

/* ---- scan ---- */
static char role_from_mfr(uint8_t role) { return role == 0x05 ? 'L' : role == 0x04 ? 'R' : '?'; }

static bool mfr_cb(struct bt_data *data, void *user_data)
{
	if (data->type == BT_DATA_MANUFACTURER_DATA && data->data_len >= 3) {
		uint16_t cid = data->data[0] | data->data[1] << 8;
		if (cid == VALVE_COMPANY_ID) {
			*(char *)user_data = role_from_mfr(data->data[2]);
			return false;
		}
	}
	return true;
}

static void scan_filter_match(struct bt_scan_device_info *dev, struct bt_scan_filter_match *m,
			      bool connectable)
{
	char role = '?';
	bt_data_parse(dev->adv_data, mfr_cb, &role);
	char addr[BT_ADDR_LE_STR_LEN];
	bt_addr_le_to_str(dev->recv_info->addr, addr, sizeof(addr));
	pending_role = role;   /* consumed in connected() */
	LOG_INF("match %s role %c", addr, role);
}

BT_SCAN_CB_INIT(scan_cb, scan_filter_match, NULL, NULL, NULL);

static int scan_init(void)
{
	struct bt_scan_init_param p = {
		.connect_if_match = true,
		/* Connect directly at the 2 ms LLPM interval (LLPM enabled at startup). Each new link is
		 * established at this interval, so the SDC spaces the two controllers' anchors apart. */
		.conn_param = BT_LE_CONN_PARAM(INTERVAL_LLPM, INTERVAL_LLPM, 0, 400),
	};
	bt_scan_init(&p);
	bt_scan_cb_register(&scan_cb);
	int err = bt_scan_filter_add(BT_SCAN_FILTER_TYPE_UUID, &valve_svc.uuid);
	if (err) { return err; }
	return bt_scan_filter_enable(BT_SCAN_UUID_FILTER, false);
}

/* Reboot into the UF2 bootloader when the host opens the CDC port at 1200 baud (Arduino-style
 * "touch"), so reflashing never needs a GND-short. Host side: `stty -F /dev/ttyACM0 1200`. */
static void dfu_watch(void *a, void *b, void *c)
{
	const struct device *cdc = DEVICE_DT_GET(DT_CHOSEN(zephyr_console));
	while (1) {
		uint32_t baud = 0;
		if (uart_line_ctrl_get(cdc, UART_LINE_CTRL_BAUD_RATE, &baud) == 0 && baud == 1200) {
			nrf_power_gpregret_set(NRF_POWER, 0, 0x57); /* Adafruit UF2 DFU magic */
			sys_reboot(SYS_REBOOT_COLD);
		}
		k_msleep(150);
	}
}
K_THREAD_DEFINE(dfu_tid, 768, dfu_watch, NULL, NULL, NULL, 10, 0, 2000);

/* ---- mode memory + LED ---- */
#define NVS_ID_MODE 1
static struct nvs_fs nvs;
static bool nvs_ok;

static enum usb_mode mode_load(void)
{
	const struct flash_area *fa;
	uint8_t m = MODE_XBOX;

	if (flash_area_open(FIXED_PARTITION_ID(storage_partition), &fa)) {
		return MODE_XBOX;
	}
	nvs.flash_device = fa->fa_dev;
	nvs.offset = fa->fa_off;
	nvs.sector_size = 4096;
	nvs.sector_count = 3;
	int err = nvs_mount(&nvs);
	if (err) {   /* leftovers from other firmware (e.g. ZMK): wipe the partition once */
		err = flash_area_flatten(fa, 0, fa->fa_size);
		err = err ? err : nvs_mount(&nvs);
	}
	flash_area_close(fa);
	nvs_ok = err == 0;
	if (!nvs_ok || nvs_read(&nvs, NVS_ID_MODE, &m, sizeof(m)) != sizeof(m) || m >= MODE_COUNT) {
		return MODE_XBOX;
	}
	return m;
}

static const struct gpio_dt_spec led = GPIO_DT_SPEC_GET(DT_NODELABEL(blue_led), gpios);

static void led_show(enum usb_mode m) { gpio_pin_set_dt(&led, m == MODE_SINPUT); }

/* Stream the merged pad at ~250 Hz. Decoupled from the BLE RX callback so parsing stays fast; the
 * host sees a steady pad even between controller reports. Also watches the held-button combos:
 *   both Steam buttons ~2 s -> UF2 bootloader (hardware double-tap-reset also works any time)
 *   View + Menu ~2 s        -> swap Xbox 360 <-> SInput */
#define TICK_MS 4
#define HOLD_TICKS (2000 / TICK_MS)
static void pad_thread(void *a, void *b, void *c)
{
	int boot_ticks = 0, swap_ticks = 0;

	while (1) {
		k_msleep(TICK_MS);

		k_spinlock_key_t key = k_spin_lock(&pad_lock);
		struct pad now = pad;
		k_spin_unlock(&pad_lock, key);

		boot_ticks = pad_combo_bootloader(&now) ? boot_ticks + 1 : 0;
		if (boot_ticks > HOLD_TICKS) {
			nrf_power_gpregret_set(NRF_POWER, 0, 0x57);
			sys_reboot(SYS_REBOOT_COLD);
		}

		/* Fires once per hold: the count runs on past HOLD_TICKS until the buttons are let go. */
		swap_ticks = pad_combo_swap(&now) ? MIN(swap_ticks + 1, HOLD_TICKS + 1) : 0;
		if (swap_ticks == HOLD_TICKS) {
			uint8_t m = usb_pad_mode() == MODE_XBOX ? MODE_SINPUT : MODE_XBOX;

			usb_pad_set_mode(m);
			led_show(m);
			LOG_INF("USB mode -> %s", m == MODE_SINPUT ? "SInput" : "Xbox 360");
			if (nvs_ok) {
				nvs_write(&nvs, NVS_ID_MODE, &m, sizeof(m));
			}
		}

		pad_mask_combo(&now);
		usb_pad_send(&now);
	}
}
/* Started by main() once USB is up. */
K_THREAD_DEFINE(pad_tid, 2048, pad_thread, NULL, NULL, NULL, 6, 0, K_TICKS_FOREVER);

/* Once per second, log each connected controller's report rate (instead of per-report logging). */
static void stats_thread(void *a, void *b, void *c)
{
	while (1) {
		k_msleep(1000);
		for (int i = 0; i < ARRAY_SIZE(ctrls); i++) {
			if (ctrls[i].conn) {
				struct bt_conn_info info;
				/* info.le.interval is in 1.25 ms units for a standard connection. An
				 * LLPM 2 ms interval should read back distinct from a 7.5 ms (=6) or
				 * other standard fallback — comparing the two controllers tells us if
				 * one lost LLPM when the second joined. */
				uint16_t itv = 0, lat = 0;
				if (bt_conn_get_info(ctrls[i].conn, &info) == 0) {
					itv = info.le.interval;
					lat = info.le.latency;
				}
				const struct half *h = half_for(&ctrls[i]);
				LOG_INF("%c: %u rep/s  int=%u lat=%u  btn %04x  grip %u%s", ctrls[i].role,
					ctrls[i].rx, itv, lat, ctrls[i].last_buttons, h ? h->grip : 0,
					h && h->grip_down ? " DOWN" : "");
				ctrls[i].rx = 0;
			}
		}
	}
}
K_THREAD_DEFINE(stats_tid, 1024, stats_thread, NULL, NULL, NULL, 7, 0, 2500);

int main(void)
{
	/* bt_enable() brings up MPSL + clock control FIRST. On nRF52840 the USB peripheral needs the
	 * 48 MHz HFCLK; with CONFIG_CLOCK_CONTROL_MPSL that clock is only available once MPSL is
	 * running. Calling usb_enable() before bt_enable() leaves USB without a clock. Hence BT first. */
	int err = bt_enable(NULL);
	if (err) { return 0; }

	gpio_pin_configure_dt(&led, GPIO_OUTPUT_INACTIVE);
	enum usb_mode mode = mode_load();
	led_show(mode);
	err = usb_pad_start(mode);   /* now that HFCLK is available */
	if (err) {
		LOG_ERR("USB start %d", err);
	}
	k_thread_start(pad_tid);
	k_sleep(K_SECONDS(1));      /* let the host enumerate /dev/ttyACM */
	LOG_INF("Frame central up");
	enable_llpm_mode();
	scan_init();
	bt_scan_start(BT_SCAN_TYPE_SCAN_ACTIVE);
	return 0;
}
