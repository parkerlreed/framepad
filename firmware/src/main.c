/*
 * Copyright (c) 2026 Parker Reed
 * SPDX-License-Identifier: Apache-2.0
 *
 * framepad — host both Steam Frame controllers on a nice!nano (nRF52840) and present them to USB
 * as a single Xbox 360 wired controller (XInput), plus a CDC console.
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
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/logging/log.h>
#include <bluetooth/scan.h>
#include <bluetooth/gatt_dm.h>
#include <bluetooth/hci_vs_sdc.h>
#include <zephyr/usb/usb_device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/sys/byteorder.h>
#include <hal/nrf_power.h>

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

/* ---- combined pad state ----
 * Both controllers merge into ONE Xbox-360 pad (mapping mirrors frame_xpad.py): left controller
 * drives the left stick / D-pad / LT / LB / L3 / View, right controller the right stick / A-B-X-Y /
 * RT / RB / R3 / Menu; Steam is a shared Guide. Each controller's last input half is kept separately
 * so a drop on one doesn't clear the other; the sender thread rebuilds the report from both. */
struct half {
	int16_t sx, sy;   /* raw stick (XInput: right = +X, up = +Y) */
	uint8_t trig;     /* analog trigger 0..255 */
	uint8_t b0, b1;   /* raw 0x14 button bytes */
	bool present;
};
static struct half half_l, half_r;

/* ---- XInput (Xbox 360 wired controller) USB vendor class ----
 * Interface 0 of a real wired pad: vendor class FF / sub 0x5D / proto 0x01, with the Microsoft
 * class-specific descriptor (type 0x21) and an interrupt IN (20-byte reports) + interrupt OUT
 * (rumble). Linux xpad / Steam Input bind on this interface + VID:PID 045E:028E regardless of the
 * CDC console interfaces also present. Descriptor bytes per partsnotincluded.com and the real pad. */
#define XI_IN_EP_ADDR  0x81
#define XI_OUT_EP_ADDR 0x02

struct xinput_desc {
	struct usb_if_descriptor if0;
	uint8_t if0_class[17];
	struct usb_ep_descriptor in_ep;
	struct usb_ep_descriptor out_ep;
} __packed;

USBD_CLASS_DESCR_DEFINE(primary, 0) struct xinput_desc xinput_cfg = {
	.if0 = {
		.bLength = sizeof(struct usb_if_descriptor),
		.bDescriptorType = USB_DESC_INTERFACE,
		.bInterfaceNumber = 0,
		.bAlternateSetting = 0,
		.bNumEndpoints = 2,
		.bInterfaceClass = 0xFF,
		.bInterfaceSubClass = 0x5D,
		.bInterfaceProtocol = 0x01,
		.iInterface = 0,
	},
	.if0_class = { 0x11, 0x21, 0x00, 0x01, 0x01, 0x25, 0x81, 0x14, 0x00,
		       0x00, 0x00, 0x00, 0x13, 0x02, 0x08, 0x00, 0x00 },
	.in_ep = {
		.bLength = sizeof(struct usb_ep_descriptor),
		.bDescriptorType = USB_DESC_ENDPOINT,
		.bEndpointAddress = XI_IN_EP_ADDR,
		.bmAttributes = USB_DC_EP_INTERRUPT,
		.wMaxPacketSize = sys_cpu_to_le16(32),
		.bInterval = 4,
	},
	.out_ep = {
		.bLength = sizeof(struct usb_ep_descriptor),
		.bDescriptorType = USB_DESC_ENDPOINT,
		.bEndpointAddress = XI_OUT_EP_ADDR,
		.bmAttributes = USB_DC_EP_INTERRUPT,
		.wMaxPacketSize = sys_cpu_to_le16(32),
		.bInterval = 8,
	},
};

static void xi_out_cb(uint8_t ep, enum usb_dc_ep_cb_status_code s)
{
	uint8_t buf[32];
	uint32_t n = 0;
	usb_read(ep, NULL, 0, &n);   /* drain rumble/LED packets; not acted on */
	if (n) {
		usb_read(ep, buf, MIN(n, sizeof(buf)), NULL);
	}
}
static void xi_in_cb(uint8_t ep, enum usb_dc_ep_cb_status_code s) { ARG_UNUSED(ep); }

static struct usb_ep_cfg_data xi_ep[] = {
	{ .ep_cb = xi_in_cb,  .ep_addr = XI_IN_EP_ADDR },
	{ .ep_cb = xi_out_cb, .ep_addr = XI_OUT_EP_ADDR },
};

static void xi_if_config(struct usb_desc_header *head, uint8_t bInterfaceNumber)
{
	ARG_UNUSED(head);
	xinput_cfg.if0.bInterfaceNumber = bInterfaceNumber;
}

USBD_DEFINE_CFG_DATA(xinput_config) = {
	.usb_device_description = NULL,
	.interface_config = xi_if_config,
	.interface_descriptor = &xinput_cfg.if0,
	.cb_usb_status = NULL,
	.interface = {
		.class_handler = NULL,
		.custom_handler = NULL,
		.vendor_handler = NULL,
	},
	.num_endpoints = ARRAY_SIZE(xi_ep),
	.endpoint = xi_ep,
};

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
static inline int32_t i24(const uint8_t *p)
{
	int32_t v = p[0] | p[1] << 8 | p[2] << 16;
	return (v & 0x800000) ? v - 0x1000000 : v;
}

static inline int16_t s16(const uint8_t *p, int o)
{
	uint16_t v = p[o] | (p[o + 1] << 8);
	return (int16_t)v;
}

static void on_input(struct ctrl *c, const uint8_t *p) /* 0x14, 8 bytes */
{
	/* Keep latest buttons (logged by the stats thread); IMU count is the rate metric. Per-report
	 * logging floods USB-CDC and stalls the BLE RX callback. */
	c->last_buttons = p[0] | (p[1] << 8);

	struct half *h = (c->role == 'L') ? &half_l : (c->role == 'R') ? &half_r : NULL;
	if (!h) {
		return;
	}
	h->b0 = p[0];
	h->b1 = p[1];
	h->sx = s16(p, 2);
	h->sy = s16(p, 4);   /* raw; XInput Y is positive-up */
	h->trig = p[7];
	h->present = true;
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
		if (c->role == 'L') {
			half_l.present = false;
		} else if (c->role == 'R') {
			half_r.present = false;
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
	pending_role = role;   /* consumed in connected() */
	LOG_INF("match %s role %c", bt_addr_le_str(dev->recv_info->addr), role);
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

/* Build the 20-byte Xbox-360 wired input report from both controller halves.
 * byte0=0x00 type, byte1=0x14 len, byte2/3 = button bitfields, 4=LT, 5=RT, 6..13 = LX/LY/RX/RY
 * (int16 LE), 14..19 reserved. Bitfields per partsnotincluded.com. */
static void build_xinput_report(uint8_t *r)
{
	memset(r, 0, 20);
	r[1] = 0x14;
	uint8_t b1 = 0, b2 = 0;

	if (half_l.present) {
		uint8_t b0 = half_l.b0;
		if (b0 & 0x08) b1 |= 0x01;   /* D-pad up */
		if (b0 & 0x01) b1 |= 0x02;   /* D-pad down */
		if (b0 & 0x04) b1 |= 0x04;   /* D-pad left */
		if (b0 & 0x02) b1 |= 0x08;   /* D-pad right */
		if (half_l.b1 & 0x02) b1 |= 0x20;   /* Back (View) */
		if (b0 & 0x40) b1 |= 0x40;   /* L3 */
		if (b0 & 0x20) b2 |= 0x01;   /* LB */
		if (half_l.b1 & 0x01) b2 |= 0x04;   /* Guide (Steam) */
		r[4] = half_l.trig;
		sys_put_le16((uint16_t)half_l.sx, &r[6]);
		sys_put_le16((uint16_t)half_l.sy, &r[8]);
	}
	if (half_r.present) {
		uint8_t b0 = half_r.b0;
		if (half_r.b1 & 0x02) b1 |= 0x10;   /* Start (Menu) */
		if (b0 & 0x40) b1 |= 0x80;   /* R3 */
		if (b0 & 0x20) b2 |= 0x02;   /* RB */
		if (half_r.b1 & 0x01) b2 |= 0x04;   /* Guide (Steam) */
		if (b0 & 0x01) b2 |= 0x10;   /* A */
		if (b0 & 0x02) b2 |= 0x20;   /* B */
		if (b0 & 0x04) b2 |= 0x40;   /* X */
		if (b0 & 0x08) b2 |= 0x80;   /* Y */
		r[5] = half_r.trig;
		sys_put_le16((uint16_t)half_r.sx, &r[10]);
		sys_put_le16((uint16_t)half_r.sy, &r[12]);
	}
	r[2] = b1;
	r[3] = b2;
}

/* Stream the merged pad at ~250 Hz over the XInput interrupt IN endpoint. Decoupled from the BLE RX
 * callback so parsing stays fast; the host sees a steady pad even between controller reports.
 * Reflash with no host tool: hold BOTH controllers' Steam buttons ~2 s to reboot to the UF2
 * bootloader (hardware double-tap-reset also works any time). */
static void xinput_thread(void *a, void *b, void *c)
{
	uint8_t r[20];
	int both_guide_ticks = 0;
	while (1) {
		k_msleep(4);

		bool lg = half_l.present && (half_l.b1 & 0x01);
		bool rg = half_r.present && (half_r.b1 & 0x01);
		if (lg && rg) {
			if (++both_guide_ticks > 500) {   /* ~2 s */
				nrf_power_gpregret_set(NRF_POWER, 0, 0x57);
				sys_reboot(SYS_REBOOT_COLD);
			}
		} else {
			both_guide_ticks = 0;
		}

		build_xinput_report(r);
		usb_write(xi_ep[0].ep_addr, r, sizeof(r), NULL);   /* -EAGAIN until configured: ignored */
	}
}
K_THREAD_DEFINE(xinput_tid, 1024, xinput_thread, NULL, NULL, NULL, 6, 0, 3000);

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
				LOG_INF("%c: %u rep/s  int=%u lat=%u  btn %04x", ctrls[i].role,
					ctrls[i].rx, itv, lat, ctrls[i].last_buttons);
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

	/* The XInput vendor class and the CDC console both register at compile time (USBD_DEFINE_CFG_DATA
	 * + the cdc-acm-console snippet); usb_enable composes them. The device enumerates as an Xbox-360
	 * pad (045E:028E) plus a serial port. */
	usb_enable(NULL);           /* now that HFCLK is available */
	k_sleep(K_SECONDS(1));      /* let the host enumerate /dev/ttyACM */
	LOG_INF("Frame central up");
	enable_llpm_mode();
	scan_init();
	bt_scan_start(BT_SCAN_TYPE_SCAN_ACTIVE);
	return 0;
}
