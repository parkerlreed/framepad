/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * One USB gamepad function with two identities, swappable at runtime:
 *   MODE_XBOX    045E:028E  Xbox 360 wired pad (XInput). A single interface, like a real pad's first.
 *   MODE_SINPUT  2E8A:10C6  SInput HID gamepad (grips = paddles) + the CDC console.
 *
 * Both use the same interrupt IN/OUT endpoint pair, so the endpoint setup never changes; only the
 * descriptors the host reads do. Those are answered from the custom request handler, which Zephyr's
 * legacy USB stack calls before its own chapter 9 code. A swap drops the D+ pull-up (the host sees
 * an unplug), flips the mode, and raises it again. The USB stack and BLE both stay up, which matters
 * because the controllers can't re-pair by themselves.
 */
#include "usb_pad.h"
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/drivers/hwinfo.h>
#include <zephyr/usb/usb_device.h>
#include <zephyr/logging/log.h>
#include <hal/nrf_usbd.h>
#include <usb_descriptor.h>   /* zephyr/subsys/usb/device */

LOG_MODULE_REGISTER(usb_pad, LOG_LEVEL_INF);

#define DESC_HID        0x21
#define DESC_HID_REPORT 0x22

static atomic_t cur_mode = ATOMIC_INIT(MODE_XBOX);
static atomic_t configured;
static atomic_t features_wanted;

/* ---- what the stack itself sees: one interface with two endpoints ---- */
struct pad_desc {
	struct usb_if_descriptor ifd;
	struct usb_ep_descriptor in;
	struct usb_ep_descriptor out;
} __packed;

/* Instance '-' sorts before the CDC class's '0', so the pad is always interface 0. */
USBD_CLASS_DESCR_DEFINE(primary, -) struct pad_desc pad_desc = {
	.ifd = {
		.bLength = sizeof(struct usb_if_descriptor),
		.bDescriptorType = USB_DESC_INTERFACE,
		.bNumEndpoints = 2,
		.bInterfaceClass = 0xFF,
	},
	.in = {
		.bLength = sizeof(struct usb_ep_descriptor),
		.bDescriptorType = USB_DESC_ENDPOINT,
		.bEndpointAddress = 0x81,
		.bmAttributes = USB_DC_EP_INTERRUPT,
		.wMaxPacketSize = sys_cpu_to_le16(64),
		.bInterval = 4,
	},
	.out = {
		.bLength = sizeof(struct usb_ep_descriptor),
		.bDescriptorType = USB_DESC_ENDPOINT,
		.bEndpointAddress = 0x01,
		.bmAttributes = USB_DC_EP_INTERRUPT,
		.wMaxPacketSize = sys_cpu_to_le16(64),
		.bInterval = 8,
	},
};

/* Extra strings for SInput mode; the stack converts them to UTF-16 along with its own. */
#define STR_DESC(name, text)                                                                       \
	USBD_STRING_DESCR_USER_DEFINE(primary) struct {                                            \
		uint8_t bLength;                                                                   \
		uint8_t bDescriptorType;                                                           \
		uint8_t bString[USB_BSTRING_LENGTH(text)];                                         \
	} __packed name = {                                                                        \
		.bLength = USB_STRING_DESCRIPTOR_LENGTH(text),                                     \
		.bDescriptorType = USB_DESC_STRING,                                                \
		.bString = text,                                                                   \
	}
STR_DESC(str_mfr, "framepad");
STR_DESC(str_prod, "Steam Frame Controllers (SInput)");

/* ---- what the host sees ---- (RAM: EasyDMA can't read flash) */
static struct usb_device_descriptor dev_desc[MODE_COUNT];
static uint8_t cfg_desc[MODE_COUNT][192];
static uint16_t cfg_len[MODE_COUNT];

static uint8_t xbox_class_desc[17] = {
	0x11, 0x21, 0x00, 0x01, 0x01, 0x25, 0x81 /* IN ep */, 0x14, 0x00,
	0x00, 0x00, 0x00, 0x13, 0x01 /* OUT ep */, 0x08, 0x00, 0x00,
};

/* Same layout as SInput's reference descriptor: 64-byte input 1, 64-byte input 2, 48-byte output 3. */
static uint8_t hid_report_desc[] = {
	0x05, 0x01, 0x09, 0x05, 0xA1, 0x01,             /* Generic Desktop / Gamepad / Application */
	0x85, SINPUT_RID_INPUT,
	0x06, 0x00, 0xFF, 0x09, 0x01,                   /* plug status, charge */
	0x15, 0x00, 0x26, 0xFF, 0x00, 0x75, 0x08, 0x95, 0x02, 0x81, 0x02,
	0x05, 0x09, 0x19, 0x01, 0x29, 0x20,             /* 32 buttons */
	0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x20, 0x81, 0x02,
	0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x09, 0x32, /* LX LY RX RY LT RT */
	0x09, 0x35, 0x09, 0x33, 0x09, 0x34,
	0x16, 0x00, 0x80, 0x26, 0xFF, 0x7F, 0x75, 0x10, 0x95, 0x06, 0x81, 0x02,
	0x06, 0x00, 0xFF, 0x09, 0x20,                   /* IMU + touchpads + reserved (always 0) */
	0x15, 0x00, 0x26, 0xFF, 0x00, 0x75, 0x08, 0x95, 0x2D, 0x81, 0x02,
	0x85, SINPUT_RID_CMD_REPLY, 0x09, 0x23, 0x95, 0x3F, 0x81, 0x02,
	0x85, SINPUT_RID_CMD, 0x09, 0x24, 0x95, 0x2F, 0x91, 0x02,
	0xC0,
};

static uint8_t hid_desc[9] = {
	9, DESC_HID, 0x11, 0x01, 0x00, 0x01, DESC_HID_REPORT,
	sizeof(hid_report_desc) & 0xFF, sizeof(hid_report_desc) >> 8,
};

static uint8_t mac[6];

static uint16_t put(uint8_t *buf, uint16_t at, const void *src, size_t n)
{
	memcpy(&buf[at], src, n);
	return at + n;
}

/* Build both descriptor sets from the stack's own (already fixed-up) one. */
static int build_descriptors(void)
{
	const uint8_t *base = usb_get_device_descriptor();
	const struct usb_cfg_descriptor *base_cfg;
	const uint8_t *cdc;
	size_t cdc_len;

	if (!base) {
		return -EIO;
	}
	base_cfg = (const void *)(base + sizeof(struct usb_device_descriptor));
	if ((const uint8_t *)&pad_desc != (const uint8_t *)(base_cfg + 1)) {
		LOG_ERR("pad is not interface 0");
		return -EINVAL;
	}
	cdc = (const uint8_t *)(&pad_desc + 1);
	cdc_len = (const uint8_t *)base_cfg + sys_le16_to_cpu(base_cfg->wTotalLength) - cdc;

	for (int m = 0; m < MODE_COUNT; m++) {
		bool xbox = m == MODE_XBOX;
		struct usb_cfg_descriptor cfg = *base_cfg;
		struct usb_if_descriptor ifd = pad_desc.ifd;
		struct usb_ep_descriptor in = pad_desc.in, out = pad_desc.out;
		uint8_t *buf = cfg_desc[m];
		uint16_t at = sizeof(cfg);

		memcpy(&dev_desc[m], base, sizeof(dev_desc[m]));
		dev_desc[m].idVendor = sys_cpu_to_le16(xbox ? 0x045E : 0x2E8A);
		dev_desc[m].idProduct = sys_cpu_to_le16(xbox ? 0x028E : 0x10C6);
		dev_desc[m].bcdDevice = sys_cpu_to_le16(xbox ? 0x0114 : 0x0210);
		if (xbox) {
			dev_desc[m].bDeviceClass = 0xFF;
			dev_desc[m].bDeviceSubClass = 0xFF;
			dev_desc[m].bDeviceProtocol = 0xFF;
			ifd.bInterfaceSubClass = 0x5D;
			ifd.bInterfaceProtocol = 0x01;
			in.wMaxPacketSize = out.wMaxPacketSize = sys_cpu_to_le16(32);
		} else {
			dev_desc[m].iManufacturer = usb_get_str_descriptor_idx(&str_mfr);
			dev_desc[m].iProduct = usb_get_str_descriptor_idx(&str_prod);
			ifd.bInterfaceClass = USB_BCC_HID;
		}

		if (sizeof(cfg) + sizeof(pad_desc) + sizeof(xbox_class_desc) + cdc_len >
		    sizeof(cfg_desc[m])) {
			return -ENOMEM;
		}
		at = put(buf, at, &ifd, sizeof(ifd));
		if (xbox) {
			xbox_class_desc[6] = in.bEndpointAddress;
			xbox_class_desc[13] = out.bEndpointAddress;
			at = put(buf, at, xbox_class_desc, sizeof(xbox_class_desc));
		} else {
			at = put(buf, at, hid_desc, sizeof(hid_desc));
		}
		at = put(buf, at, &in, sizeof(in));
		at = put(buf, at, &out, sizeof(out));
		if (xbox) {
			cfg.bNumInterfaces = 1;
		} else {
			at = put(buf, at, cdc, cdc_len);
		}
		cfg.wTotalLength = sys_cpu_to_le16(at);
		memcpy(buf, &cfg, sizeof(cfg));
		cfg_len[m] = at;
	}
	return 0;
}

/* ---- requests ---- */
static int custom_handler(struct usb_setup_packet *s, int32_t *len, uint8_t **data)
{
	int m = atomic_get(&cur_mode);
	uint8_t type = USB_GET_DESCRIPTOR_TYPE(s->wValue);

	if (!usb_reqtype_is_to_host(s) || s->bRequest != USB_SREQ_GET_DESCRIPTOR) {
		return -EINVAL;   /* not ours: the stack handles it */
	}
	if (s->RequestType.recipient == USB_REQTYPE_RECIPIENT_DEVICE &&
	    USB_GET_DESCRIPTOR_INDEX(s->wValue) == 0) {
		if (type == USB_DESC_DEVICE) {
			*data = (uint8_t *)&dev_desc[m];
			*len = sizeof(dev_desc[m]);
			return 0;
		}
		if (type == USB_DESC_CONFIGURATION) {
			*data = cfg_desc[m];
			*len = cfg_len[m];
			return 0;
		}
	}
	if (s->RequestType.recipient == USB_REQTYPE_RECIPIENT_INTERFACE && m == MODE_SINPUT) {
		if (type == DESC_HID_REPORT) {
			*data = hid_report_desc;
			*len = sizeof(hid_report_desc);
			return 0;
		}
		if (type == DESC_HID) {
			*data = hid_desc;
			*len = sizeof(hid_desc);
			return 0;
		}
	}
	return -EINVAL;
}

static void handle_command(const uint8_t *buf, uint32_t n)
{
	if (atomic_get(&cur_mode) == MODE_SINPUT && n >= 2 && buf[0] == SINPUT_RID_CMD &&
	    buf[1] == SINPUT_CMD_FEATURES) {
		atomic_set(&features_wanted, 1);
	}
	/* Everything else (Xbox rumble/LED, SInput haptics) is accepted and ignored. */
}

static int class_handler(struct usb_setup_packet *s, int32_t *len, uint8_t **data)
{
	static uint8_t reply[SINPUT_REPORT_LEN];

	if (atomic_get(&cur_mode) != MODE_SINPUT) {
		return -ENOTSUP;
	}
	if (usb_reqtype_is_to_host(s)) {
		if (s->bRequest == 0x01) {   /* GET_REPORT */
			switch (s->wValue & 0xFF) {
			case SINPUT_RID_INPUT: {
				static const struct pad idle;

				build_sinput(&idle, reply);
				break;
			}
			case SINPUT_RID_CMD_REPLY:
				build_sinput_features(mac, reply);
				break;
			default:
				return -ENOTSUP;
			}
			*data = reply;
			*len = sizeof(reply);
			return 0;
		}
		return -ENOTSUP;
	}
	switch (s->bRequest) {
	case 0x09:   /* SET_REPORT */
		handle_command(*data, *len);
		return 0;
	case 0x0A:   /* SET_IDLE */
		return 0;
	default:
		return -ENOTSUP;
	}
}

static void out_cb(uint8_t ep, enum usb_dc_ep_cb_status_code status)
{
	uint8_t buf[64];
	uint32_t n = 0;

	ARG_UNUSED(status);
	if (usb_read(ep, buf, sizeof(buf), &n) == 0) {
		handle_command(buf, n);
	}
}
static void in_cb(uint8_t ep, enum usb_dc_ep_cb_status_code status)
{
	ARG_UNUSED(ep);
	ARG_UNUSED(status);
}

static void status_cb(struct usb_cfg_data *cfg, enum usb_dc_status_code status,
		      const uint8_t *param)
{
	ARG_UNUSED(cfg);
	switch (status) {
	case USB_DC_CONFIGURED:
		atomic_set(&configured, param && *param);
		break;
	case USB_DC_RESET:
	case USB_DC_DISCONNECTED:
		atomic_set(&configured, 0);
		atomic_set(&features_wanted, 0);
		break;
	default:
		break;
	}
}

static void if_config(struct usb_desc_header *head, uint8_t num)
{
	ARG_UNUSED(head);
	pad_desc.ifd.bInterfaceNumber = num;
}

static struct usb_ep_cfg_data pad_ep[] = {
	{ .ep_cb = in_cb, .ep_addr = 0x81 },
	{ .ep_cb = out_cb, .ep_addr = 0x01 },
};

USBD_DEFINE_CFG_DATA(pad_config) = {
	.interface_config = if_config,
	.interface_descriptor = &pad_desc.ifd,
	.cb_usb_status = status_cb,
	.interface = {
		.class_handler = class_handler,
		.custom_handler = custom_handler,
	},
	.num_endpoints = ARRAY_SIZE(pad_ep),
	.endpoint = pad_ep,
};

/* ---- API ---- */
enum usb_mode usb_pad_mode(void) { return atomic_get(&cur_mode); }

int usb_pad_start(enum usb_mode mode)
{
	uint8_t id[8] = { 0 };
	int err;

	hwinfo_get_device_id(id, sizeof(id));
	memcpy(mac, id, sizeof(mac));
	mac[0] = (mac[0] & 0xFC) | 0x02;   /* locally administered, unicast */
	atomic_set(&cur_mode, mode);
	err = build_descriptors();
	return err ? err : usb_enable(NULL);
}

void usb_pad_set_mode(enum usb_mode mode)
{
	nrf_usbd_pullup_disable(NRF_USBD);
	atomic_set(&configured, 0);
	k_msleep(500);   /* long enough for the host to tear the old device down */
	atomic_set(&features_wanted, 0);
	atomic_set(&cur_mode, mode);
	nrf_usbd_lowpower_disable(NRF_USBD);   /* in case the bus was suspended */
	nrf_usbd_pullup_enable(NRF_USBD);
}

void usb_pad_send(const struct pad *pad)
{
	/* DMA reads the buffer after the call returns, so alternate between two. */
	static uint8_t bufs[2][SINPUT_REPORT_LEN];
	static uint8_t next;
	uint8_t *r = bufs[next];
	bool features = false;
	uint32_t len;

	if (!atomic_get(&configured)) {
		return;
	}
	if (atomic_get(&cur_mode) == MODE_XBOX) {
		build_xinput(pad, r);
		len = XINPUT_REPORT_LEN;
	} else {
		/* The host gives up on the features reply after ~100 ms: it goes ahead of input. */
		features = atomic_cas(&features_wanted, 1, 0);
		if (features) {
			build_sinput_features(mac, r);
		} else {
			build_sinput(pad, r);
		}
		len = SINPUT_REPORT_LEN;
	}
	/* Not usb_write(): that retries and logs whenever the host hasn't polled yet. */
	if (usb_dc_ep_write(pad_ep[0].ep_addr, r, len, NULL) == 0) {
		next ^= 1;
	} else if (features) {
		atomic_set(&features_wanted, 1);   /* endpoint busy: retry next tick */
	}
}
