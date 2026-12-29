/* SPDX-License-Identifier: Apache-2.0 */
#pragma once
#include "pad_reports.h"

enum usb_mode { MODE_XBOX = 0, MODE_SINPUT = 1, MODE_COUNT };

int usb_pad_start(enum usb_mode mode);      /* call after bt_enable(): USB needs its HFCLK */
enum usb_mode usb_pad_mode(void);
void usb_pad_set_mode(enum usb_mode mode);  /* re-enumerates; blocks ~0.5 s; BLE is untouched */
void usb_pad_send(const struct pad *pad);   /* call periodically from one thread */
