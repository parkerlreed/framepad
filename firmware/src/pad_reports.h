/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Pure pad logic: controller halves -> USB report bytes. No Zephyr dependencies, so it can also be
 * built and tested on a PC.
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

/* Raw 0x14 button bits (docs/PROTOCOL.md). */
#define FB0_BUMPER 0x20
#define FB0_STICK  0x40
#define FB1_STEAM  0x01
#define FB1_MENU   0x02   /* Menu on the right controller, View on the left */

/* The grip is an analog 0..255 squeeze. Two thresholds so it can't chatter around one value. */
#define GRIP_PRESS   128
#define GRIP_RELEASE 90

struct half {
	int16_t sx, sy;   /* raw stick: right = +X, up = +Y */
	uint8_t trig;     /* 0..255 */
	uint8_t grip;     /* 0..255 */
	uint8_t b0, b1;   /* raw button bytes */
	bool grip_down;   /* grip as a button, after hysteresis */
	bool present;
};

struct pad {
	struct half l, r;
};

static inline void half_parse(struct half *h, const uint8_t p[8])
{
	h->b0 = p[0];
	h->b1 = p[1];
	h->sx = (int16_t)(p[2] | (p[3] << 8));
	h->sy = (int16_t)(p[4] | (p[5] << 8));
	h->grip = p[6];
	h->trig = p[7];
	h->grip_down = h->grip >= (h->grip_down ? GRIP_RELEASE : GRIP_PRESS);
	h->present = true;
}

static inline void half_clear(struct half *h) { memset(h, 0, sizeof(*h)); }

static inline void put16(uint8_t *p, int16_t v)
{
	p[0] = (uint8_t)((uint16_t)v & 0xFF);
	p[1] = (uint8_t)((uint16_t)v >> 8);
}

/* ---- combos ---- */
static inline bool pad_combo_bootloader(const struct pad *p)
{
	return p->l.present && p->r.present && (p->l.b1 & FB1_STEAM) && (p->r.b1 & FB1_STEAM);
}
static inline bool pad_combo_swap(const struct pad *p)
{
	return p->l.present && p->r.present && (p->l.b1 & FB1_MENU) && (p->r.b1 & FB1_MENU);
}

/* While View+Menu are held together it's (probably) the swap combo: keep both from the game. */
static inline void pad_mask_combo(struct pad *p)
{
	if (pad_combo_swap(p)) {
		p->l.b1 &= ~FB1_MENU;
		p->r.b1 &= ~FB1_MENU;
	}
}

/* ---- Xbox 360 wired input report ---- */
#define XINPUT_REPORT_LEN 20
static inline void build_xinput(const struct pad *p, uint8_t r[XINPUT_REPORT_LEN])
{
	const struct half *l = &p->l, *rt = &p->r;   /* absent halves are all zero */
	uint8_t b1 = 0, b2 = 0;

	memset(r, 0, XINPUT_REPORT_LEN);
	r[1] = XINPUT_REPORT_LEN;
	if (l->b0 & 0x08) b1 |= 0x01;            /* D-pad up */
	if (l->b0 & 0x01) b1 |= 0x02;            /* D-pad down */
	if (l->b0 & 0x04) b1 |= 0x04;            /* D-pad left */
	if (l->b0 & 0x02) b1 |= 0x08;            /* D-pad right */
	if (rt->b1 & FB1_MENU) b1 |= 0x10;       /* Start */
	if (l->b1 & FB1_MENU) b1 |= 0x20;        /* Back */
	if (l->b0 & FB0_STICK) b1 |= 0x40;       /* L3 */
	if (rt->b0 & FB0_STICK) b1 |= 0x80;      /* R3 */
	if (l->b0 & FB0_BUMPER) b2 |= 0x01;      /* LB */
	if (rt->b0 & FB0_BUMPER) b2 |= 0x02;     /* RB */
	if ((l->b1 | rt->b1) & FB1_STEAM) b2 |= 0x04;   /* Guide */
	b2 |= (uint8_t)((rt->b0 & 0x0F) << 4);   /* A B X Y */
	r[2] = b1;
	r[3] = b2;
	r[4] = l->trig;
	r[5] = rt->trig;
	put16(&r[6], l->sx);
	put16(&r[8], l->sy);
	put16(&r[10], rt->sx);
	put16(&r[12], rt->sy);
}

/* ---- SInput (https://docs.handheldlegend.com/s/sinput) ---- */
#define SINPUT_REPORT_LEN      64
#define SINPUT_CMD_LEN         48
#define SINPUT_RID_INPUT       0x01
#define SINPUT_RID_CMD_REPLY   0x02
#define SINPUT_RID_CMD         0x03
#define SINPUT_CMD_FEATURES    0x02

/* Button bytes 3..6 of the input report. */
#define SI0_DPAD_UP    0x10
#define SI0_DPAD_DOWN  0x20
#define SI0_DPAD_LEFT  0x40
#define SI0_DPAD_RIGHT 0x80
#define SI1_L3         0x01
#define SI1_R3         0x02
#define SI1_LB         0x04
#define SI1_RB         0x08
#define SI1_PADDLE_L   0x40
#define SI1_PADDLE_R   0x80
#define SI2_START      0x01
#define SI2_BACK       0x02
#define SI2_GUIDE      0x04

static inline int16_t neg16(int16_t v) { return v == INT16_MIN ? INT16_MAX : (int16_t)-v; }
static inline int16_t trig16(uint8_t t) { return (int16_t)((int32_t)t * 257 - 32768); }

static inline void build_sinput(const struct pad *p, uint8_t r[SINPUT_REPORT_LEN])
{
	const struct half *l = &p->l, *rt = &p->r;
	uint8_t b0 = rt->b0 & 0x0F;   /* A B X Y = south east west north, same bit order */
	uint8_t b1 = 0, b2 = 0;

	memset(r, 0, SINPUT_REPORT_LEN);
	r[0] = SINPUT_RID_INPUT;
	r[1] = 1;   /* plug status: no battery (controller battery level isn't decoded) */
	if (l->b0 & 0x08) b0 |= SI0_DPAD_UP;
	if (l->b0 & 0x01) b0 |= SI0_DPAD_DOWN;
	if (l->b0 & 0x04) b0 |= SI0_DPAD_LEFT;
	if (l->b0 & 0x02) b0 |= SI0_DPAD_RIGHT;
	if (l->b0 & FB0_STICK) b1 |= SI1_L3;
	if (rt->b0 & FB0_STICK) b1 |= SI1_R3;
	if (l->b0 & FB0_BUMPER) b1 |= SI1_LB;
	if (rt->b0 & FB0_BUMPER) b1 |= SI1_RB;
	if (l->grip_down) b1 |= SI1_PADDLE_L;
	if (rt->grip_down) b1 |= SI1_PADDLE_R;
	if (rt->b1 & FB1_MENU) b2 |= SI2_START;
	if (l->b1 & FB1_MENU) b2 |= SI2_BACK;
	if ((l->b1 | rt->b1) & FB1_STEAM) b2 |= SI2_GUIDE;
	r[3] = b0;
	r[4] = b1;
	r[5] = b2;
	put16(&r[7], l->sx);
	put16(&r[9], neg16(l->sy));    /* SInput Y is positive-down */
	put16(&r[11], rt->sx);
	put16(&r[13], neg16(rt->sy));
	put16(&r[15], trig16(l->trig));
	put16(&r[17], trig16(rt->trig));
}

/* Reply to the host's FEATURES command: which controls exist. */
static inline void build_sinput_features(const uint8_t mac[6], uint8_t r[SINPUT_REPORT_LEN])
{
	memset(r, 0, SINPUT_REPORT_LEN);
	r[0] = SINPUT_RID_CMD_REPLY;
	r[1] = SINPUT_CMD_FEATURES;
	put16(&r[2], 1);        /* protocol version */
	r[4] = 0xF0;            /* both sticks + both analog triggers; no rumble, LEDs or IMU */
	r[6] = 3;               /* SDL_GAMEPAD_TYPE_XBOXONE: Xbox glyphs */
	r[7] = 1 << 5;          /* face style ABXY */
	put16(&r[8], 4000);     /* polling interval, us */
	put16(&r[10], 8);       /* accel range, g  (unused, but SDL divides by it) */
	put16(&r[12], 2000);    /* gyro range, dps (same) */
	r[14] = 0xFF;           /* A B X Y + D-pad */
	r[15] = SI1_L3 | SI1_R3 | SI1_LB | SI1_RB | SI1_PADDLE_L | SI1_PADDLE_R;
	r[16] = SI2_START | SI2_BACK | SI2_GUIDE;
	memcpy(&r[20], mac, 6);
}
