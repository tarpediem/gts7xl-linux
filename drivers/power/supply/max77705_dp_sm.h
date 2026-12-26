/* SPDX-License-Identifier: GPL-2.0 */
/*
 * DisplayPort Alt Mode steps on top of the MAX77705 USB-C firmware. The firmware
 * does PD and discovery by itself; it reports each vendor message through two
 * clear-on-read interrupt registers and a reply mailbox. This header only holds
 * the order of things and the checks on the replies, so that it can be built and
 * tested on the host (u8, u32 and bool come from the includer).
 */
#ifndef __MAX77705_DP_SM_H
#define __MAX77705_DP_SM_H

#define MAX77705_DP_REPLY_LEN		16

/* GET_VDM_RESP reply ids, also the VDM command numbers */
#define MAX77705_DP_ID_SVIDS		0x02
#define MAX77705_DP_ID_MODES		0x03
#define MAX77705_DP_ID_ENTER		0x04
#define MAX77705_DP_ID_ATTENTION	0x06
#define MAX77705_DP_ID_STATUS		0x10
#define MAX77705_DP_ID_CONFIGURE	0x11

/* VDM_INT (0x05) */
#define MAX77705_DP_VDM_SVIDS		0x02
#define MAX77705_DP_VDM_MODES		0x04
#define MAX77705_DP_VDM_ENTER		0x08
/* PD_INT (0x04) */
#define MAX77705_DP_PD_STATUS		0x04
#define MAX77705_DP_PD_CONFIGURE	0x08
#define MAX77705_DP_PD_ATTENTION	0x10

#define MAX77705_DP_SVID		0xff01
#define MAX77705_DP_TIMEOUT_POLLS	10
/* lanes on and no HPD for that long: read the last Attention again */
#define MAX77705_DP_HPD_POLLS		5

/* DisplayPort status VDO */
#define MAX77705_DP_STAT_CONNECTION	0x003
#define MAX77705_DP_STAT_HPD		0x080

enum max77705_dp_phase {
	MAX77705_DP_IDLE,	/* waiting for the discovery replies */
	MAX77705_DP_ENTERING,
	MAX77705_DP_STATUS,	/* entered, waiting for something connected */
	MAX77705_DP_CONFIGURING,
	MAX77705_DP_ACTIVE,	/* the lanes carry DisplayPort */
	MAX77705_DP_GIVEN_UP,	/* until the next detach */
};

struct max77705_dp_sm {
	enum max77705_dp_phase phase;
	u8 vdm_seen;		/* interrupt bits not handled yet */
	u8 pd_seen;
	u8 polls;		/* spent waiting for an answer */
	u32 status;		/* last DisplayPort status VDO */
	bool hpd;		/* last value given to .hpd() */
};

struct max77705_dp_ops {
	int (*reply)(void *ctx, u8 id, u8 *buf);	/* MAX77705_DP_REPLY_LEN bytes */
	int (*enter)(void *ctx);
	int (*configure)(void *ctx);		/* pin assignment C */
	void (*apply)(void *ctx, bool on);	/* switch and mux to DP, or back */
	void (*hpd)(void *ctx, bool high);
};

static inline u32 max77705_dp_le32(const u8 *p)
{
	return p[0] | (u32)p[1] << 8 | (u32)p[2] << 16 | (u32)p[3] << 24;
}

/* read reply @id; true if it is an answer to that command with DisplayPort's or PD's SVID */
static inline bool max77705_dp_get(const struct max77705_dp_ops *ops, void *ctx, u8 id,
				   u32 svid, u8 *buf, u32 *cmd_type)
{
	u32 hdr;

	if (ops->reply(ctx, id, buf) || buf[0] != 0x4b || buf[1] != id)
		return false;
	hdr = max77705_dp_le32(buf + 4);
	*cmd_type = (hdr >> 6) & 3;
	return hdr >> 16 == svid && (hdr & 0x1f) == id;
}

static inline bool max77705_dp_ack(const struct max77705_dp_ops *ops, void *ctx, u8 id,
				   u32 svid, u8 *buf)
{
	u32 type;

	return max77705_dp_get(ops, ctx, id, svid, buf, &type) && type == 1;
}

/* the partner offers DisplayPort and can take four lanes (pin assignment C) */
static inline bool max77705_dp_offered(const struct max77705_dp_ops *ops, void *ctx)
{
	u8 buf[MAX77705_DP_REPLY_LEN];
	bool found = false;
	u32 vdo, pins;
	int i;

	if (!max77705_dp_ack(ops, ctx, MAX77705_DP_ID_SVIDS, 0xff00, buf))
		return false;
	for (i = 8; i + 4 <= MAX77705_DP_REPLY_LEN; i += 4) {
		vdo = max77705_dp_le32(buf + i);
		if (vdo >> 16 == MAX77705_DP_SVID || (vdo & 0xffff) == MAX77705_DP_SVID)
			found = true;
	}
	if (!found || !max77705_dp_ack(ops, ctx, MAX77705_DP_ID_MODES, MAX77705_DP_SVID, buf))
		return false;
	vdo = max77705_dp_le32(buf + 8);
	/* a plug lists the pins in the "DFP_D" field, a receptacle in the "UFP_D" one */
	pins = (vdo & 0x40) ? (vdo >> 16) & 0xff : (vdo >> 8) & 0xff;
	return (vdo & 1) && (pins & 0x04);
}

static inline void max77705_dp_sm_init(struct max77705_dp_sm *sm)
{
	*sm = (struct max77705_dp_sm){ .phase = MAX77705_DP_IDLE };
}

/* detach or driver stop: undo whatever was applied */
static inline void max77705_dp_sm_reset(struct max77705_dp_sm *sm,
					const struct max77705_dp_ops *ops, void *ctx)
{
	if (sm->hpd)
		ops->hpd(ctx, false);
	if (sm->phase == MAX77705_DP_ACTIVE)
		ops->apply(ctx, false);
	max77705_dp_sm_init(sm);
}

static inline void max77705_dp_next(struct max77705_dp_sm *sm, enum max77705_dp_phase phase)
{
	sm->phase = phase;
	sm->polls = 0;
}

/*
 * Take the newest status from an Attention or a Status Update, if one was seen.
 * The Status Update answers our own request after Enter Mode and can be read
 * after an Attention that is newer: only an Attention takes HPD back.
 */
static inline bool max77705_dp_new_status(struct max77705_dp_sm *sm,
					  const struct max77705_dp_ops *ops, void *ctx)
{
	u8 buf[MAX77705_DP_REPLY_LEN];
	bool attention = sm->pd_seen & MAX77705_DP_PD_ATTENTION;
	u32 type, hpd;

	if (!(sm->pd_seen & (MAX77705_DP_PD_ATTENTION | MAX77705_DP_PD_STATUS)))
		return false;
	/* not readable: the bits stay, for the next poll */
	if (!max77705_dp_get(ops, ctx, attention ? MAX77705_DP_ID_ATTENTION : MAX77705_DP_ID_STATUS,
			     MAX77705_DP_SVID, buf, &type))
		return false;
	sm->pd_seen &= ~(MAX77705_DP_PD_ATTENTION | MAX77705_DP_PD_STATUS);
	hpd = attention ? 0 : sm->status & MAX77705_DP_STAT_HPD;
	sm->status = max77705_dp_le32(buf + 8) | hpd;
	return true;
}

/*
 * One poll while we are the source. @vdm_int and @pd_int are the values just
 * read (reading clears them); nothing is sent before its predecessor was
 * acknowledged.
 */
static inline void max77705_dp_sm_poll(struct max77705_dp_sm *sm, u8 vdm_int, u8 pd_int,
				       const struct max77705_dp_ops *ops, void *ctx)
{
	const u8 discovery = MAX77705_DP_VDM_SVIDS | MAX77705_DP_VDM_MODES;
	u8 buf[MAX77705_DP_REPLY_LEN];
	bool high;

	sm->vdm_seen |= vdm_int;
	sm->pd_seen |= pd_int;

	switch (sm->phase) {
	case MAX77705_DP_IDLE:
		if ((sm->vdm_seen & discovery) != discovery)
			return;
		sm->vdm_seen &= ~MAX77705_DP_VDM_ENTER;
		sm->pd_seen = 0;
		if (max77705_dp_offered(ops, ctx) && !ops->enter(ctx))
			max77705_dp_next(sm, MAX77705_DP_ENTERING);
		else
			max77705_dp_next(sm, MAX77705_DP_GIVEN_UP);
		return;

	case MAX77705_DP_ENTERING:
		if (!(sm->vdm_seen & MAX77705_DP_VDM_ENTER))
			break;
		if (!max77705_dp_ack(ops, ctx, MAX77705_DP_ID_ENTER, MAX77705_DP_SVID, buf)) {
			max77705_dp_next(sm, MAX77705_DP_GIVEN_UP);
			return;
		}
		max77705_dp_next(sm, MAX77705_DP_STATUS);
		fallthrough;

	case MAX77705_DP_STATUS:
		/* an adapter may say "connected" only once a screen is plugged */
		if (!max77705_dp_new_status(sm, ops, ctx) ||
		    !(sm->status & MAX77705_DP_STAT_CONNECTION))
			return;
		sm->pd_seen &= ~MAX77705_DP_PD_CONFIGURE;
		if (ops->configure(ctx))
			max77705_dp_next(sm, MAX77705_DP_GIVEN_UP);
		else
			max77705_dp_next(sm, MAX77705_DP_CONFIGURING);
		return;

	case MAX77705_DP_CONFIGURING:
		if (!(sm->pd_seen & MAX77705_DP_PD_CONFIGURE))
			break;
		if (!max77705_dp_ack(ops, ctx, MAX77705_DP_ID_CONFIGURE, MAX77705_DP_SVID, buf)) {
			max77705_dp_next(sm, MAX77705_DP_GIVEN_UP);
			return;
		}
		max77705_dp_next(sm, MAX77705_DP_ACTIVE);
		ops->apply(ctx, true);
		fallthrough;

	case MAX77705_DP_ACTIVE:
		/*
		 * Changes only: the DisplayPort driver takes a new reference on
		 * every "connected", so an IRQ_HPD pulse is not passed on.
		 */
		if (sm->hpd)
			sm->polls = 0;
		else if (sm->polls <= MAX77705_DP_HPD_POLLS &&
			 sm->polls++ == MAX77705_DP_HPD_POLLS)
			sm->pd_seen |= MAX77705_DP_PD_ATTENTION;
		max77705_dp_new_status(sm, ops, ctx);
		high = sm->status & MAX77705_DP_STAT_HPD;
		if (high != sm->hpd) {
			sm->hpd = high;
			ops->hpd(ctx, high);
		}
		return;

	case MAX77705_DP_GIVEN_UP:
		return;
	}

	/* still waiting for an answer */
	if (++sm->polls >= MAX77705_DP_TIMEOUT_POLLS)
		max77705_dp_next(sm, MAX77705_DP_GIVEN_UP);
}

#endif /* __MAX77705_DP_SM_H */
