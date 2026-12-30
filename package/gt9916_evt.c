/*
 * GT9916 / Samsung 6936 16-byte event parser. See gt9916_evt.h for the
 * citation map. Pure C99, freestanding (no libc calls).
 */
#include "gt9916_evt.h"

int gt_checksum_valid(const uint8_t *data, size_t size)
{
	/* L:183-198 goodix_berlin_checksum_valid */
	uint32_t cal = 0;
	size_t i;

	if (size < GT_CSUM_LEN)
		return 0;
	for (i = 0; i < size - GT_CSUM_LEN; i++)
		cal += data[i];
	return (uint16_t)cal == (uint16_t)(data[i] | (data[i + 1] << 8));
}

size_t gt_event_len(unsigned n)
{
	if (n == 0)
		return GT_HDR_LEN;
	return GT_HDR_LEN + (size_t)n * GT_REC_LEN + GT_CSUM_LEN;
}

static void decode_record(const uint8_t *d, gt_record *r)
{
	unsigned k;

	for (k = 0; k < GT_REC_LEN; k++)
		r->raw[k] = d[k];
	r->event_id = d[0] & 0x03;              /* GENMASK(1,0), P16:33 */
	r->id       = (d[0] >> 2) & 0x0f;       /* GENMASK(5,2), P16:34 */
	r->action   = (d[0] >> 6) & 0x03;       /* GENMASK(7,6), P16:35 */
	r->x        = (uint16_t)((d[1] << 4) | (d[3] >> 4));   /* P16:137 */
	r->y        = (uint16_t)((d[2] << 4) | (d[3] & 0x0f)); /* P16:138 */
	r->major    = d[4];                     /* P16:140 */
}

gt_result gt_event_decode(const uint8_t *buf, size_t len, gt_event *ev)
{
	unsigned i, n;

	ev->status = ev->hdr_byte1 = ev->request_type = 0;
	ev->touch = ev->request = 0;
	ev->n = 0;
	ev->ack = 0;
	ev->need_len = GT_HDR_LEN;
	ev->extra_off = GT_FIRST_READ_LEN;
	ev->extra_len = 0;

	if (buf == 0 || len < GT_HDR_LEN)
		return GT_E_TRUNC;                  /* treat as a failed read: L:562-566 'goto out' */

	ev->status = buf[0];
	ev->hdr_byte1 = buf[1];
	ev->request_type = buf[2];
	if (ev->status == 0)
		return GT_IDLE;                     /* L:568-569 */

	ev->ack = 1;                            /* every path below ends at out_clear, L:597-599 */
	if (!gt_checksum_valid(buf, GT_HDR_LEN))
		return GT_E_HDR_CSUM;               /* L:571-578 */

	ev->touch = (ev->status & GT_STATUS_TOUCH) != 0;
	ev->request = (ev->status & GT_STATUS_REQUEST) != 0;
	if (!ev->touch)
		return GT_OK;                       /* request-only or unknown status: no touch data */

	n = ev->request_type & 0x0f;            /* L:479-480, byte 2 of the header */
	if (n > GT_MAX_TOUCH)
		return GT_E_COUNT;                  /* L:481-484 */
	ev->n = (uint8_t)n;
	if (n == 0)
		return GT_OK;                       /* no payload checksum for n == 0, L:493 */

	ev->need_len = gt_event_len(n);
	if (n > GT_PRE_READ_RECS)
		ev->extra_len = (size_t)(n - GT_PRE_READ_RECS) * GT_REC_LEN;   /* P16:105-107 */
	if (len < ev->need_len)
		return GT_NEED_MORE;

	/* payload = n*16 records + 2-byte checksum, starting right after the header (P16:188-191) */
	if (!gt_checksum_valid(buf + GT_HDR_LEN, (size_t)n * GT_REC_LEN + GT_CSUM_LEN))
		return GT_E_DATA_CSUM;

	for (i = 0; i < n; i++)
		decode_record(buf + GT_HDR_LEN + (size_t)i * GT_REC_LEN, &ev->rec[i]);
	return GT_OK;
}

void gt_state_init(gt_state *st, gt_policy policy)
{
	uint8_t *p = (uint8_t *)st;
	size_t i;

	for (i = 0; i < sizeof(*st); i++)
		p[i] = 0;
	st->policy = policy;
}

int gt_state_apply(gt_state *st, const gt_event *ev, gt_result r)
{
	uint16_t seen = 0;
	int coordinate;
	unsigned i, k;

	if (r != GT_OK || !ev->touch)
		return 0;

	coordinate = (ev->n == 0);              /* P16:149 (16-byte layout) */
	for (i = 0; i < ev->n; i++) {
		const gt_record *rc = &ev->rec[i];

		if (rc->event_id != 0) {            /* P16:121-123 */
			st->non_coord_recs++;
			continue;
		}
		coordinate = 1;                     /* P16:125, set before the id check */
		if (rc->id >= GT_MAX_TOUCH) {       /* P16:126-128 */
			st->invalid_id++;
			continue;
		}
		if (seen & (1u << rc->id))
			st->dup_id++;
		seen |= (uint16_t)(1u << rc->id);
		if (rc->action == GT_ACTION_RELEASE) {   /* P16:132-135 */
			st->slot[rc->id].active = 0;
			st->releases++;
			continue;
		}
		if (rc->action == 0)
			st->unknown_action++;
		st->slot[rc->id].active = 1;
		st->slot[rc->id].x = rc->x;
		st->slot[rc->id].y = rc->y;
		st->slot[rc->id].major = rc->major;
	}

	if (!coordinate) {                      /* P16:172-173: no sync, state kept */
		st->kept++;
		return 0;
	}

	if (ev->n == 0 || st->policy == GT_POLICY_LINUX) {
		/* INPUT_MT_DROP_UNUSED (L:639-640); n == 0 reports nothing, so all go */
		for (k = 0; k < GT_MAX_TOUCH; k++)
			if (!(seen & (1u << k)))
				st->slot[k].active = 0;
	}
	st->frames++;
	return 1;
}

unsigned gt_state_count(const gt_state *st)
{
	unsigned k, c = 0;

	for (k = 0; k < GT_MAX_TOUCH; k++)
		c += st->slot[k].active ? 1u : 0u;
	return c;
}

void gt_map_hid(uint16_t raw_x, uint16_t raw_y, int32_t *xp, int32_t *yp)
{
	int32_t xd = raw_y;                                   /* design §4.5 */
	int32_t yd = raw_x > 1847 ? 0 : 1847 - (int32_t)raw_x;
	int32_t x = xd * 30480 / 2960;
	int32_t y = yd * 20320 / 1848;

	*xp = x > 30479 ? 30479 : x;
	*yp = y > 20319 ? 20319 : y;
}

unsigned gt_state_snapshot(const gt_state *st, int32_t *xs, int32_t *ys,
			   int32_t *ids, unsigned cap)
{
	unsigned k, c = 0;

	for (k = 0; k < GT_MAX_TOUCH && c < cap; k++) {
		if (!st->slot[k].active)
			continue;
		gt_map_hid(st->slot[k].x, st->slot[k].y, &xs[c], &ys[c]);
		ids[c] = (int32_t)k + 1;
		c++;
	}
	return c;
}
