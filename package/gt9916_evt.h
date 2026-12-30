/*
 * GT9916 (Goodix Berlin, Samsung PID 6936 firmware) event-buffer parser.
 *
 * Pure C99: no libc, no MMIO, no XNU headers. Depends only on <stdint.h> and
 * <stddef.h>, so the same file builds into the host tests and the kernel.
 *
 * Source of every rule (L = ~/.hermes/cache/scratch/lx_goodix_berlin_core.c,
 * P16 = agc-ub kernel/patches/support-samsung-goodix-16-byte-events.patch,
 * PUP = upgrade-partial-goodix-samsung-events.patch):
 *   header layout / status bits / count     L:44-46, L:148-154, L:479-484
 *   checksum formula                        L:183-198
 *   status == 0 -> nothing, no ack          L:568-569
 *   header checksum fail -> ack, drop       L:571-578
 *   16-byte record, one pre-read record     P16:24-25, PUP:19, P16:239-248
 *   second read (n-1)*16 at +26             P16:95-107
 *   payload checksum over n*16+2            P16:188-191
 *   record fields, release, id >= 10 skip   P16:33-37, P16:115-141
 *   "coordinate" frame -> sync, else keep   P16:149, P16:172-176
 *   slots not reported are lifted           L:639-640 (INPUT_MT_DROP_UNUSED)
 * Anything not in those lines is not modelled; see README.md "open questions".
 */
#ifndef GT9916_EVT_H
#define GT9916_EVT_H

#include <stddef.h>
#include <stdint.h>

#define GT_HDR_LEN          8u    /* struct goodix_berlin_header, L:148-155 */
#define GT_REC_LEN          16u   /* GOODIX_BERLIN_MAX_POINT_SIZE, P16:24 */
#define GT_CSUM_LEN         2u    /* GOODIX_BERLIN_CHECKSUM_SIZE, L:61 */
#define GT_PRE_READ_RECS    1u    /* GOODIX_BERLIN_PRE_READ_TOUCHES, PUP:19 */
#define GT_FIRST_READ_LEN   (GT_HDR_LEN + GT_PRE_READ_RECS * GT_REC_LEN + GT_CSUM_LEN) /* 26 */
#define GT_MAX_TOUCH        10u   /* GOODIX_BERLIN_MAX_TOUCH, L:40 */
#define GT_EVENT_MAX_LEN    (GT_HDR_LEN + GT_MAX_TOUCH * GT_REC_LEN + GT_CSUM_LEN) /* 170 */

#define GT_STATUS_TOUCH     0x80u /* L:44 */
#define GT_STATUS_REQUEST   0x40u /* L:45 */
#define GT_REQUEST_RESET    3u    /* L:48 */

#define GT_ACTION_RELEASE   3u    /* P16:37 */

/* Result of gt_event_decode(). */
typedef enum {
	GT_OK = 0,          /* header (and payload if touch) valid */
	GT_IDLE,            /* status byte 0: nothing pending, do NOT ack (L:568-569) */
	GT_NEED_MORE,       /* valid header, touch count n > 1, buffer shorter than need_len */
	GT_E_TRUNC,         /* fewer than GT_HDR_LEN bytes: treat like a failed read, no ack */
	GT_E_HDR_CSUM,      /* header checksum wrong; ack and drop (L:571-578) */
	GT_E_COUNT,         /* touch count > 10; ack and drop (L:481-484) */
	GT_E_DATA_CSUM      /* payload checksum wrong; ack and drop (P16:188-191) */
} gt_result;

typedef struct {
	uint8_t  event_id;   /* d0 bits 1:0; 0 = coordinate (P16:33,36) */
	uint8_t  id;         /* d0 bits 5:2 (P16:34); may be >= 10 = invalid */
	uint8_t  action;     /* d0 bits 7:6 (P16:35); 3 = release, others = contact */
	uint16_t x;          /* d1<<4 | d3>>4 (P16:137), 12-bit raw */
	uint16_t y;          /* d2<<4 | d3&0xf (P16:138), 12-bit raw */
	uint8_t  major;      /* d4 (P16:140) */
	uint8_t  raw[GT_REC_LEN]; /* bytes 5..15 are undocumented; kept for logs */
} gt_record;

typedef struct {
	uint8_t   status;        /* header byte 0 */
	uint8_t   hdr_byte1;     /* header byte 1 (reserved1 in Linux); kept for diagnosis */
	uint8_t   request_type;  /* header byte 2 */
	uint8_t   touch;         /* status bit 7 */
	uint8_t   request;       /* status bit 6; request code = request_type */
	uint8_t   n;             /* request_type & 0xf when touch, else 0 */
	uint8_t   ack;           /* caller must write 0 to touch_data_addr (L:597-599) */
	size_t    need_len;      /* bytes needed for a complete frame */
	size_t    extra_off;     /* second-read offset relative to touch_data_addr (26) */
	size_t    extra_len;     /* second-read length, (n-1)*16 (0 if none) */
	gt_record rec[GT_MAX_TOUCH];
} gt_event;

/* Linux goodix_berlin_checksum_valid(): u16(sum of data[0..size-3]) == le16(data[size-2..]). */
int gt_checksum_valid(const uint8_t *data, size_t size);

/* Bytes of a complete frame for touch count n (n <= 10): 8 + n*16 + 2, or 8 for n = 0. */
size_t gt_event_len(unsigned n);

/*
 * Decode the event buffer read from touch_data_addr. `buf` holds `len` bytes
 * starting at the header: the 26-byte first read, optionally followed by the
 * (n-1)*16 second read placed at offset 26 (P16:95-107 reads it into
 * event.data[16+2], i.e. buffer offset 26, so the bytes are contiguous).
 * Always fills ev->status/ack/need_len etc.; records only when GT_OK.
 */
gt_result gt_event_decode(const uint8_t *buf, size_t len, gt_event *ev);

/* ---- multi-finger state, Linux input-mt semantics ---- */

typedef struct {
	uint8_t  active;
	uint16_t x, y;
	uint8_t  major;
} gt_slot;

/*
 * How slots that a coordinate frame does not mention are treated.
 *
 * GT_POLICY_LINUX: exactly what the Linux patch does. input_mt_init_slots()
 *   uses INPUT_MT_DROP_UNUSED (L:639-640), so input_mt_sync_frame() lifts every
 *   slot that was not reported in this frame.
 * GT_POLICY_RETAIN: a slot stays down until its own RELEASE record (or an n=0
 *   touch frame). This is what a firmware that reports only *changed* contacts
 *   ("incremental" frames) would need. Whether the 6936 firmware does that is
 *   NOT established (README open question Q2); this policy is provided so the
 *   kernel side can switch without re-deriving the parser.
 */
typedef enum { GT_POLICY_LINUX = 0, GT_POLICY_RETAIN = 1 } gt_policy;

typedef struct {
	gt_slot   slot[GT_MAX_TOUCH];
	gt_policy policy;
	uint32_t  frames;          /* published (synced) frames */
	uint32_t  kept;            /* touch frames with no coordinate record: state kept */
	uint32_t  non_coord_recs;  /* records with event_id != 0 */
	uint32_t  invalid_id;      /* coordinate records with id >= 10 (skipped) */
	uint32_t  releases;
	uint32_t  unknown_action;  /* action 0: Linux treats as contact; counted only */
	uint32_t  dup_id;          /* same id twice in one frame (last record wins, as Linux) */
} gt_state;

void gt_state_init(gt_state *st, gt_policy policy);

/*
 * Apply one decoded frame. Returns 1 if the frame is "published"
 * (input_mt_sync_frame in Linux), 0 if the state is kept unchanged.
 *   - n == 0 with the touch bit: published, every slot lifted (P16:149).
 *   - records with event_id != 0 are skipped and do not make the frame a
 *     coordinate frame (P16:121-123); a frame of only those keeps state.
 *   - coordinate record with id >= 10: marks the frame as coordinate, then is
 *     skipped (P16:125-128).
 *   - action 3 = release; anything else = contact with new x/y/major.
 *   - on publish, GT_POLICY_LINUX lifts slots not reported in this frame.
 * Events that are not GT_OK or have no touch bit are ignored (returns 0).
 */
int gt_state_apply(gt_state *st, const gt_event *ev, gt_result r);

unsigned gt_state_count(const gt_state *st);

/*
 * Map raw panel coordinates to the HID units of design §4.5 [inferred, not
 * confirmed on the main screen]: Xd = raw_y, Yd = 1847 - raw_x,
 * Xp = min(30479, Xd*30480/2960), Yp = min(20319, Yd*20320/1848).
 * raw_x > 1847 clamps Yd to 0; raw_y > 2959 clamps to the top of the range.
 */
void gt_map_hid(uint16_t raw_x, uint16_t raw_y, int32_t *xp, int32_t *yp);

/*
 * Snapshot of active slots, in slot order, for the seqlock publisher:
 * ids are finger id + 1 (design §4.4). Returns the count written (<= cap).
 */
unsigned gt_state_snapshot(const gt_state *st, int32_t *xs, int32_t *ys,
			   int32_t *ids, unsigned cap);

#endif
