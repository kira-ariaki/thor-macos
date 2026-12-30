/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* AYN Thor screenshots: the layout behind the read-only sysctls kern.thor_shot_top and kern.thor_shot_bottom (boot argument thor-shot=1,
 * default off), and the rules of their producer ThorShot.cpp. Plain C, <stdint.h> and <string.h> only; host tests: ThorShotTests.cpp.
 *
 * Reading: root only, the size query included (EPERM), every write EPERM. The output is struct thor_shot_header, then height rows of stride
 * bytes as they lie in memory, padding included. A buffer shorter than that gets ENOMEM and no data; ENXIO: that screen has no picture memory
 * now; EBUSY: another read is running. Without thor-shot=1 the names do not exist (ENOENT).
 *   ssh root@thor 'sysctl -b kern.thor_shot_top; sysctl -b kern.thor_shot_bottom' | tools/thor-shot-fetch.py -o shot -
 *
 * top: the memory the firmware's display pipe scans out (GOP). With sheng-fb-rotate=3 it is the panel's portrait picture (1080 x 1920) and the
 * header's rotation says how the driver turned the system's landscape picture into it.
 * bottom: the second display's buffer (ThorSecond.cpp), 1240 x 1080 landscape. This is the picture BEFORE ThorBmem.cpp's final turn into the
 * sealed scanout buffer, which is not read here: a fault of that last step, or a blit that has stopped, does not show in this picture.
 *
 * Both are copied in chunks while the display goes on drawing, so one picture may hold parts of two frames. count is taken before the first
 * chunk: the same count in the next read means no copy finished in between. Backlight and panel state are not visible in either picture. */
#ifndef THOR_SHOT_H
#define THOR_SHOT_H
#include <stdint.h>
#include <string.h>

#define THOR_SHOT_MAGIC 0x544f4853u  /* "SHOT" in memory */
#define THOR_SHOT_VERSION 1u
#define THOR_SHOT_BGRA 0x41524742u   /* "BGRA" in memory: bytes B, G, R, A; A carries no meaning */
enum {THOR_SHOT_TOP = 0, THOR_SHOT_BOTTOM = 1};
/* flags */
#define THOR_SHOT_F_BEFORE_TURN 1u   /* the picture before its final turn into the scanout buffer */

struct thor_shot_header {
    uint32_t magic, version;
    uint32_t header_bytes;       /* the rows start here */
    uint32_t screen;             /* THOR_SHOT_TOP, THOR_SHOT_BOTTOM */
    uint32_t width, height;      /* of the rows below, in pixels */
    uint32_t stride;             /* bytes from one row to the next, at least 4 * width */
    uint32_t format;             /* THOR_SHOT_BGRA */
    uint32_t rotation;           /* 0: upright. 1, 3: the value of sheng-fb-rotate that turned the upright picture into this one: pixel (x, y) of
                                  * an upright W x H picture lies at (y, W-1-x) for 1 and at (H-1-y, x) for 3 (GopFramebuffer NativeLegacyRequest.h
                                  * native_legacy_rotate_pixels). The rows are then H wide and W high. */
    uint32_t flags;              /* THOR_SHOT_F_* */
    uint64_t data_bytes;         /* stride * height */
    uint64_t count;              /* copies finished since boot (top: blank fills are not counted) */
    uint64_t uptime_ms;
};

/* What the producer found for one screen; va is never handed out. */
struct thor_shot_source {
    uint64_t va, bytes;
    uint32_t width, height, stride, rotation, flags, screen;
    uint64_t count;
};

#define THOR_SHOT_MAX_SIDE 16384u
#define THOR_SHOT_MAX_STRIDE 65536u
#define THOR_SHOT_CHUNK 32768u       /* the bounce buffer */

/* sheng-fb-rotate as GopFramebuffer's rotateMode() takes it. */
static inline uint32_t thor_shot_rotation(uint32_t arg) {return arg == 1u || arg == 3u ? arg : 0u;}

/* The top screen. system_width/height are native_legacy_gop_width/height: the size macOS was told, which is the panel's with the sides
 * exchanged when the picture is turned. The driver accepts only a mapping of exactly rowBytes * rows (startHardware), so the row length
 * follows from the size; 0 when it does not divide. */
static inline void thor_shot_top_shape(struct thor_shot_source *s, uint32_t system_width, uint32_t system_height, uint32_t rotation) {
    s->rotation = rotation;
    s->width = rotation ? system_height : system_width;
    s->height = rotation ? system_width : system_height;
    s->stride = 0u;
    if (s->height && s->bytes % s->height == 0u && s->bytes / s->height <= THOR_SHOT_MAX_STRIDE) s->stride = (uint32_t)(s->bytes / s->height);
}

/* 1 when every row lies inside the memory. The bounds keep each product below 2^31; the reads are 8 bytes wide and aligned, because the top
 * screen is mapped as device memory. */
static inline int thor_shot_source_ok(const struct thor_shot_source *s) {
    if (!s->va || (s->va & 7u) || !s->width || !s->height || s->width > THOR_SHOT_MAX_SIDE || s->height > THOR_SHOT_MAX_SIDE) return 0;
    if (s->stride > THOR_SHOT_MAX_STRIDE || (s->stride & 7u) || s->stride < s->width * 4u) return 0;
    const uint64_t need = (uint64_t)s->stride * s->height;
    return need <= s->bytes && need <= UINT64_MAX - s->va;
}
static inline uint64_t thor_shot_data_bytes(const struct thor_shot_source *s) {return (uint64_t)s->stride * s->height;}
static inline uint64_t thor_shot_total(const struct thor_shot_source *s) {return sizeof(struct thor_shot_header) + thor_shot_data_bytes(s);}

static inline void thor_shot_fill(struct thor_shot_header *h, const struct thor_shot_source *s, uint64_t uptime_ms) {
    memset(h, 0, sizeof *h);
    h->magic = THOR_SHOT_MAGIC; h->version = THOR_SHOT_VERSION; h->header_bytes = (uint32_t)sizeof *h; h->screen = s->screen;
    h->width = s->width; h->height = s->height; h->stride = s->stride; h->format = THOR_SHOT_BGRA;
    h->rotation = s->rotation; h->flags = s->flags; h->data_bytes = thor_shot_data_bytes(s); h->count = s->count; h->uptime_ms = uptime_ms;
}

/* bytes (a multiple of 8) from picture memory. Volatile loads of 8 aligned bytes: a library copy may use unaligned loads, which fault on
 * device memory. */
static inline void thor_shot_load(uint64_t *to, const volatile uint64_t *from, uint32_t bytes) {
    for (uint32_t i = 0; i < bytes / 8u; ++i) to[i] = from[i];
}
#endif
