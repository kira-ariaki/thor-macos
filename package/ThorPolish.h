/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* AYN Thor, "About this Mac": the names the macOS profile gives the board are those of a MacBook Pro (profile.toml [adt.product]:
 * product-name "MacBook Pro (14-inch PROLED XDR Display)"). With the boot argument tpol=1 ThorPolish.cpp replaces three strings of the
 * device tree's /product node in the I/O registry, in memory, before launchd starts. Nothing else of the identity changes: model
 * (Mac17,11), target-type, unique-model and chip-id stay, because Apple's services match on them.
 *   tpol absent or 0   nothing is looked up or set (today's behaviour)
 *   tpol=1             the three strings below are set; no device access of any kind
 *   any other value    refused, as 0
 * Which of the three "About this Mac" shows is not known from this tree: the OPPO Pad mini port sets the same three and its author says
 * they appear there, in System Settings and in system_profiler (ref/oppo/board/opd2515/board.toml, [adt.product.string], his claim).
 * The chip is the QCS8550 of the Thor's own device tree (hw/thor/thor-live.dts:10 "qcom,qcs8550", "qcom,sm8550"), sold as Snapdragon 8 Gen 2.
 * Host test: ThorPolishTests.cpp. */
#ifndef THOR_POLISH_H
#define THOR_POLISH_H
#include <stdint.h>

#define THOR_POLISH_ARG "tpol"
#define THOR_POLISH_VALUE_MAX 63u    /* bytes without the NUL; the panic header and SPPlatformReporter take short strings */
struct thor_polish_prop {const char *name; const char *value;};
static const struct thor_polish_prop thor_polish_props[] = {
    {"product-name", "AYN Thor"},
    {"product-description", "AYN Thor"},
    {"product-soc-name", "Qualcomm Snapdragon 8 Gen 2"},
};
#define THOR_POLISH_PROPS (sizeof(thor_polish_props) / sizeof(thor_polish_props[0]))

/* The level in force: has is PE_parse_boot_argn's result, value what it stored. */
static inline unsigned thor_polish_level(int has, uint32_t value) {return has && value == 1u ? 1u : 0u;}
/* A name this code may set: one of the three, never an identity key. */
static inline int thor_polish_name_ok(const char *name) {
    static const char *const allowed[] = {"product-name", "product-description", "product-soc-name"};
    if (!name) return 0;
    for (unsigned i = 0; i < 3; ++i) {
        const char *a = allowed[i], *b = name;
        while (*a && *a == *b) {++a; ++b;}
        if (!*a && !*b) return 1;
    }
    return 0;
}
/* The value's length without the NUL when it is 1..THOR_POLISH_VALUE_MAX printable ASCII bytes, else 0. */
static inline unsigned thor_polish_value_len(const char *value) {
    unsigned n = 0;
    if (!value) return 0;
    for (; value[n]; ++n) if (n >= THOR_POLISH_VALUE_MAX || value[n] < 0x20 || value[n] > 0x7e) return 0;
    return n;
}
/* state words ([0] 0 not run, 1 run and off, 2 set, 0xffffffff no /product node; [1] the argument; [2] strings set; [3] strings refused) */
enum {TPOL_ST, TPOL_ARG, TPOL_SET, TPOL_REFUSED, TPOL_WORDS};
#endif
