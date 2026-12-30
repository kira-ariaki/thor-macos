// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor: the WCN7850's 32 kHz sleep clock, PMK8550 gpio3 (PPID 0x0ba), boot argument w32k=1 (round T72b, default off).
// NOT APPROVED by the device owner when written: preparation only, in no staged build before he says so. The only PMIC writes of the Wi-Fi code.
//
// Pin: thor-live.dts sleep-clk-state: gpio3, func1, input-disable, output-enable, bias-disable, power-source 0. Type 0x10, subtype 0x12
// (W1 on the Thor): PMIC_GPIO_SUBTYPE_GPIO_LV_VIN2 of Linux v6.12 pinctrl-spmi-gpio.c, the LV/MV register layout, two supplies:
//   0x42 pull  5  PMIC_GPIO_PULL_DISABLE
//   0x41 vin   0  power-source
//   0x44 source 2 PMIC_GPIO_FUNC_INDEX_FUNC1, not inverted
//   0x40 mode  1  PMIC_GPIO_MODE_DIGITAL_OUTPUT
//   0x46 enable 0x80
// The order is WifiProbe.cpp pmicPrepare's (S9U, every boot): the source is chosen before the output driver goes on, so nothing else is driven.
// Linux also writes 0x43, 0x45 and 0x4a, with the values it read at probe; they are left alone here.
#pragma once
#include <stdint.h>
#include "ThorFan.h"
#define THOR_WCN_CLK_PPID 0x0bau
#define THOR_WCN_CLK_TYPE 0x10u
#define THOR_WCN_CLK_SUBTYPE 0x12u
#define THOR_WCN_CLK_N 5u
struct thor_wcn_clk_step {uint8_t off, value, found;};    // found: what W1 read on the Thor
static const thor_wcn_clk_step thor_wcn_clk_steps[THOR_WCN_CLK_N] = {{0x42, 5, 4}, {0x41, 0, 0}, {0x44, 2, 0}, {0x40, 1, 0}, {0x46, 0x80, 0x80}};

static inline bool thor_wcn_clk_known(unsigned i, unsigned live) {return i < THOR_WCN_CLK_N && (live == thor_wcn_clk_steps[i].value || live == thor_wcn_clk_steps[i].found);}
// The APID channel is ours: the map names gpio3 and EE 0 owns it.
static inline bool thor_wcn_clk_apid_ok(unsigned apid, unsigned apids, uint32_t map, uint32_t owner) {
    return apids <= THOR_FAN_ARB_MAX_APIDS && apid < apids && thor_fan_map_ppid(map) == THOR_WCN_CLK_PPID && (owner & 7u) == THOR_FAN_ARB_EE;
}
// One read: an extended single-byte read of TYPE, SUBTYPE or one of the five.
static inline bool thor_wcn_clk_read_ok(unsigned apid, unsigned apids, uint32_t map, unsigned off) {
    if (apids > THOR_FAN_ARB_MAX_APIDS || apid >= apids || thor_fan_map_ppid(map) != THOR_WCN_CLK_PPID) return false;
    for (unsigned i = 0; i < THOR_WCN_CLK_N; ++i) if (off == thor_wcn_clk_steps[i].off) return true;
    return off == 4u || off == 5u;
}
// One write: the command word and data byte of step i, with the identity and the register's own value from verified reads.
static inline bool thor_wcn_clk_write_ok(unsigned apid, unsigned apids, uint32_t map, uint32_t owner, unsigned type, unsigned subtype, unsigned i, unsigned live,
                                         uint32_t cmd, uint32_t value) {
    return thor_wcn_clk_apid_ok(apid, apids, map, owner) && type == THOR_WCN_CLK_TYPE && subtype == THOR_WCN_CLK_SUBTYPE && thor_wcn_clk_known(i, live) &&
           cmd == thor_fan_arb_cmd(THOR_FAN_ARB_OP_WRITEL, thor_wcn_clk_steps[i].off, 0) && value == thor_wcn_clk_steps[i].value;
}
