#!/bin/bash
# Mutation check for package/ThorPadTests.cpp: each mutant is a copy of package/ThorPad.h (or BootLog.c) with one edit; the tests must FAIL.
#   package/tests/thor_pad_mutants.sh [c++]   (from anywhere; uses the repository the script sits in)
set -u
CXX=${1:-c++}
root=$(cd "$(dirname "$0")/../.." && pwd)
work=$(mktemp -d "${TMPDIR:-/tmp}/tpmut.XXXXXX")
trap 'rm -rf "$work"' EXIT
mkdir -p "$work/base"
cp "$root/package/ThorPad.h" "$root/package/ThorPadTests.cpp" "$root/package/BootLog.c" "$work/base/"
build() { $CXX -std=c++17 -O1 -w -I "$1" -o "$2" "$1/ThorPadTests.cpp"; }
build "$work/base" "$work/t0" && "$work/t0" >"$work/out0" 2>&1 || { echo "BASELINE FAILS"; cat "$work/out0"; exit 2; }
echo "baseline passes"
mutants=(
  # TX bytes
  'ThorPad.h|SET_PAR byte 06 -> 28 (ROCKNIX)|s/0x05, 0x01, 0x00, 0x00, 0x00, 0x06, 0x00, 0x00, 0x00, 0x02, 0x0a\}/0x05, 0x01, 0x00, 0x00, 0x00, 0x28, 0x00, 0x00, 0x00, 0x02, 0x0a}/'
  'ThorPad.h|version request seq 1|s/0x5a, 0x3d, 0x00, 0x01, 0x01, 0x00, 0x02, 0x02\}/0x5a, 0x3d, 0x01, 0x01, 0x01, 0x00, 0x02, 0x02}/'
  'ThorPad.h|SET_PAR checksum wrong|s/0x00, 0x02, 0x0a\};/0x00, 0x02, 0x0b};/'
  'ThorPad.h|TX word packs high byte first|s/w \|= \(uint32_t\)b\[4u \* i \+ k\] << \(8u \* k\);/w |= (uint32_t)b[4u * i + k] << (24u - 8u * k);/'
  'ThorPad.h|TX word padding past the frame 0xee|s/if \(4u \* i \+ k < n\) w \|= \(uint32_t\)b\[4u \* i \+ k\] << \(8u \* k\);/w |= (uint32_t)(4u * i + k < n ? b[4u * i + k] : 0xeeu) << (8u * k);/'
  'ThorPad.h|TX length 20 for SET_PAR|s/#define THOR_PAD_TX1_LEN 19u/#define THOR_PAD_TX1_LEN 20u/'
  # store guard
  'ThorPad.h|TX allowed in mode 1|s/if \(mode < 2u \|\| f >= THOR_PAD_NTX\) return 0;/if (f >= THOR_PAD_NTX) return 0;/'
  'ThorPad.h|TX word index unchecked|s/return i < thor_pad_tx_words\(f\) && value == thor_pad_tx_word\(f, i\);/return value == thor_pad_tx_word(f, i);/'
  'ThorPad.h|TX_LEN any frame index|s/if \(off == THOR_PAD_SE_TX_LEN\) return i == 0 && value == thor_pad_tx_len\(f\);/if (off == THOR_PAD_SE_TX_LEN) return value == thor_pad_tx_len(f);/'
  'ThorPad.h|M_CMD any value|s/if \(off == THOR_PAD_SE_M_CMD\) return i == 0 && value == THOR_PAD_START_TX;/if (off == THOR_PAD_SE_M_CMD) return i == 0;/'
  'ThorPad.h|vote adds bit 10 (SE6)|s/#define THOR_PAD_VOTE_BITS 0x00020006u/#define THOR_PAD_VOTE_BITS 0x00020406u/'
  'ThorPad.h|vote value not tied to readback|s/return off == THOR_PAD_VOTE_OFF && value == \(ctx \| THOR_PAD_VOTE_BITS\);/return off == THOR_PAD_VOTE_OFF \&\& (value \& THOR_PAD_VOTE_BITS) == THOR_PAD_VOTE_BITS;/'
  'ThorPad.h|TLMM CTL any value on 99|s/return \(off == THOR_PAD_IO && value == THOR_PAD_IO_HIGH\) \|\| \(off == THOR_PAD_CTL && value == THOR_PAD_CTL_OUT\);/return (off == THOR_PAD_IO \&\& value == THOR_PAD_IO_HIGH) || off == THOR_PAD_CTL;/'
  'ThorPad.h|74/75 IO writable|s/return off == THOR_PAD_CTL && \(value == THOR_PAD_CTL_GPIO_PU \|\| value == THOR_PAD_CTL_UART\);/return (off == THOR_PAD_CTL || off == THOR_PAD_IO) \&\& (value == THOR_PAD_CTL_GPIO_PU || value == THOR_PAD_CTL_UART);/'
  'ThorPad.h|UART mux function 1|s/#define THOR_PAD_CTL_UART 0xbu/#define THOR_PAD_CTL_UART 0x7u/'
  'ThorPad.h|RCG DFSR writable|s/\(off == THOR_PAD_RCG_CMD && value == THOR_PAD_CMD_UPDATE\);/(off == THOR_PAD_RCG_CMD \&\& value == THOR_PAD_CMD_UPDATE) || off == THOR_PAD_RCG_DFSR;/'
  'ThorPad.h|RCG N off by one|s/#define THOR_PAD_N_115200 0xc476u/#define THOR_PAD_N_115200 0xc477u/'
  'ThorPad.h|RCG CFG divider 2|s/#define THOR_PAD_CFG_115200 0x2601u/#define THOR_PAD_CFG_115200 0x2603u/'
  'ThorPad.h|SE7 DMA mode 1|s/\{0x258, 0x0\},/{0x258, 0x1},/'
  'ThorPad.h|SE7 clock divider 2|s/\{0x048, 0x41\}, \{0x04c, 0x41\}/{0x048, 0x21}, {0x04c, 0x21}/'
  'ThorPad.h|S_CMD any value|s/if \(off == THOR_PAD_SE_S_CMD\) return value == THOR_PAD_START_READ;/if (off == THOR_PAD_SE_S_CMD) return 1;/'
  'ThorPad.h|HALT window writable|s/static inline int thor_pad_win_rw\(unsigned w\) \{return w < THOR_PAD_W_RW;\}/static inline int thor_pad_win_rw(unsigned w) {return w <= THOR_PAD_W_RW;}/'
  'ThorPad.h|SE7 window at SE6|s/0x00152000ULL, 0x0011e000ULL, 0x0089c000ULL/0x00152000ULL, 0x0011e000ULL, 0x00898000ULL/'
  'ThorPad.h|mode 4 accepted|s/if \(mode < 1u \|\| mode > 3u\) return 0;/if (mode < 1u || mode > 4u) return 0;/'
  # TX budget
  'ThorPad.h|budget: frame 1 before frame 0|s/if \(f == 1u && \(b->used & all0\) != all0\) return 0;//'
  'ThorPad.h|budget: store twice|s/if \(bit >= 2u \+ thor_pad_tx_words\(f\) \|\| \(b->used >> \(base \+ bit\)\) & 1u\) return 0;/if (bit >= 2u + thor_pad_tx_words(f)) return 0;/'
  'ThorPad.h|budget: out of order|s/if \(bit && !\(\(b->used >> \(base \+ bit - 1u\)\) & 1u\)\) return 0;//'
  # parser
  'ThorPad.h|checksum from byte 3|s/for \(unsigned i = 4; i \+ 1u < frame_len; \+\+i\) x \^= f\[i\];/for (unsigned i = 3; i + 1u < frame_len; ++i) x ^= f[i];/'
  'ThorPad.h|checksum ignored|s/if \(thor_pad_xor\(p->buf, total\) != p->buf\[total - 1u\]\)/if (0)/'
  'ThorPad.h|resync skips the whole frame (rsinput)|s/\{\+\+p->cksum; thor_pad_drop\(p, 1\);/{++p->cksum; thor_pad_drop(p, total);/'
  'ThorPad.h|length big-endian|s/const unsigned len = \(unsigned\)p->buf\[6\] \| \(unsigned\)p->buf\[7\] << 8;/const unsigned len = (unsigned)p->buf[7] | (unsigned)p->buf[6] << 8;/'
  'ThorPad.h|header byte 3 not checked|s/static const uint8_t hdr\[4\] = \{0xa5, 0xd3, 0x5a, 0x3d\};/static const uint8_t hdr[4] = {0xa5, 0xd3, 0x5a, 0x3d}; (void)hdr[3];/; s/for \(unsigned i = 0; i < 4u && i < p->n; \+\+i\) if \(p->buf\[i\] != hdr\[i\]\)/for (unsigned i = 0; i < 3u \&\& i < p->n; ++i) if (p->buf[i] != hdr[i])/'
  'ThorPad.h|max payload 16|s/#define THOR_PAD_MAX_PAYLOAD 64u/#define THOR_PAD_MAX_PAYLOAD 16u/'
  # decode
  'ThorPad.h|sticks not negated|s/static inline int16_t thor_pad_neg16\(int16_t v\) \{return \(int16_t\)\(uint16_t\)\(-\(int32_t\)v\);\}/static inline int16_t thor_pad_neg16(int16_t v) {return v;}/'
  'ThorPad.h|LX and LY swapped|s/s->lx = thor_pad_neg16\(thor_pad_le16\(f \+ 14\)\);/s->lx = thor_pad_neg16(thor_pad_le16(f + 16));/'
  'ThorPad.h|trigger max 1408|s/#define THOR_PAD_TRIGGER_MAX 1552/#define THOR_PAD_TRIGGER_MAX 1408/'
  'ThorPad.h|negative trigger kept|s/    if \(s->lt < 0\) s->lt = 0;\n//'
  'ThorPad.h|buttons big-endian|s/s->buttons = \(uint16_t\)\(\(unsigned\)f\[8\] \| \(unsigned\)f\[9\] << 8\);/s->buttons = (uint16_t)((unsigned)f[9] | (unsigned)f[8] << 8);/'
  'ThorPad.h|STATUS decoded with 13-byte payload|s/if \(len < THOR_PAD_STATUS_PAYLOAD \|\| frame_len != 9u \+ len\) return 0;/if (len < 13u || frame_len != 9u + len) return 0;/'
  # HID
  'ThorPad.h|A and B swapped|s/const unsigned hb = TPB\(THOR_PAD_B_SOUTH\) \| TPB\(THOR_PAD_B_EAST\) << 1/const unsigned hb = TPB(THOR_PAD_B_EAST) | TPB(THOR_PAD_B_SOUTH) << 1/'
  'ThorPad.h|dpad left/right swapped|s/TPB\(THOR_PAD_B_RIGHT\) << 2 \| TPB\(THOR_PAD_B_LEFT\) << 3/TPB(THOR_PAD_B_LEFT) << 2 | TPB(THOR_PAD_B_RIGHT) << 3/'
  'ThorPad.h|MODE not AC Home|s/r\[6\] = \(uint8_t\)TPB\(THOR_PAD_B_MODE\);/r[6] = 0;/'
  'ThorPad.h|START as button 13|s/TPB\(THOR_PAD_B_START\) << 11/TPB(THOR_PAD_B_START) << 10/'
  'ThorPad.h|descriptor without AC Home|s/0x05, 0x0c, 0x0a, 0x23, 0x02, 0x95, 0x01, 0x81, 0x02,/0x05, 0x0c, 0x0a, 0x24, 0x02, 0x95, 0x01, 0x81, 0x02,/'
  'ThorPad.h|descriptor sticks relative|s/0x75, 0x10, 0x95, 0x04, 0x81, 0x02,/0x75, 0x10, 0x95, 0x04, 0x81, 0x06,/'
  'ThorPad.h|descriptor buttons 1-5|s/0x19, 0x01, 0x29, 0x06, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x06, 0x81, 0x02,/0x19, 0x01, 0x29, 0x05, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x06, 0x81, 0x02,/'
  'ThorPad.h|descriptor DPad 0x94|s/0x09, 0x92, 0x09, 0x93, 0x25, 0x01/0x09, 0x92, 0x09, 0x94, 0x25, 0x01/'
  'ThorPad.h|trigger scale truncates|s/return \(uint8_t\)\(\(v \* 255 \+ THOR_PAD_TRIGGER_MAX \/ 2\) \/ THOR_PAD_TRIGGER_MAX\);/return (uint8_t)((v * 255) \/ THOR_PAD_TRIGGER_MAX);/'
  'ThorPad.h|axis not clamped|s/static inline int16_t thor_pad_axis\(int v\) \{return \(int16_t\)\(v < -THOR_PAD_AXIS_MAX \? -THOR_PAD_AXIS_MAX : v > THOR_PAD_AXIS_MAX \? THOR_PAD_AXIS_MAX : v\);\}/static inline int16_t thor_pad_axis(int v) {return (int16_t)v;}/'
  # thor-pad=4
  'ThorPad.h|label A on the bottom button|s/#define THOR_PAD_LABEL_A THOR_PAD_B_EAST/#define THOR_PAD_LABEL_A THOR_PAD_B_SOUTH/'
  'ThorPad.h|labels X and Y swapped|s/#define THOR_PAD_LABEL_X THOR_PAD_B_NORTH/#define THOR_PAD_LABEL_X THOR_PAD_B_WEST/; s/#define THOR_PAD_LABEL_Y THOR_PAD_B_WEST/#define THOR_PAD_LABEL_Y THOR_PAD_B_NORTH/'
  'ThorPad.h|layout switch ignored|s/bit\[ctl & THOR_PAD_CTL_POSITION\]\[i\]/bit[0][i]/'
  'ThorPad.h|layout default reversed|s/bit\[ctl & THOR_PAD_CTL_POSITION\]\[i\]/bit[(ctl \& THOR_PAD_CTL_POSITION) ^ 1u][i]/'
  'ThorPad.h|desktop input reaches games|s/return \(ctl & THOR_PAD_CTL_DESKTOP\) \|\| g->wait \? idle : \*s;/return g->wait ? idle : *s;/'
  'ThorPad.h|held button passes a mode change|s/g->ctl = ctl; g->wait = 1;/g->ctl = ctl;/'
  'ThorPad.h|desktop lease never ends|s/now_ms - written_ms >= THOR_PAD_LEASE_MS/0/'
  'ThorPad.h|Xbox stick Y not turned|s/thor_pad_axis16\(-\(int\)s->ly\)/thor_pad_axis16(s->ly)/'
  # line / rate
  'ThorPad.h|burst without idle check|s/if \(b->prev == 1 && t_us - b->high_since_us >= THOR_PAD_IDLE_US\)/if (b->prev == 1)/'
  'ThorPad.h|rate counts the partial first second|s/r->started = 1; r->sec = s \+ 1u; r->count = 0;/r->started = 1; r->sec = s; r->count = 1;/'
  'ThorPad.h|rumble motors swapped|s/\*low = r\[3\]; \*high = r\[4\];/*low = r[4]; *high = r[3];/'
  'ThorPad.h|ring light taken as rumble|s/ \|\| r\[0\] \|\| r\[1\] != THOR_PAD_RUMBLE_LEN/ || r[0] > 1/'
  # rows
  'ThorPad.h|B row widened past 240|s/gap=%u t1=%u"/gap=%u t1=%u ..........%u"/'
  'BootLog.c|thor pad tag missing from log_tags|s/ \{"thor pad", LogPower\},//'
  'BootLog.c|T row text printed twice|s/(      BL_SN\(row, sizeof row, THOR_PAD_T_FMT,)/      BL_SN(row, sizeof row, THOR_PAD_T_FMT, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u);\n$1/'
)
caught=0; total=0
for m in "${mutants[@]}"; do
  file=${m%%|*}; rest=${m#*|}; name=${rest%%|*}; expr=${rest#*|}; total=$((total+1))
  rm -rf "$work/m"; cp -r "$work/base" "$work/m"
  perl -0pe "$expr" "$work/base/$file" > "$work/m/$file"
  if cmp -s "$work/m/$file" "$work/base/$file"; then echo "MUTANT NOT APPLIED: $name"; continue; fi
  if ! build "$work/m" "$work/t" 2>"$work/err"; then echo "SURVIVED (does not compile, not counted): $name"; head -3 "$work/err"; continue; fi
  if timeout 120 "$work/t" >"$work/out" 2>&1; then echo "SURVIVED: $name"; else echo "caught: $name ($(grep -c '^FAIL' "$work/out") checks fail)"; caught=$((caught+1)); fi
done
echo "mutants caught $caught/$total"
[ "$caught" = "$total" ]
