#!/bin/bash
# Mutation check for package/ThorBtmTests.cpp: each mutant is a copy of package/ThorBtm.h (or BootLog.c) with one edit; the tests must FAIL.
#   package/tests/thor_btm_mutants.sh [c++]   (from anywhere; uses the repository the script sits in)
set -u
CXX=${1:-c++}
root=$(cd "$(dirname "$0")/../.." && pwd)
work=$(mktemp -d "${TMPDIR:-/tmp}/tbmut.XXXXXX")
trap 'rm -rf "$work"' EXIT
mkdir -p "$work/base"
cp "$root/package/ThorBtm.h" "$root/package/ThorBtmTests.cpp" "$root/package/BootLog.c" "$root/package/GeniI2c.h" "$root/package/GeniI2c.c" "$work/base/"
build() { $CXX -std=c++17 -O1 -w -I "$1" -o "$2" "$1/ThorBtmTests.cpp"; }
build "$work/base" "$work/t0" && "$work/t0" >"$work/out0" 2>&1 || { echo "BASELINE FAILS"; cat "$work/out0"; exit 2; }
echo "baseline passes"
mutants=(
  # values and windows
  'ThorBtm.h|rail CTL 0x203 (pull-up)|s/#define THOR_BTM_CTL_RAIL 0x201u/#define THOR_BTM_CTL_RAIL 0x203u/'
  'ThorBtm.h|reset CTL without OE|s/#define THOR_BTM_CTL_RST 0x2c3u/#define THOR_BTM_CTL_RST 0x0c3u/'
  'ThorBtm.h|INT CTL as output|s/#define THOR_BTM_CTL_INT 0xc3u/#define THOR_BTM_CTL_INT 0x2c3u/'
  'ThorBtm.h|I2C mux function 2|s/#define THOR_BTM_CTL_I2C 0x7u/#define THOR_BTM_CTL_I2C 0xbu/'
  'ThorBtm.h|vote adds bit 14 (hub SE4)|s/#define THOR_BTM_VOTE_BITS 0x00002180u/#define THOR_BTM_VOTE_BITS 0x00006180u/'
  'ThorBtm.h|vote word 0x52010|s/#define THOR_BTM_VOTE_OFF 0x008u/#define THOR_BTM_VOTE_OFF 0x010u/'
  'ThorBtm.h|400 kHz timing|s/#define THOR_BTM_SCL \(\(10u << 20\) \| \(12u << 10\) \| 26u\)/#define THOR_BTM_SCL ((5u << 20) | (11u << 10) | 22u)/'
  'ThorBtm.h|clock divider 2|s/#define THOR_BTM_I2C_DIV 7u/#define THOR_BTM_I2C_DIV 2u/'
  'ThorBtm.h|SE window at the top touch SE4|s/#define THOR_BTM_SE3_BASE 0x0098c000ULL/#define THOR_BTM_SE3_BASE 0x00a90000ULL/'
  'ThorBtm.h|pin 143 instead of 144|s/static const unsigned thor_btm_pin\[THOR_BTM_NPINS\] = \{102u, 144u,/static const unsigned thor_btm_pin[THOR_BTM_NPINS] = {102u, 143u,/'
  'ThorBtm.h|S3 window writable|s/static inline int thor_btm_win_rw\(unsigned w\) \{return w < THOR_BTM_W_RW;\}/static inline int thor_btm_win_rw(unsigned w) {return w <= THOR_BTM_W_RW;}/'
  'ThorBtm.h|RCG check accepts GPLL0|s/return \(cfg & 0x71fu\) == 0u \|\| \(cfg & 0x71fu\) == 1u;/return (cfg \& 0x1fu) <= 1u;/'
  # sequence
  'ThorBtm.h|vcc before iovcc|s/\{THOR_BTM_W_T102, 1, THOR_BTM_IO, THOR_BTM_IO_HIGH\}, \{THOR_BTM_W_T102, 1, THOR_BTM_CTL, THOR_BTM_CTL_RAIL\},   \/\/ iovcc first \(EDT\)\n    \{THOR_BTM_W_T144, 1, THOR_BTM_IO, THOR_BTM_IO_HIGH\}, \{THOR_BTM_W_T144, 1, THOR_BTM_CTL, THOR_BTM_CTL_RAIL\},/{THOR_BTM_W_T144, 1, THOR_BTM_IO, THOR_BTM_IO_HIGH}, {THOR_BTM_W_T144, 1, THOR_BTM_CTL, THOR_BTM_CTL_RAIL},\n    {THOR_BTM_W_T102, 1, THOR_BTM_IO, THOR_BTM_IO_HIGH}, {THOR_BTM_W_T102, 1, THOR_BTM_CTL, THOR_BTM_CTL_RAIL},/'
  'ThorBtm.h|reset never released|s/    \{THOR_BTM_W_T14, 1, THOR_BTM_IO, THOR_BTM_IO_HIGH\},  /    {THOR_BTM_W_T14, 1, THOR_BTM_IO, THOR_BTM_IO_LOW},  /'
  'ThorBtm.h|vote in mode 1|s/\{THOR_BTM_W_VOTE, 2, THOR_BTM_VOTE_OFF, THOR_BTM_VOTE_RMW\}/{THOR_BTM_W_VOTE, 1, THOR_BTM_VOTE_OFF, THOR_BTM_VOTE_RMW}/'
  'ThorBtm.h|mux in mode 1|s/\{THOR_BTM_W_T22, 2, THOR_BTM_CTL, THOR_BTM_CTL_I2C\}/{THOR_BTM_W_T22, 1, THOR_BTM_CTL, THOR_BTM_CTL_I2C}/'
  'ThorBtm.h|seq entry reusable|s/    \+\+\*next;\n    return 1;/    return 1;/'
  'ThorBtm.h|seq ignores the mode|s/if \(w != s->w \|\| off != s->off \|\| mode < s->mode\) return 0;/if (w != s->w || off != s->off) return 0;/'
  'ThorBtm.h|vote not tied to the live word|s/const uint32_t want = s->value == THOR_BTM_VOTE_RMW \? \(live \| THOR_BTM_VOTE_BITS\) : s->value;/const uint32_t want = s->value == THOR_BTM_VOTE_RMW ? THOR_BTM_VOTE_BITS : s->value;/'
  'ThorBtm.h|mode 4 accepted|s/if \(mode < 1u \|\| mode > 3u \|\| \*next >= THOR_BTM_NSEQ\) return 0;/if (mode < 1u || mode > 4u || *next >= THOR_BTM_NSEQ) return 0;/'
  'ThorBtm.h|SE3 before the vote|s/return \*next > THOR_BTM_SEQ_VOTE && thor_btm_se_ok/return *next >= THOR_BTM_SEQ_VOTE \&\& thor_btm_se_ok/'
  # SE3 guard
  'ThorBtm.h|TX_LEN 2 allowed (a register write)|s/case GENI_TX_LEN: case GENI_RX_LEN: return value == 1u;/case GENI_TX_LEN: case GENI_RX_LEN: return value == 1u || value == 2u;/'
  'ThorBtm.h|M_CMD0 write without stop stretch|s/return value == THOR_BTM_CMD_WRITE \|\| value == THOR_BTM_CMD_READ;/return value == THOR_BTM_CMD_WRITE || value == THOR_BTM_CMD_READ || value == ((GENI_OP_WRITE << 27) | (THOR_BTM_FT_ADDR << 9));/'
  'ThorBtm.h|address 0x39|s/#define THOR_BTM_FT_ADDR 0x38u/#define THOR_BTM_FT_ADDR 0x39u/'
  'ThorBtm.h|TX_FIFO any byte|s/case GENI_TX_FIFO: return value <= 0xffu && thor_btm_reg_ok\(value, mode\);/case GENI_TX_FIFO: return value <= 0xffu;/'
  'ThorBtm.h|frame registers in mode 2|s/return mode == 3u && reg <= THOR_BTM_FRAME_LAST;/return reg <= THOR_BTM_FRAME_LAST;/'
  'ThorBtm.h|snapshot up to 0xC0|s/if \(reg >= 0x80u && reg <= 0xbfu\) return 1;/if (reg >= 0x80u \&\& reg <= 0xc0u) return 1;/'
  'ThorBtm.h|setup allowed in phase 1|s/    if \(phase != 0u\) return 0;\n//'
  'ThorBtm.h|CGC any value|s/case THOR_BTM_SE_CGC: return value == \(live \| 0x7fu\);/case THOR_BTM_SE_CGC: return 1;/'
  'ThorBtm.h|SE_IRQ_EN any change|s/case GENI_SE_IRQ_EN: return \(\(value \^ live\) & ~GENI_SE_M_IRQ_EN\) == 0u;/case GENI_SE_IRQ_EN: return 1;/'
  'ThorBtm.h|CLK_SEL writable|s/    case GENI_CLK_CFG: return value == THOR_BTM_CLK_CFG;  /    case 0x07cu: return value == 0u;\n    case GENI_CLK_CFG: return value == THOR_BTM_CLK_CFG;  /'
  'ThorBtm.h|DMA mode allowed|s/case GENI_DMA_MODE: case GENI_BYTE_GRAN: return value == 0u;/case GENI_DMA_MODE: case GENI_BYTE_GRAN: return value <= 1u;/'
  'ThorBtm.h|M_CMD_CTRL any value|s/case GENI_M_CMD_CTRL: return value == GENI_CMD_CTRL_CANCEL \|\| value == GENI_CMD_CTRL_ABORT;/case GENI_M_CMD_CTRL: return 1;/'
  # decode
  'ThorBtm.h|5 points -> 10 (ft5426 data)|s/#define THOR_BTM_MAX_POINTS 5u/#define THOR_BTM_MAX_POINTS 10u/'
  'ThorBtm.h|tdata offset 5 (M06)|s/#define THOR_BTM_TDATA_OFFSET 3u/#define THOR_BTM_TDATA_OFFSET 5u/'
  'ThorBtm.h|reserved records applied|s/if \(r.type == THOR_BTM_EVENT_RESERVED \|\| r.id >= THOR_BTM_MAX_POINTS\) continue;/if (r.id >= THOR_BTM_MAX_POINTS) continue;/'
  'ThorBtm.h|no EV_FT swap|s/if \(version == THOR_BTM_VER_EV_FT\) \{const unsigned t = x; x = y; y = t;\}//'
  'ThorBtm.h|x 0x0ff mask|s/unsigned x = \(\(\(unsigned\)b\[0\] << 8\) \| b\[1\]\) & 0x0fffu/unsigned x = (((unsigned)b[0] << 8) | b[1]) \& 0x0ffu/'
  'ThorBtm.h|id from the low nibble|s/r->id = \(uint8_t\)\(\(b\[2\] >> 4\) & 0x0fu\);/r->id = (uint8_t)(b[2] \& 0x0fu);/'
  'ThorBtm.h|up keeps the slot|s/if \(r.type == THOR_BTM_EVENT_UP\) \{s->active = \(uint8_t\)\(s->active & ~\(1u << r.id\)\); continue;\}/if (r.type == THOR_BTM_EVENT_UP) continue;/'
  'ThorBtm.h|M06 down skip applied|s/if \(r.type == THOR_BTM_EVENT_RESERVED \|\| r.id >= THOR_BTM_MAX_POINTS\) continue;/if (r.type == THOR_BTM_EVENT_RESERVED || r.type == THOR_BTM_EVENT_DOWN || r.id >= THOR_BTM_MAX_POINTS) continue;/'
  'ThorBtm.h|0x8d as M09|s/case 0x11: case 0x35:/case 0x8d: case 0x11: case 0x35:/'
  'ThorBtm.h|0x59 generic|s/case 0x59: return THOR_BTM_VER_EV_FT;//'
  # bus
  'ThorBtm.h|2 tries|s/#define THOR_BTM_TRIES 3u/#define THOR_BTM_TRIES 2u/'
  'ThorBtm.h|sleep after every failure|s/if \(err == GeniErrTimeout\) \{\+\+b->timeouts; sleep_ms\(ctx, THOR_BTM_TIMEOUT_SLEEP_MS\);\}/{++b->timeouts; sleep_ms(ctx, THOR_BTM_TIMEOUT_SLEEP_MS);}/'
  # rows
  'ThorBtm.h|D row widened past 240|s/#define THOR_BTM_D_ITEM " %u:%u,%u@%u.%03u"/#define THOR_BTM_D_ITEM " %u:%u,%u@%u.%03u...."/'
  'BootLog.c|thor btm tag missing from log_tags|s/ \{"thor btm", LogPower\},//'
  'BootLog.c|F row text printed twice|s/(      BL_SN\(row, sizeof row, THOR_BTM_F_FMT,)/      BL_SN(row, sizeof row, THOR_BTM_F_FMT, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u);\n$1/'
)
caught=0; total=0
for m in "${mutants[@]}"; do
  file=${m%%|*}; rest=${m#*|}; name=${rest%%|*}; expr=${rest#*|}; total=$((total+1))
  rm -rf "$work/m"; cp -r "$work/base" "$work/m"
  perl -0pe "$expr" "$work/base/$file" > "$work/m/$file"
  if cmp -s "$work/m/$file" "$work/base/$file"; then echo "MUTANT NOT APPLIED: $name"; continue; fi
  if ! build "$work/m" "$work/t" 2>"$work/err"; then echo "SURVIVED (does not compile, not counted): $name"; head -3 "$work/err"; continue; fi
  if timeout 300 "$work/t" >"$work/out" 2>&1; then echo "SURVIVED: $name"; else echo "caught: $name ($(grep -c '^FAIL' "$work/out") checks fail)"; caught=$((caught+1)); fi
done
echo "mutants caught $caught/$total"
[ "$caught" = "$total" ]
