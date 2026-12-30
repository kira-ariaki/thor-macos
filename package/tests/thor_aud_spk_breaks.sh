#!/bin/bash
# Deliberate faults in the speaker code: the host tests must fail on each.   package/tests/thor_aud_spk_breaks.sh
set -u
P=$(cd "$(dirname "$0")/.." && pwd); T=$(mktemp -d); T0=$T; trap 'rm -rf "$T0"' EXIT; F=0; N=0
export ASAN_OPTIONS=detect_leaks=0
try() {   # six at a time, each in its own directory
  while [ "$(jobs -rp | wc -l)" -ge 6 ]; do wait -n; done
  N=$((N + 1)); (T=$T/$N; mkdir "$T"; one "$@"; rm -rf "$T"; [ $F = 0 ] || echo "$1" >> "$T0/failed") &
}
one() {   # name, test, file, old, new ('' old: unchanged, must pass)
  rm -rf "$T/p"; cp -R "$P" "$T/p"
  [ -z "$4" ] || python3 - "$T/p/$3" "$4" "$5" <<'E' || { echo "FAIL $1: pattern"; F=1; return; }
import sys
f, old, new = sys.argv[1:]; s = open(f).read()
if s.count(old) != 1: sys.exit(1)
open(f, 'w').write(s.replace(old, new))
E
  for c in ShengAudioReach ShengGpr GeniI2c QcomRpmh; do gcc -std=c11 -O1 -I"$T/p" -c "$T/p/$c.c" -o "$T/$c.o" || exit 2; done
  g++ -std=c++17 -O1 -w -fsanitize=address,undefined -fno-sanitize-recover=all -DTHOR_ADSP_START=1 -Dweak_import=weak -I"$T/p" $([ "$2" != core ] && echo "-I$T/p/tests/thor-adsp-host") \
    "$T/p/tests/thor_aud_$2_host.cpp" "$T"/*.o -o "$T/t" || { echo "FAIL $1: compile"; F=1; return; }
  if timeout 120 "$T/t" > "$T/o" 2>&1; then r=0; else r=1; fi
  if [ -z "$4" ]; then [ $r = 0 ] && echo "PASS $1" || { echo "FAIL $1"; F=1; }
  elif [ $r = 1 ]; then echo "PASS $1: caught"; else echo "FAIL $1: not caught"; F=1; fi
}
H=ThorSpkHw.h; C=ThorAudCore.h; A=ThorSpkAcf.h; S=ThorSpk.cpp
try "unchanged spk" spk $H '' ''
try "unchanged core" core $C '' ''
try "unchanged glue" glue ThorAud.cpp '' ''
try "SMMU slot 9 taken" glue ThorAud.cpp 'off == 0x800u + 4u * 9u && ' '0 && '
G=ThorAud.cpp
try "buffer: reserved without thor-aud" glue $G 'if (!PE_parse_boot_argn("thor-aud", &value, sizeof value)) return;' 'if (!PE_parse_boot_argn("thor-aud", &value, sizeof value)) value = 6;'
try "buffer: reserved at every level" glue $G 'level < TAC_LV_OUT || level > THOR_AUD_LV_SPK_LAST || gLowPa' '!level || gLowPa'
try "buffer: runs above 4 GiB taken" glue $G '        if (base >= kLimit) continue;' ''
try "buffer: run across 4 GiB not cut" glue $G '        if (end > kLimit) end = kLimit;' ''
try "buffer: start not aligned" glue $G 'pa = (base + kBytes - 1) & ~(kBytes - 1);' 'pa = base;'
try "buffer: run too small" glue $G ' && end - pa >= kBytes;' ';'
try "buffer: a refused page ignored" glue $G 'kr = pmap_adopt_outside_page(' '(void)pmap_adopt_outside_page('
try "buffer: on in a run of another owner" glue $G 'if (kr != KERN_ALREADY_IN_SET) break;' ''
try "buffer: gives up at a page in use" glue $G 'if (kr != KERN_ALREADY_IN_SET) break;' 'break;'
try "buffer: one page only" glue $G 'at < kBytes && !kr; at += kLowPage' 'at < kLowPage && !kr; at += kLowPage'
try "buffer: reserved after the VM took the runs" glue $G 'STARTUP(EARLY_BOOT, STARTUP_RANK_FOURTH' 'STARTUP(EARLY_BOOT, STARTUP_RANK_LAST'
try "buffer: address not checked" glue $G 'if (gLowPa >> 32 || (gLowPa & (THOR_AUD_SHM_BYTES - 1)))' 'if (0)'
try "buffer: contiguity not checked" glue $G 'if (kvtophys(va + at) != gLowPa + at)' 'if (0)'
try "buffer: SMMU refusal ignored" glue $G 'if (!smmu(gLowPa)) return false;' '(void)smmu(gLowPa);'
try "buffer: SMMU step not told" glue $G 'k[TAU_BUF_WHY] = why;}
    return ok' '}
    return ok'
try "buffer: not cleared" glue $G '    memset(gA.shm, 0, THOR_AUD_SHM_BYTES);' ''
try "touch awaited 10 s only" spk ThorSpk.cpp 'i == 600' 'i == 100'
try "SE2 read with its gate shut" spk $H '(w == TSK_SE2 && !s->open) || ' ''
try "gate ignores the vote" spk $H '(vote & TSK_VOTE_ALL) != TSK_VOTE_ALL ? TSK_GATE_VOTE : 0u' '0u'
try "LPI pins read without the DSP votes" spk $H '(w >= TSK_L12 && !s->lpass)' '0'
try "volume limit 0 dB" spk $H '#define TSK_VOL_MIN 320u ' '#define TSK_VOL_MIN 0u '
try "unmute without a volume read" spk $H 'v == (TSK_CTL | TSK_DSPBY) && s->level == TSK_LV_LOW && s->vol_ok[side]' 'v == (TSK_CTL | TSK_DSPBY) && s->level == TSK_LV_LOW'
try "unmute at level 6" spk $H 'v == (TSK_CTL | TSK_DSPBY) && s->level == TSK_LV_LOW &&' 'v == (TSK_CTL | TSK_DSPBY) &&'
try "volume store keeps the old proof" spk $H 's->vol_ok[side] = 0; s->checked[side] = 0;' 's->checked[side] = 0;'
try "watch ignores the volume" spk $H 'if (!s->vol_ok[i]) return' 'if (0) return'
try "registers while audible" spk $H 'if (!(s->ctl[side] & TSK_HMUTE) || !f->has[reg]) return 0;' 'if (!f->has[reg]) return 0;'
try "no read back" spk $H 'return e ? e : got == v ? 0 : tsk_err(s, TSK_E_BACK, side, reg, got);' 'return e;'
try "identity not checked" spk $H '&& id != TSK_CHIP' '&& 0'
try "fault bits ignored" spk $H '#define TSK_ST_FAULT 0x482eu ' '#define TSK_ST_FAULT 0u '
try "PLL not awaited" spk $H 'tsk_status(s, TSK_ST_CLOCK, TSK_E_PLL)' '0'
try "boost not awaited" spk $H 'tsk_status(s, TSK_ST_RUN, TSK_E_BOOST)' '0'
try "bus used after a failed transfer" spk $H '    s->bus_bad = 1;' ''
try "undo without the resets" spk $H '    return tsk_reset(s, 0);
}' '    return e;
}'
try "one reset pin forgotten" spk $H '(void)tsk_wr(s, TSK_T103, 4, level); (void)tsk_wr(s, TSK_T100, 4, level);' '(void)tsk_wr(s, TSK_T103, 4, level);'
try "I2S pins not given back" spk $H 'const uint32_t v = on ? TSK_LPI_CTL : s->lpi_was[i];' 'const uint32_t v = TSK_LPI_CTL;'
try "bottom touch not awaited" spk $H 'if (!s->io.settled(s->io.c)) return' 'if (0) return'
try "bus lines not checked" spk $H 'if (!(tsk_rd(s, w, 4) & 1u)) return' 'if (0) return'
try "second try after a fault" spk $S 'if (fault) gS.latched = 1;' ''
try "battery channel ignored" spk $S 'if (st < 0 || st == 4) return' 'if (0) return'
try "SHA-256 ignored" spk $S 'if (differ) rc = -4;' ''
try "size ignored" spk $S 'size != TSA_BYTES ? -2 :' ''
try "0x04 of the file not compared" spk $S '(gS.side[i].value[0x04] | TSK_HMUTE | TSK_DSPBY | TSK_AMPPD | TSK_PWDN) != TSK_CTL_OFF ||' ''
try "part sum ignored" spk $A 'if (sum != tsa_32(p)) return -2;' ''
try "file size not checked" spk $A 'n != TSA_BYTES ||' ''
try "memory window allowed in the table" spk $A '|| reg == 0x40u || reg == 0x41u' ''
try "right side gets the left table" spk $A 'if (tsa_16(d + 20) != side ||' 'if (tsa_16(d + 20) != 0 ||'
try "CRC ignored" spk $H '((v >> 12) & 7u) == 4u ? 0 :' '1 ? 0 :'
try "configuration CRC skipped" spk $H '    e = tsk_crc(s, i, 1);' ''
try "watchdog ignored" spk $H 'return tsk_err(s, TSK_E_WATCHDOG, i, 0x42, v);' 'return 0;'
try "watchdog status ignored" spk $H 'st & 0x40u ? tsk_err(s, TSK_E_WATCHDOG, i, 1, st) :' ''
try "unmute without a checked DSP" spk $H 'v == TSK_CTL && s->dsp_ok[side] &&' 'v == TSK_CTL &&'
try "DSP memory while audible" spk $H 's->level != TSK_LV_DSP || !(s->ctl[side] & TSK_HMUTE) ||' 's->level != TSK_LV_DSP ||'
try "wrong byte order to the DSP" spk $H '{0x41, data[i + 1], data[i]}' '{0x41, data[i], data[i + 1]}'
try "order: 0x43 0x44 0x4a 0x4b in the register loop, as before T188C" spk $H 'r == 0x43 || r == 0x44 || r == 0x4a || r == 0x4b) continue;' '(s->level != TSK_LV_DSP && (r == 0x43 || r == 0x44 || r == 0x4a || r == 0x4b))) continue;'
try "order: the filter takes them powered down" spk $H '(s->ctl[side] & (TSK_PWDN | TSK_AMPPD))) return 0;' '0) return 0;'
try "order: the filter takes them before the boost" spk $H '(s->ctl[side] & (TSK_PWDN | TSK_AMPPD))) return 0;' '(s->ctl[side] & TSK_PWDN)) return 0;'
try "order: not stored at the start" spk $H '    if (!e) e = tsk_sec(s, i);' ''
try "order: 0x44 forgotten" spk $H 'at[3] = {0x4a, 0x43, 0x44};' 'at[3] = {0x4a, 0x43, 0x43};'
try "order: stored without a read back" spk $H 'n < 3 && !e; ++n) e = tsk_amp_set(' 'n < 3 && !e; ++n) e = tsk_amp_wr('
try "order: DSP memory while powered down" spk $H '    int e = tsk_amp_set(s, i, 0x04, TSK_CTL_MUTED);' '    int e = 0;'
try "order: DSP memory with the boost off" spk $H '    int e = tsk_amp_set(s, i, 0x04, TSK_CTL_MUTED);' '    int e = tsk_amp_set(s, i, 0x04, TSK_CTL_OFF & ~TSK_PWDN);'
try "order: memory not on the oscillator" spk $H 'tsk_amp_set(s, i, 0x18, f->value[0x18] & ~8u)' 'tsk_amp_set(s, i, 0x18, f->value[0x18])'
try "order: not powered down after the load" spk $H 'return e ? e : tsk_amp_set(s, i, 0x04, TSK_CTL_OFF);' 'return e;'
try "log: step not told" spk $H 'tsk_step(s, i, TSPK_AT_CRC_CFG);' ''
try "log: no registers at a failure" spk $H 's->k[TSPK_SNAPPED] = kind;' ''
try "0x4a not computed" spk $H 's->vcalb[i] = (uint16_t)tsk_vcalb(m, l, f->value[0x18], f->value[0x4a]);' 's->vcalb[i] = f->value[0x4a];'
try "fuses read once" spk $H 'if (!e && n && (a != m || b != l))' 'if (0)'
try "level 6 sends sound" core $C 'a->spk_silent || early ? 0 : full' 'early ? 0 : full'
try "sample limit gone" core $C 'v > top ? top : v < -top ? -top : v' 'v'
try "amplifiers on after a DSP loss" core $C '    if (a->spk) {(void)tac_spk_down(a, 1); if' '    if (a->spk) {if (!a->dead) (void)tac_spk_down(a, 1); if'
try "stalled stream ignored" core $C 'return stalled ? TAC_E_STREAM : a->hph' 'return a->hph'
try "bit clock left on" core $C 'const int f = tac_command(a, TAG_BITCLK_OFF);' 'const int f = 0;'
try "mic: a fault leaves the microphone on" core $C 'if (!a->spk_mic && !a->jack_on) return;}' 'return;}'
try "mic: a microphone fault leaves the speakers on" core $C '    if (a->spk) {(void)tac_spk_down(a, 1); if' '    if (a->spk) {if (!a->in_error && !a->in_on) (void)tac_spk_down(a, 1); if'
try "mic: capture not served during the load" core $C '    if (a->in_live && !a->error && !a->in_error) a->in_error = tac_in_take(a);' '    (void)a;'
try "mic: result of the idle call lost" core $C 'int e = dead ? TAC_E_LOST : a->in_error;' 'int e = dead ? TAC_E_LOST : 0;'
try "mic: samples left in the buffer after a fault" core $C '        if (a->spk) {memset(a->shm + THOR_AUD_IN_AT, 0,' '        if (0) {memset(a->shm + THOR_AUD_IN_AT, 0,'
try "mic: codec touched without the clock votes" core $C '    if (!e) e = tac_command(a, TAG_RXCLK_ON);
    if (!e) {a->hw.voted = 1; e = tah_init(&a->hw);}
    return e;' '    if (!e) {a->hw.voted = 1; e = tah_init(&a->hw);}
    return e;'
try "mic: rail failure ignored" core $C '    if (a->o.rail(a->o.c)) return TAC_E_PLATFORM;' '    (void)a->o.rail(a->o.c);'
try "mic: bias above 1.8 V" hw ThorAudHw.h '{0x3025, 0xff, 0x50, 1000}' '{0x3025, 0xff, 0x51, 1000}'
try "mic: on without its argument" glue ThorAud.h 'return v == THOR_AUD_SPK_MIC;' 'return v == THOR_AUD_SPK_MIC || v == 8;'
try "mic: high word of the argument ignored" glue ThorAud.h 'return v == THOR_AUD_SPK_MIC;' 'return (uint32_t)v == THOR_AUD_SPK_MIC;'
try "mic: idle call not made" spk $H 'if (s->idle) s->idle(s->idle_c); return 0;' 'return 0;'
try "volume: above the step's cap" spk $H ' && up <= s->gain;' ';'
try "volume: step 1 as loud as step 3" spk ThorSpk.h 'vol == 1 ? 192u' 'vol == 1 ? 0u'
try "volume: fade skipped" spk $H 'const unsigned up = s->gain - s->raised[0] > TSK_VOL_FADE ? s->raised[0] + TSK_VOL_FADE : s->gain;' 'const unsigned up = s->gain;'
try "volume: fade skipped, filter too" spk $H '#define TSK_VOL_FADE 64u ' '#define TSK_VOL_FADE 320u '
try "volume: raised without a check" spk $H ' && s->checked[side] &&' ' &&'
try "volume: a check counts twice" spk $H 's->vol_ok[side] = 0; s->checked[side] = 0;' 's->vol_ok[side] = 0;'
try "volume: DSP dead while loud" spk $H 'if (s->level == TSK_LV_DSP && ((e = st & 0x40u' 'if (s->level == TSK_LV_DSP && !s->raised[i] && ((e = st & 0x40u'
try "volume: a wrong volume not seen" spk $H '(*v & 0x3ffu) == TSK_VOL_MIN - s->raised[side] :' '1 :'
try "volume: unmute at a raised volume" spk $H ' && !s->raised[side]);' ');'
try "volume: without level 8, speaker file" spk $S ' || (vol && level != TSK_LV_DSP)) return nullptr;' ') return nullptr;'
try "volume: without level 8, argument" glue ThorAud.h '(aud == THOR_AUD_LV_SPK_LAST || thor_aud_mic(aud) || thor_aud_ahead(aud))' '1'
try "volume: 5 accepted" glue ThorAud.h 'vol <= 4u &&' 'vol <= 5u &&'
try "volume: raise without a check, session" core $C '        const int e = a->spk->check();
        if (e) return e;' ''
try "volume: raised at once, session" core $C '#define TAC_SPK_RISE_MS 20u ' '#define TAC_SPK_RISE_MS 0u '
try "volume: raise error ignored" core $C 'return a->spk_rising < 0 ? a->spk_rising : 0;' 'return 0;'
try "volume: full samples below step 4" core $C 'a->spk_vol == (int)THOR_SPK_VOL_FULL' 'a->spk_vol >= 3'
try "volume: full samples without a limit" core $C '#define TAC_SPK_PEAK_FULL 16423 ' '#define TAC_SPK_PEAK_FULL 32767 '
try "volume: marked loaded without a load" core $C '{e = a->spk->load(); a->spk_loaded = !e;}' 'a->spk_loaded = 1;'
try "start: not loaded ahead at the start" core $C 'if (a->spk_vol || a->spk_ahead) a->spk_loaded = 1;' 'if (a->spk_vol) a->spk_loaded = 1;'
try "start: not loaded ahead after a sound" core $C 'if (!e && (a->spk_vol || a->spk_ahead)) {e' 'if (!e && a->spk_vol) {e'
try "start: no wait for the output" core S9uAus.h '{return __atomic_load_n(&a->running, __ATOMIC_ACQUIRE) || ' '{return 1 || __atomic_load_n(&a->running, __ATOMIC_ACQUIRE) || '
try "start: a refusal waited out" core S9uAus.h ' || !(__atomic_load_n(&a->want, __ATOMIC_ACQUIRE) & 1u);}' ';}'
try "start: on without its argument" glue ThorAud.h 'return v == THOR_AUD_SPK_AHEAD || ' 'return v == THOR_AUD_SPK_AHEAD || v == 8 || '
try "start: waits before the session serves" glue ThorAud.cpp 'gA.spk_ahead && __atomic_load_n(&gServing, __ATOMIC_ACQUIRE) ?' 'gA.spk_ahead ?'
try "device: refused after a fault" glue $G '(r < 0 || !__atomic' '(!__atomic'
try "device: refused before the session" glue $G '(r < 0 || !__atomic_load_n(&gServing, __ATOMIC_ACQUIRE)) ? 0' 'r < 0 ? 0'
try "device: a lost period ends the sound" glue $G 'return gAlways ? 0 : r;' 'return r;'
try "device: on without its argument" glue ThorAud.h 'return v == THOR_AUD_SILENT || ' 'return v == THOR_AUD_SILENT || v == 28 || '
try "device: 30 reaches the DSP" glue ThorAud.h 'if (thor_aud_mic(v) || thor_aud_ahead(v))' 'if (thor_aud_mic(v) || thor_aud_ahead(v) || v == 30)'
W=ThorAudHw.h
try "socket: headphones left on after a fault" core $C 'const int on = a->out_on || hph_on;' 'const int on = a->out_on;'
try "socket: speakers left on beside the headphones" core $C 'if (!a->hph) e = tac_spk_down(a, 0);' 'if (!a->hph) e = 0;'
try "socket: graph not closed" core $C 'int e = tac_command(a, hph ? TAG_SPK_CLOSE : TAG_OUT_CLOSE);' 'int e = 0;'
try "socket: a codec fault ends the speakers" core $C 'if (e == TAC_E_LOST || a->hph) return e;' 'return e;'
try "socket: registers read without asking the DSP" core $C '    a->jack_at = now;
    int e = tac_alive(a);' '    a->jack_at = now;
    int e = 0;'
try "socket: 48 moves the sound" core $C 'if (!a->jack_out || a->plugged' 'if (a->plugged'
try "socket: full samples to the headphones" core $C '== (int)THOR_SPK_VOL_FULL && !a->hph,' '== (int)THOR_SPK_VOL_FULL,'
try "socket: headphones at 0 dB" core $C 'a->hw.hph_cut = TAC_HPH_CUT;' ''
try "socket: switch-off not read back" core $C '(e || tah_out_quiet(&a->hw))' 'e'
try "socket: direction not turned round" hw $W '(uint8_t)(mech ^ 0x20)' 'mech'
try "socket: report not acknowledged" hw $W '(e = tah_dev_wr(h, 1, 0x3471, 0x10)) || ' ''
try "socket: ground detection allowed" hw $W 'case 0x3014: return !(v & 0x42u);' 'case 0x3014: return 1;'
try "socket: current source allowed" hw $W 'case 0x3015: return !(v & 0xf6u);' 'case 0x3015: return 1;'
try "socket: on without its argument" glue ThorAud.h 'return v == THOR_AUD_JACK || ' 'return v == THOR_AUD_JACK || v == 38 || '
wait; F=$(cat "$T/failed" 2>/dev/null | wc -l); echo "$N runs, failed: $F"; [ "$F" = 0 ]
