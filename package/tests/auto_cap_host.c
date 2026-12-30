// Host test of kern.thor_auto_cap: range, auto mode only, never raises a lower limit, 0 changes nothing.
// cc -std=c11 -Wall -Wextra -o cap auto_cap_host.c && ./cap
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "../CpuFreqSnapshot.h"
int main(void) {
  for (int v = -4; v < 9; ++v) assert(!!sheng_cpufreq_auto_cap_ok(v) == (v >= 0 && v <= 2));
  const uint32_t w1[3] = {0, 2208000, 1785600}, w2[3] = {0, 2400000, 1843200};
  for (uint32_t mode = 0; mode < 3; ++mode) for (uint32_t off = 0; off < 2; ++off) for (uint32_t level = 0; level < 5; ++level) {
    const sheng_cpufreq_policy a = sheng_cpufreq_compute_policy_ex(mode, off, 0, 60, 60, 100, 1);
    sheng_cpufreq_policy b = a;
    sheng_cpufreq_apply_auto_cap(&b, mode, level);
    if (mode || !level || level > 2) { assert(!memcmp(&a, &b, sizeof a)); continue; }
    assert(b.max_khz[0] == a.max_khz[0] && !b.allow_turbo && b.frame_pct[2] == a.frame_pct[2] && b.l3_mode == a.l3_mode);
    assert(b.max_khz[1] == (a.max_khz[1] && a.max_khz[1] < w1[level] ? a.max_khz[1] : w1[level]));
    assert(b.max_khz[2] == (a.max_khz[2] && a.max_khz[2] < w2[level] ? a.max_khz[2] : w2[level]));
  }
  printf("auto_cap_host: ok\n");
  return 0;
}
