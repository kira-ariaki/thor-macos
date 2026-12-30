// Host test of the X3 frame floor: range of kern.thor_x3_frame_pct and what the policy makes of it.
// cc -std=c11 -Wall -Wextra -o x3 x3_frame_pct_host.c && ./x3
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include "../CpuFreqSnapshot.h"
int main(void) {
  for (int v = -5; v < 205; ++v) assert(!!sheng_cpufreq_x3_frame_pct_ok(v) == (v >= 50 && v <= 100));
  for (unsigned pct = 50; pct <= 100; ++pct) {
    sheng_cpufreq_policy a = sheng_cpufreq_compute_policy_ex(0, 0, 0, 60, 60, pct, 1);
    assert(a.frame_pct[2] == pct && a.frame_pct[1] == 60 && a.frame_pct[0] == 60 && a.max_khz[2] == 0 && a.allow_framing);
    sheng_cpufreq_policy l = sheng_cpufreq_compute_policy_ex(1, 0, 0, 60, 60, pct, 1);   // low power: 60 at most, cap as before
    assert(l.frame_pct[2] == (pct < 60 ? pct : 60) && l.max_khz[2] == 1800000);
  }
  printf("x3_frame_pct_host: ok\n");
  return 0;
}
