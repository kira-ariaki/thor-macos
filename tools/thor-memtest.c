// SPDX-License-Identifier: BSD-2-Clause-Patent
// Memory test for a running macOS: fills ordinary memory with a pattern made from each word's address, reads it back, twice (the second
// time inverted). No root, no file, no device. It cannot choose physical pages: a large size makes it likely that the new part is used.
//   thor-memtest [MiB, default 5120, at most 12288] [seconds, default 180, at most 300]
// Stops growing when less than 1 GiB is free or file cache, or when the compressor or swap starts to work; then tests what it has.
// exit 0: tested, no difference. 1: a difference (first ten printed). 2: less than 1 GiB could be tested. 3: usage.
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <time.h>
#ifdef __APPLE__
#include <mach/mach.h>
static int room(void) {
    static uint64_t first;
    vm_statistics64_data_t s;
    mach_msg_type_number_t n = HOST_VM_INFO64_COUNT;
    if (host_statistics64(mach_host_self(), HOST_VM_INFO64, (host_info64_t)&s, &n) != KERN_SUCCESS) return 0;
    const uint64_t busy = s.compressions + s.swapouts;
    if (!first) first = busy + 1;
    return ((uint64_t)s.free_count + s.external_page_count) * vm_kernel_page_size >= 1ull << 30 && busy + 1 - first < 4096;
}
#else
static int room(void) {return 1;}
#endif
enum {CHUNK = 64 << 20, WORDS = CHUNK / 8, MAX = 192};
static uint64_t *chunk[MAX];
static double now(void) {struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return (double)t.tv_sec + (double)t.tv_nsec / 1e9;}
static uint64_t pattern(uint64_t c, uint64_t i) {uint64_t v = (c << 32 | i) * 0x9e3779b97f4a7c15ull; return v ^ v >> 29;}
int main(int argc, char **argv) {
    const long mib = argc > 1 ? atol(argv[1]) : 5120, limit = argc > 2 ? atol(argv[2]) : 180;
    if (mib < 1024 || mib > 64l * MAX || limit < 10 || limit > 300) {fprintf(stderr, "usage: thor-memtest [1024..12288 MiB] [10..300 s]\n"); return 3;}
    const double start = now();
    unsigned n = 0, bad = 0, passes = 0;
    const char *why = "size reached";
    for (; n < (unsigned)(mib / 64); ++n) {
        if (!room()) {why = "memory short"; break;}
        if (now() - start > (double)limit / 2) {why = "half the time used"; break;}
        void *p = mmap(NULL, CHUNK, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANON, -1, 0);
        if (p == MAP_FAILED) {why = "mmap refused"; break;}
        chunk[n] = p;
        for (uint64_t i = 0; i < WORDS; ++i) chunk[n][i] = pattern(n, i);
    }
    printf("filled %u MiB in %.1f s (%s)\n", n * 64, now() - start, why);
    fflush(stdout);
#ifdef MEMTEST_FAULT   // host test: one bit in the last chunk
    if (n) chunk[n - 1][WORDS - 5] ^= 1ull << 37;
#endif
    for (unsigned pass = 0; pass < 2 && n; ++pass) {
        const uint64_t flip = pass ? ~0ull : 0;
        unsigned c = 0;
        for (; c < n && now() - start < (double)limit; ++c)
            for (uint64_t i = 0; i < WORDS; ++i) {
                volatile uint64_t *w = &chunk[c][i];
                const uint64_t want = pattern(c, i) ^ flip, got = *w;
                if (got != want && ++bad <= 10) printf("DIFF chunk %u word %llu want %016llx got %016llx\n", c, (unsigned long long)i, (unsigned long long)want, (unsigned long long)got);
                *w = ~want;
            }
        if (c < n) {printf("time is up in pass %u at chunk %u\n", pass + 1, c); break;}
        ++passes;
    }
    const int rc = bad ? 1 : n < 16 || !passes ? 2 : 0;
    printf("RESULT %s: %u MiB, %u of 2 passes, %u differences, %.1f s\n", rc == 0 ? "PASS" : rc == 1 ? "FAIL" : "TOO LITTLE", n * 64, passes, bad, now() - start);
    return rc;
}
