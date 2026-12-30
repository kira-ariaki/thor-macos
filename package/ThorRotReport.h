// SPDX-License-Identifier: BSD-2-Clause-Patent
// Thor display perf step 1 (fb-rot): boot-log rows from the GopFramebuffer driver's native_legacy_rot_stats (layout in
// unixnu/drivers/GopFramebuffer/NativeLegacyRequest.h, 0002-thor-fb-rot-bands-and-stats.patch; the numbers below are the same and the host
// test package/tests/thor_rot_report_host.c checks them against that header). Pure formatting of the live counters (ordinary kernel memory,
// read without a lock: a row may mix two frames' counts): no device access, no buffer of its own. The includer provides snprintf.
// Rows (each under 240 characters, worst case in the host test), per variant v (0 the old rotation, 1 bands of 256; under fb-rot 4..7 also
// 2 bands on the X3 worker and 3 bands split over the three workers, and only variants with frames are printed):
//   [scanout rot] v m n fb | p50/p90 ms of flush/rotate/store/total (1 ms buckets: 5 = 5..6 ms, 23 = 23 ms or more) | mean us of each |
//                 stores over 4.2/8.3/16.7 ms, totals over 16.7 ms, migrations
//   [scanout rot hist] v p=flush|rot|store|total b0..b23 (frames per 1 ms bucket); v p=cpu n0..n7 | mean total us per core (MPIDR Aff1)
//   [scanout rot iv] v validate-to-validate interval after a frame of v: 2 ms buckets 0..46 (24 values), 48-99 ms, long = 100 ms or more
//   [scanout rot w] (fb-rot 4..7, T25) k aff/cpu/status/seen/pri per worker (target MPIDR Aff1, XNU cpu, B bound | S started | W wrong core |
//                 P no processor | C create failed | - none, MPIDR Aff1 read inside the worker, sched_pri/base_pri) bands n mean/max us |
//                 hand-offs, inline (not ready / cannot block or busy / shape / band failed), taken back, late, watchdog, worst and mean wait
//                 us, caller pri now/max, last split
// Every printed count or microsecond value saturates at 999999.
#pragma once
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
enum {TRR_MAGIC=0x524f5401u, TRR_HEAD=8, TRR_V=148, TRR_WORDS=TRR_HEAD+2*TRR_V, TRR_ROW=240,
      TRR_NV=4, TRR_W=TRR_HEAD+TRR_NV*TRR_V, TRR_SLOTS=3, TRR_WSLOT=8, TRR_WG=TRR_SLOTS*TRR_WSLOT, TRR_WORDS4=TRR_W+TRR_WG+16};
// Formats out of __TEXT,__cstring on the kernel (Mach-O), as BootLog.c BL_FMT does; the unevaluated sizeof keeps -Wformat on the literal.
#if defined(__MACH__)
#define TRR_CONST __attribute__((section("__DATA_CONST,__const")))
#else
#define TRR_CONST
#endif
#define TRR_FMT(lit) ({static const char trr_fmt_[] TRR_CONST = lit; trr_fmt_;})
#define TRR_SN(b, n, lit, ...) ((void)sizeof(snprintf((char *)0, 0, lit, __VA_ARGS__)), snprintf(b, n, TRR_FMT(lit), __VA_ARGS__))
static inline unsigned trr_sat(uint32_t v) {return v>999999u?999999u:v;}
// Smallest bucket whose cumulative count reaches q percent of the total (0 when empty).
static inline unsigned trr_pct(const volatile uint32_t *b, unsigned buckets, unsigned q) {
    uint64_t total=0;for(unsigned i=0;i<buckets;++i)total+=b[i];
    if(!total)return 0;
    const uint64_t need=(total*q+99)/100;
    uint64_t run=0;
    for(unsigned i=0;i<buckets;++i){run+=b[i];if(run>=need)return i;}
    return buckets-1;
}
static inline unsigned trr_mean(uint32_t sum, uint32_t n) {return n?trr_sat(sum/n):0;}
// Appends one row and a newline if it fits whole; returns the new length.
static inline unsigned trr_put(char *out, unsigned cap, unsigned at, const char *row, int n) {
    if(n<=0 || n>=TRR_ROW || at+(unsigned)n+2>cap)return at;
    for(int i=0;i<n;++i)out[at++]=row[i];
    out[at++]='\n';out[at]=0;
    return at;
}
// s: TRR_WORDS words. Writes whole rows only, each with its newline, and a NUL after the last; returns the text length (0 = no statistics).
static inline unsigned thor_rot_report(const volatile uint32_t *s, char *out, unsigned cap) {
    if(!cap)return 0;
    out[0]=0;
    if(!s || s[0]!=TRR_MAGIC || s[1]!=TRR_V)return 0;
    const unsigned nv=s[5]==TRR_NV?(unsigned)TRR_NV:2u;   // s[5] = TRR_NV: the fb-rot 4..7 block (TRR_WORDS4 words)
    // The tag is the only copy of "scanout rot" in the kernel (strings check of the fb-rot build); the phase names share one array.
    static const char tag[] TRR_CONST = "[scanout rot";
    static const char phase[4][6] TRR_CONST = {"flush","rot","store","total"};
    char row[TRR_ROW];unsigned at=0;
    for(unsigned v=0;v<nv;++v) {
        const volatile uint32_t *w=s+TRR_HEAD+v*TRR_V;
        if(nv>2 && !w[116])continue;
        unsigned p50[4],p90[4],mean[4];
        for(unsigned p=0;p<4;++p){p50[p]=trr_pct(w+p*25,24,50);p90[p]=trr_pct(w+p*25,24,90);mean[p]=trr_mean(w[p*25+24],w[116]);}
        int n=TRR_SN(row,sizeof row,"%s] v%u m=%u n=%u fb=%u p50/p90 ms fl %u/%u rot %u/%u st %u/%u tot %u/%u | mean us %u/%u/%u/%u | "
                     "st>4.2/8.3/16.7 %u/%u/%u tot>16.7 %u mig %u",tag,v,s[2]>9?9u:s[2],trr_sat(w[116]),v?0u:trr_sat(s[3]),p50[0],p90[0],p50[1],p90[1],
                     p50[2],p90[2],p50[3],p90[3],mean[0],mean[1],mean[2],mean[3],trr_sat(w[118]),trr_sat(w[119]),trr_sat(w[120]),trr_sat(w[121]),
                     trr_sat(w[117]));
        at=trr_put(out,cap,at,row,n);
        for(unsigned p=0;p<4;++p) {
            const volatile uint32_t *b=w+p*25;
            n=TRR_SN(row,sizeof row,"%s hist] v%u p=%s %u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u",tag,v,phase[p],
                     trr_sat(b[0]),trr_sat(b[1]),trr_sat(b[2]),trr_sat(b[3]),trr_sat(b[4]),trr_sat(b[5]),trr_sat(b[6]),trr_sat(b[7]),trr_sat(b[8]),
                     trr_sat(b[9]),trr_sat(b[10]),trr_sat(b[11]),trr_sat(b[12]),trr_sat(b[13]),trr_sat(b[14]),trr_sat(b[15]),trr_sat(b[16]),
                     trr_sat(b[17]),trr_sat(b[18]),trr_sat(b[19]),trr_sat(b[20]),trr_sat(b[21]),trr_sat(b[22]),trr_sat(b[23]));
            at=trr_put(out,cap,at,row,n);
        }
        const volatile uint32_t *c=w+100;
        n=TRR_SN(row,sizeof row,"%s hist] v%u p=cpu n %u,%u,%u,%u,%u,%u,%u,%u | mean us %u,%u,%u,%u,%u,%u,%u,%u",tag,v,
                 trr_sat(c[0]),trr_sat(c[2]),trr_sat(c[4]),trr_sat(c[6]),trr_sat(c[8]),trr_sat(c[10]),trr_sat(c[12]),trr_sat(c[14]),
                 trr_mean(c[1],c[0]),trr_mean(c[3],c[2]),trr_mean(c[5],c[4]),trr_mean(c[7],c[6]),trr_mean(c[9],c[8]),trr_mean(c[11],c[10]),
                 trr_mean(c[13],c[12]),trr_mean(c[15],c[14]));
        at=trr_put(out,cap,at,row,n);
        const volatile uint32_t *i=w+122;
        n=TRR_SN(row,sizeof row,"%s iv] v%u ms/2 %u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u 48-99 %u long %u",tag,v,
                 trr_sat(i[0]),trr_sat(i[1]),trr_sat(i[2]),trr_sat(i[3]),trr_sat(i[4]),trr_sat(i[5]),trr_sat(i[6]),trr_sat(i[7]),trr_sat(i[8]),
                 trr_sat(i[9]),trr_sat(i[10]),trr_sat(i[11]),trr_sat(i[12]),trr_sat(i[13]),trr_sat(i[14]),trr_sat(i[15]),trr_sat(i[16]),
                 trr_sat(i[17]),trr_sat(i[18]),trr_sat(i[19]),trr_sat(i[20]),trr_sat(i[21]),trr_sat(i[22]),trr_sat(i[23]),trr_sat(i[24]),
                 trr_sat(w[147]));
        at=trr_put(out,cap,at,row,n);
    }
    if(nv>2) {
        static const char status[7] TRR_CONST = "-SBWPC";
        const volatile uint32_t *k=s+TRR_W,*g=s+TRR_W+TRR_WG;
        int n=TRR_SN(row,sizeof row,"%s w] k0 %u/%u/%c/%u/%u.%u n %u %u/%u k1 %u/%u/%c/%u/%u.%u n %u %u/%u k2 %u/%u/%c/%u/%u.%u n %u %u/%u",tag,
                 k[0]&15,k[1]?k[1]-1:99u,status[k[2]<6?k[2]:0],k[3]?k[3]-1:99u,(k[7]>>8)&255,k[7]&255,trr_sat(k[4]),trr_mean(k[5],k[4]),trr_sat(k[6]),
                 k[8]&15,k[9]?k[9]-1:99u,status[k[10]<6?k[10]:0],k[11]?k[11]-1:99u,(k[15]>>8)&255,k[15]&255,trr_sat(k[12]),trr_mean(k[13],k[12]),trr_sat(k[14]),
                 k[16]&15,k[17]?k[17]-1:99u,status[k[18]<6?k[18]:0],k[19]?k[19]-1:99u,(k[23]>>8)&255,k[23]&255,trr_sat(k[20]),trr_mean(k[21],k[20]),trr_sat(k[22]));
        at=trr_put(out,cap,at,row,n);
        n=TRR_SN(row,sizeof row,"%s w] hand %u inl %u/%u/%u/%u back %u late %u wd %u wait max/mean us %u/%u pri %u.%u max %u made %u split %u/%u",tag,
                 trr_sat(g[0]),trr_sat(g[1]),trr_sat(g[2]),trr_sat(g[11]),trr_sat(g[10]),trr_sat(g[3]),trr_sat(g[4]),trr_sat(g[5]),trr_sat(g[6]),
                 trr_mean(g[7],g[0]+g[10]),(g[8]>>8)&255,g[8]&255,g[9]&255,g[12]&15,g[13]&0xffff,(g[13]>>16)&0xffff);
        at=trr_put(out,cap,at,row,n);
    }
    return at;
}
#ifdef __cplusplus
}
#endif
