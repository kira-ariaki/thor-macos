// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host test for package/ThorRotReport.h (the [scanout rot] boot-log rows of fb-rot).
//   cc -O2 -Wall -Wextra -I package -o rr package/tests/thor_rot_report_host.c && ./rr
//   with the driver header: add -DNLR_HEADER='"<GopFramebuffer>/NativeLegacyRequest.h"' (cross-checks the layout constants and fills the
//   statistics through the driver's own accounting helpers).
// Checks: no rows without statistics; 14 rows; each row under 240 characters at the worst case (every value at its widest) and the whole
// text under BootLog.c's 4096-byte buffer; percentiles; per-core means; the variant split; a mutation of the formatter must fail.
// fb-rot 4..7 (T25): the four-variant block gives 30 rows at the worst case, each under 240 characters; empty variants are skipped; the
// [scanout rot w] rows read the worker slots and hand-off counters from the right words.
#include <stdio.h>
#include <string.h>
#include "ThorRotReport.h"
#ifdef NLR_HEADER
#include NLR_HEADER
#endif
static int failures;
#define CHECK(c) do {if(!(c)){++failures;printf("FAIL %s:%d %s\n",__FILE__,__LINE__,#c);}} while(0)
static unsigned rows(const char *t, unsigned *longest) {
    unsigned n=0,l=0;*longest=0;
    for(;*t;++t){if(*t=='\n'){++n;if(l>*longest)*longest=l;l=0;}else ++l;}
    return n;
}
static const char *row_with(const char *t, const char *prefix) {
    for(const char *p=t;p && *p;){if(!strncmp(p,prefix,strlen(prefix)))return p;p=strchr(p,'\n');if(p)++p;}
    return NULL;
}
int main(void) {
    static uint32_t s[TRR_WORDS];
    static char out[4096];
    // Nothing set up: no text.
    CHECK(thor_rot_report(NULL,out,sizeof out)==0 && out[0]==0);
    CHECK(thor_rot_report(s,out,sizeof out)==0 && out[0]==0);
    s[0]=TRR_MAGIC;s[1]=TRR_V+1;
    CHECK(thor_rot_report(s,out,sizeof out)==0);
    s[0]=TRR_MAGIC+1;s[1]=TRR_V;s[TRR_HEAD+116]=5;
    CHECK(thor_rot_report(s,out,sizeof out)==0 && out[0]==0);
#ifdef NLR_HEADER
    CHECK((unsigned)TRR_MAGIC==(unsigned)NLR_ROT_MAGIC && (unsigned)TRR_HEAD==(unsigned)NLR_ROT_HEAD && (unsigned)TRR_V==(unsigned)NLR_ROT_V &&
          (unsigned)TRR_WORDS==(unsigned)NLR_ROT_WORDS);
    CHECK((unsigned)TRR_NV==(unsigned)NLR_ROT_NV && (unsigned)TRR_W==(unsigned)NLR_ROT_W && (unsigned)TRR_SLOTS==(unsigned)NLR_ROT_SLOTS &&
          (unsigned)TRR_WSLOT==(unsigned)NLR_ROT_WSLOT && (unsigned)TRR_WG==(unsigned)NLR_ROT_WG && (unsigned)TRR_WORDS4==(unsigned)NLR_ROT_WORDS4);
    printf("layout constants match the driver header\n");
#endif
    // Worst case: every counter and sum at its widest printed value.
    for(unsigned i=0;i<TRR_WORDS;++i)s[i]=0xffffffffu;
    s[0]=TRR_MAGIC;s[1]=TRR_V;
    unsigned longest=0;
    unsigned len=thor_rot_report(s,out,sizeof out);
    unsigned n=rows(out,&longest);
    printf("worst case: %u rows, longest %u chars, %u bytes total (BootLog buffer 4096, put() max 240)\n",n,longest,len);
    CHECK(n==14);
    CHECK(longest<240);
    CHECK(len<4096-250);
    // A buffer too small for the next row stops cleanly at a row boundary.
    {char small[300];unsigned l=thor_rot_report(s,small,sizeof small);CHECK(l<sizeof small && (l==0 || small[l-1]=='\n'));}
    // Realistic numbers: v0 100 frames total 19 ms (45, core 0) and 5 ms (55, core 4), v1 100 frames total 11 ms on core 4.
    memset(s,0,sizeof s);s[0]=TRR_MAGIC;s[1]=TRR_V;s[2]=3;s[3]=2;s[4]=19200000;
#ifdef NLR_HEADER
    {
        const uint64_t k=19200;   // ticks per ms
        for(unsigned f=0;f<100;++f) {
            const uint64_t slow=f<45?19:5;
            const uint64_t t0[5]={0,k,k+k/10,k+k/10+(slow-4)*k,slow*k+k/2};
            native_legacy_rot_account((volatile uint32_t *)s,0,t0,f<45?0:4,f<45?0:4);
            const uint64_t t1[5]={0,k,k+k/10,k+k/10+6*k,11*k+k/2};
            native_legacy_rot_account((volatile uint32_t *)s,1,t1,4,f==0?5:4);
            native_legacy_rot_interval((volatile uint32_t *)s,0,33*k);
            native_legacy_rot_interval((volatile uint32_t *)s,1,17*k);
        }
    }
#else
    {
        uint32_t *v0=s+TRR_HEAD,*v1=s+TRR_HEAD+TRR_V;
        v0[3*25+19]=45;v0[3*25+5]=55;v0[3*25+24]=45*19500+55*5500;v0[116]=100;v0[100]=45;v0[101]=45*19500;v0[108]=55;v0[109]=55*5500;
        v1[3*25+11]=100;v1[3*25+24]=100*11500;v1[116]=100;v1[108]=100;v1[109]=100*11500;v1[117]=1;
        v0[122+16]=100;v1[122+8]=100;
    }
#endif
    len=thor_rot_report(s,out,sizeof out);
    printf("%s",out);
    const char *r0=row_with(out,"[scanout rot] v0"),*r1=row_with(out,"[scanout rot] v1");
    CHECK(r0 && r1);
    if(r0)CHECK(!strncmp(r0,"[scanout rot] v0 m=3 n=100 fb=2 ",32));
    if(r0)CHECK(strstr(r0,"tot 5/19 ")!=NULL);
    if(r1)CHECK(strstr(r1,"tot 11/11 ")!=NULL && strstr(r1,"mig 1")!=NULL && strstr(r1," fb=0 ")!=NULL);
    const char *c0=row_with(out,"[scanout rot hist] v0 p=cpu");
    CHECK(c0 && strstr(c0,"n 45,0,0,0,55,0,0,0 | mean us 19500,0,0,0,5500,0,0,0"));
    const char *i0=row_with(out,"[scanout rot iv] v0"),*i1=row_with(out,"[scanout rot iv] v1");
    CHECK(i0 && strstr(i0,"ms/2 0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,100,"));
    CHECK(i1 && strstr(i1,"ms/2 0,0,0,0,0,0,0,0,100,"));
    // fb-rot 4..7: worst case of the four-variant block (every word at its widest, s[5] = 4).
    {
        static uint32_t s4[TRR_WORDS4];
        static char big[8192];
        for(unsigned i=0;i<TRR_WORDS4;++i)s4[i]=0xffffffffu;
        s4[0]=TRR_MAGIC;s4[1]=TRR_V;s4[5]=TRR_NV;
        unsigned l4=thor_rot_report(s4,big,sizeof big),lg4=0;
        const unsigned n4=rows(big,&lg4);
        printf("fb-rot 4..7 worst case: %u rows, longest %u chars, %u bytes\n",n4,lg4,l4);
        CHECK(n4==30);CHECK(lg4<240);CHECK(l4<6600);
        // Realistic: v1 10 frames inline, v2 50 frames on core 7, v3 none; worker 0 bound on cpu 6 (Aff1 7), worker 1 failed, worker 2 none.
        memset(s4,0,sizeof s4);s4[0]=TRR_MAGIC;s4[1]=TRR_V;s4[2]=7;s4[4]=19200000;s4[5]=TRR_NV;
        uint32_t *v1=s4+TRR_HEAD+TRR_V,*v2=s4+TRR_HEAD+2*TRR_V;
        v1[116]=10;v1[3*25+9]=10;v2[116]=50;v2[3*25+5]=50;v2[100+14]=50;v2[101+14]=50*5200;
        uint32_t *k=s4+TRR_W,*g=s4+TRR_W+TRR_WG;
        k[0]=7;k[1]=7;k[2]=2;k[3]=8;k[4]=50;k[5]=50*4100;k[6]=6100;k[7]=92<<8|92;
        k[8]=5;k[9]=6;k[10]=4;   // worker 1: no processor (P)
        g[0]=50;g[1]=3;g[2]=1;g[3]=2;g[4]=1;g[5]=1;g[6]=104000;g[7]=50*4300;g[8]=79<<8|79;g[9]=79;g[11]=0;g[10]=0;g[12]=1;g[13]=1920;
        thor_rot_report(s4,big,sizeof big);
        printf("%s",big);
        CHECK(!row_with(big,"[scanout rot] v0") && row_with(big,"[scanout rot] v1 m=7 n=10") && row_with(big,"[scanout rot] v2 m=7 n=50"));
        CHECK(!row_with(big,"[scanout rot] v3"));
        const char *c2=row_with(big,"[scanout rot hist] v2 p=cpu");
        CHECK(c2 && strstr(c2,"n 0,0,0,0,0,0,0,50 | mean us 0,0,0,0,0,0,0,5200"));
        const char *w0=row_with(big,"[scanout rot w] k0");
        CHECK(w0 && strstr(w0,"k0 7/6/B/7/92.92 n 50 4100/6100 ") && strstr(w0,"k1 5/5/P/99/0.0 n 0 0/0 ") && strstr(w0,"k2 0/99/-/99/0.0 n 0 0/0"));
        const char *w1=row_with(big,"[scanout rot w] hand");
        CHECK(w1 && strstr(w1,"hand 50 inl 3/1/0/0 back 2 late 1 wd 1 wait max/mean us 104000/4300 pri 79.79 max 79 made 1 split 1920/0"));
        // A T24 block (s[5] = 0) still prints its 14 rows and no worker rows.
        memset(s4,0,sizeof s4);s4[0]=TRR_MAGIC;s4[1]=TRR_V;s4[2]=3;s4[4]=19200000;
        thor_rot_report(s4,big,sizeof big);
        unsigned lg=0;CHECK(rows(big,&lg)==14 && !row_with(big,"[scanout rot w]"));
    }
    // Percentile edges.
    {uint32_t b[24]={0};b[3]=1;CHECK(trr_pct(b,24,50)==3 && trr_pct(b,24,90)==3);
     b[3]=50;b[7]=50;CHECK(trr_pct(b,24,50)==3 && trr_pct(b,24,51)==7 && trr_pct(b,24,90)==7);
     uint32_t e[24]={0};CHECK(trr_pct(e,24,50)==0);}
    printf(failures?"thor_rot_report_host: %d FAILED\n":"thor_rot_report_host: PASS\n",failures);
    return failures?1:0;
}
