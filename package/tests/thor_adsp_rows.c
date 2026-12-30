// SPDX-License-Identifier: BSD-2-Clause-Patent
// The [thor adsp] block of BootLog.c (cut out by thor_adsp_host.sh into rows.inc), run as C over a word array.
#include <stdio.h>
#include <string.h>
#define BL_FMT(lit) (lit)
#define BL_SN(b, n, lit, ...) snprintf(b, n, BL_FMT(lit), __VA_ARGS__)
#define THOR_ADSP_STR(lit) BL_FMT(lit)
#include "ThorAdsp.h"
#include "ThorBatt.h"
#include "ThorLowBat.h"
static volatile uint32_t lowbat[TLOW_WORDS];
#define native_thor_lowbat (*(volatile uint32_t (*)[TLOW_WORDS])present_lowbat)
static volatile uint32_t *present_lowbat = lowbat;
static volatile uint32_t batt[TBAT_WORDS];
#define native_thor_batt (*(volatile uint32_t (*)[TBAT_WORDS])present_batt)
static volatile uint32_t *present_batt = batt;
static volatile uint32_t words[TA_WORDS];
#define native_thor_adsp (*(volatile uint32_t (*)[TA_WORDS])present)
static volatile uint32_t *present = words;
static volatile int32_t native_adsp_stats[16], native_s9u_adsp_fw[3], native_qrtr_stats[16];
static char native_adsp_text[96], native_qrtr_text[96];
static size_t put(char *out, size_t at, size_t cap, const char *text, size_t max) {
    for (size_t i = 0; i < max && text[i] && at + 2 < cap; ++i) out[at++] = text[i];
    out[at++] = '\n'; out[at] = 0;
    return at;
}
static const char *rows(void) {
    static char out[2048];
    size_t at = 0;
    const size_t cap = sizeof out;
    out[0] = 0;
#include "rows.inc"
    return at ? out : "";
}
static int expect(const char *want) {
    const char *got = rows();
    if (!strcmp(got, want)) return 0;
    printf("FAIL rows:\n%swanted:\n%s", got, want);
    return 1;
}
int main(void) {
    int bad = expect("");
    words[TA_ARGS] = THOR_ADSP_R_ADSP;
    bad += expect("[thor adsp] x why=no-start-on-thor args=2 send=0 op=0 start=0\n");
    words[TA_ARGS] = 0; words[TA_SENDS] = 2; words[TA_SEND_OP] = 0x33;
    bad += expect("[thor adsp] x why=- args=0 send=2 op=33 start=0\n");
    words[TA_SENDS] = 0; words[TA_SEND_OP] = 0; words[TA_SCMS] = 1;
    bad += expect("[thor adsp] x why=- args=0 send=0 op=0 start=1\n");
    words[TA_SCMS] = 0;
    words[TA_LEVEL] = 1; words[TA_STATE] = 2; words[TA_UP] = 120; words[TA_RUNS] = 9; words[TA_SLAVE] = ~0u; words[TA_ITEMS] = 0x300; words[TA_RSC] = 0x30010;
    words[TA_LID] = 1; words[TA_LID_SRC] = 'k';
    bad += expect("[thor adsp] v1 lvl=1 st=2 up=120 mem=0/9 slave=ffffffff items=300 qmp=0 rsc=30010 lid17=1/k\n");
    words[TA_LEVEL] = 2; words[TA_GO] = 2; words[TA_HVOTE] = (uint32_t)-60; words[TA_HAND] = 121; words[TA_FATAL] = 300; words[TA_SHUT] = 0;
    for (int i = 0; i < 16; ++i) {native_adsp_stats[i] = 100 + i; native_qrtr_stats[i] = 200 + i;}
    native_s9u_adsp_fw[0] = 2; native_s9u_adsp_fw[1] = 320; strcpy(native_adsp_text, "open: x"); strcpy(native_qrtr_text, "42:1");
    bad += expect("[thor adsp] v1 lvl=2 st=2 up=120 mem=0/9 slave=ffffffff items=300 qmp=0 rsc=30010 lid17=1/k\n"
                  "[thor adsp] a go=2 st=100 err=101 fw=2/320/0 kb=107 sl=67 scm=113/72 rdy=108 votes=73 hv=-60 hand=121 irq=102 fatal=300 shut=0\n"
                  "[thor adsp] g ch=6f unk=112 rx=109 tx=110 qr=200 loc=206/207 svcs=209 ups=210/211 bad=203 ref=205\n"
                  "[thor adsp] t text=open: x | svcs=42:1\n");
    for (unsigned i = 0; i < TA_WORDS; ++i) words[i] = 0;
    for (unsigned i = 0; i < TBAT_WORDS; ++i) batt[i] = 300 + i;
    batt[TBAT_STATE] = 3; batt[TBAT_VALID] = THOR_BATT_ALL;
    for (unsigned i = 0; i < TBF_FIELDS; ++i) batt[TBAT_VALUE + i] = 1000 * (i + 1);
    batt[TBAT_PUB_ON] = 0;
#define READ_ROWS "[thor batt] v1 st=3 pct=4000 mv=5 ma=6 t=8000 chg=9 full=12 dsn=11 cyc=10000 stat=1000 pres=2000 ct=3000 valid=3ffff\n" \
                  "[thor batt] u on=13000 mv=14 ma=15 icl=16 type=17000 adap=18000 lim=7\n" \
                  "[thor batt] x pass=303/302 at=304 req=305 ans=306 to=307 err=308 ref=309 ucsi=310 ntf=311 oth=312 rng=313/314/315\n"
    bad += expect(READ_ROWS);   // thor-batt=1: the rows of stage 2, no p
    batt[TBAT_PUB_ON] = 1; batt[TBAT_PUB] = (uint32_t)-13; batt[TBAT_PUB_PCT] = batt[TBAT_PUB_EXT] = batt[TBAT_PUB_CHG] = ~0u; batt[TBAT_PUB_STALE] = batt[TBAT_PUB_UPD] = 0;
    bad += expect(READ_ROWS "[thor batt] p pub=-13 pct=-1 ext=-1 chg=-1 stale=0 upd=0\n");
    batt[TBAT_PUB] = 1; batt[TBAT_PUB_PCT] = 97; batt[TBAT_PUB_EXT] = 1; batt[TBAT_PUB_CHG] = 0; batt[TBAT_PUB_STALE] = 1; batt[TBAT_PUB_UPD] = 14;
    bad += expect(READ_ROWS "[thor batt] p pub=1 pct=97 ext=1 chg=0 stale=1 upd=14\n");
    for (unsigned i = 0; i < TBAT_WORDS; ++i) batt[i] = 0;
    for (unsigned i = 0; i < TLOW_WORDS; ++i) lowbat[i] = 100 + i;
    lowbat[TLOW_STATE] = 0; bad += expect("");
    lowbat[TLOW_STATE] = (uint32_t)-20; lowbat[TLOW_MA] = (uint32_t)-912; lowbat[TLOW_RC] = (uint32_t)-1;
    bad += expect("[thor lowbat] v1 st=-20 m=101 fake=103 n=105 why=106 pct=107 raw=108 mv=109 ma=-912 usb=111 up=104\n"
                  "[thor lowbat] x p=112 chk=113/114 lg=115/116 fk=102 off=117 rc=-1 fb=119/120 end\n");
    printf("%s: BootLog.c [thor adsp], [thor batt] and [thor lowbat] rows\n", bad ? "FAIL" : "PASS");
    return bad != 0;
}
