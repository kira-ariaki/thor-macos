// SPDX-License-Identifier: BSD-2-Clause-Patent
// thor-cgdisp (T49 / B7a): what CoreGraphics reports about the displays WindowServer built. Prints the online and active display counts
// and, per display, the ID, CGDisplayIsBuiltin, CGDisplayIsMain, CGDisplayBounds, CGDisplayMirrorsDisplay, the pixel size of its mode,
// the vendor/model/serial numbers CoreGraphics derived and whether it is asleep or in a mirror set. Read-only: no display configuration
// call. Run on the device as the logged-in user over ssh (needs a WindowServer session; as root it may see no displays).
// Build (the Mac build host): xcrun clang -target arm64e-apple-macos27.0 -O2 -Wall -Wextra -Werror -framework CoreGraphics -framework CoreFoundation
//                thor-cgdisp.c -o thor-cgdisp && codesign -s - -f thor-cgdisp
#include <CoreGraphics/CoreGraphics.h>
#include <stdio.h>

int main(void) {
    CGDirectDisplayID online[16] = {0}, active[16] = {0};
    uint32_t nOnline = 0, nActive = 0;
    const CGError e1 = CGGetOnlineDisplayList(16, online, &nOnline);
    const CGError e2 = CGGetActiveDisplayList(16, active, &nActive);
    printf("thor-cgdisp online=%u (err %d) active=%u (err %d) main=%u\n", nOnline, (int)e1, nActive, (int)e2, CGMainDisplayID());
    for (uint32_t i = 0; i < nOnline && i < 16; ++i) {
        const CGDirectDisplayID d = online[i];
        int isActive = 0;
        for (uint32_t j = 0; j < nActive && j < 16; ++j) isActive |= active[j] == d;
        const CGRect b = CGDisplayBounds(d);
        size_t pw = 0, ph = 0;
        double hz = 0;
        CGDisplayModeRef mode = CGDisplayCopyDisplayMode(d);
        if (mode) {pw = CGDisplayModeGetPixelWidth(mode); ph = CGDisplayModeGetPixelHeight(mode); hz = CGDisplayModeGetRefreshRate(mode); CGDisplayModeRelease(mode);}
        const CGSize mm = CGDisplayScreenSize(d);
        printf("display %u id=%u active=%d builtin=%d main=%d bounds=%.0f,%.0f,%.0fx%.0f mirrors=%u inMirrorSet=%d asleep=%d online=%d "
               "pixels=%zux%zu points=%zux%zu hz=%.2f vendor=%u model=%u serial=%u mm=%.0fx%.0f rotation=%.0f unit=%u\n",
               i, d, isActive, CGDisplayIsBuiltin(d), CGDisplayIsMain(d), b.origin.x, b.origin.y, b.size.width, b.size.height,
               CGDisplayMirrorsDisplay(d), CGDisplayIsInMirrorSet(d), CGDisplayIsAsleep(d), CGDisplayIsOnline(d), pw, ph,
               CGDisplayPixelsWide(d), CGDisplayPixelsHigh(d), hz, CGDisplayVendorNumber(d), CGDisplayModelNumber(d), CGDisplaySerialNumber(d),
               mm.width, mm.height, CGDisplayRotation(d), CGDisplayUnitNumber(d));
    }
    // Verdict for the round's readback: two online displays, the second neither main nor mirroring, bounds not overlapping the first.
    int extended = 0;
    if (nOnline >= 2) {
        const CGRect a = CGDisplayBounds(online[0]), c = CGDisplayBounds(online[1]);
        extended = !CGDisplayMirrorsDisplay(online[1]) && !CGDisplayMirrorsDisplay(online[0]) && !CGRectIntersectsRect(a, c) && c.size.width > 0;
    }
    printf("thor-cgdisp verdict online=%u extended=%d\n", nOnline, extended);
    return 0;
}
