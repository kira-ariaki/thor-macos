# Notices

Derived from UniXNU-sheng, commit 70a78800ec3b7a0231007179ac9b112768b72d94, Copyright (c) 2026 UniXNU contributors, BSD-2-Clause-Patent (see LICENSE). Changes for the AYN Thor are under the same licence unless a file says otherwise.

- Files with an SPDX header keep that licence. `package/VideoToolboxProbe.cpp`, `package/ShengQmpDpTables.h` and `package/tests/video_platform.c` are GPL-2.0-only.
- Patches in `patches-external/` follow the licence of the component they change.
- Patches in `patches/` change Apple's open source XNU, which keeps its own licence.
- Drivers under `drivers/` are separate repositories with their own licences. QcaBluetooth is GPL-2.0.
- Ath12kWifi had no licence file on 2026-12-30; the question is open upstream (UniXNU/Ath12kWifi#17). It is a port of Linux ath12k and mac80211. This repository holds only our changes to it, as a patch, and the driver itself is fetched from its own repository. The patch will be removed if its authors object.
