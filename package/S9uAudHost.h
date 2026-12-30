// SPDX-License-Identifier: BSD-2-Clause-Patent
// mic2a (B4b137, mac-gpu/mic1/NOTES.md 17): who may open the microphone's ring. As erhai 189afbc (drivers/soc/audio/AudioDriverHost.h):
// IOAudio2Device::newUserClient in macOS 27.3 refuses a user client unless the opener holds com.apple.private.audio.driver-host (any value
// but missing or false); erhai adds platform code (task_get_platform_binary), since under the development boot policy an entitlement alone
// does not prove an Apple binary. coreaudiod and com.apple.audio.Core-Audio-Driver-Service(.helper) hold it as true (codesign on the Mac build host,
// macOS 26.7.2, 2026-12-14); the HAL plug-in runs inside them. Pure C++ over two callbacks: host-tested by mic2/a/test/test_host.cpp.
#ifndef S9U_AUD_HOST_H
#define S9U_AUD_HOST_H
#define S9U_AUD_HOST_ENTITLEMENT "com.apple.private.audio.driver-host"
struct S9uAudHost {
    bool entitled, platform;
    bool allowed() const { return entitled && platform; }
};
// value: what copyClientEntitlement answered (nullptr none); isFalse: it is kOSBooleanFalse; platform: task_get_platform_binary != 0
inline S9uAudHost s9uAudHostOf(const void *value, bool isFalse, bool platform) {
    return {value != nullptr && !isFalse, platform};
}
#endif
