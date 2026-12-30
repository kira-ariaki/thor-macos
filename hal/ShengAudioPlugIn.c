// SPDX-License-Identifier: BSD-2-Clause-Patent
// The sheng built-in audio device for the iOS audio server: one device with a stereo output stream (the six speakers) and a mono input
// stream (the microphones). Samples move through rings shared with the kernel service ShengAudio (package/ShengAudioAbi.h); the service
// mic2a (B4b137, mac-gpu/mic1/NOTES.md 17): a second device, Microphone (6), with the mono input stream (7) and a fixed data source
// 'imic' (8, erhai 59ae6a5). The Speaker device (2) keeps its own lines; the Microphone's IO asks for input only (never the output).
// feeds the audio DSP. Objects: the plug-in (1), the device (2), the output stream (3), the input stream (4), the output volume (5).
#include <CoreAudio/AudioServerPlugIn.h>
#include <TargetConditionals.h>
#include <CoreFoundation/CoreFoundation.h>
#include <dlfcn.h>
#if __has_feature(ptrauth_calls)
#include <ptrauth.h>
#endif
#include <IOKit/IOKitLib.h>
#include <mach/mach_time.h>
#include <mach/mach.h>
#include <mach/thread_policy.h>
#include <math.h>
#include <stddef.h>
#include <pthread.h>
#include <stdatomic.h>
#include <string.h>
#include <unistd.h>
#include <os/log.h>
#include "ShengAudioAbi.h"
#include "S9uMicHal.h"   // mic2b: the Microphone's counters on the control page (kern.s9u_michal)
#include "ShengAudioVolume.h"
#include "ShengAudioMic.h"

enum {kPlugIn = kAudioObjectPlugInObject, kDevice = 2, kOutStream = 3, kInStream = 4, kVolume = 5, kInVolume = 9, kMute = 10};
enum {kMicDevice = 6, kMicStream = 7, kMicSource = 8};   // mic2a
#define kMicDeviceUID "ShengAudioMicrophone"   /* mic2a */
#define kMicModelUID "ShengAudioMicrophoneModel"   /* mic2a */
static const UInt32 kMicItem = 0x696d6963u;   /* mic2a: 'imic' = kIOAudioSelectorControlSelectionValueInternalMicrophone (erhai 59ae6a5) */
enum {kShengAudioOutputMuted = 1u << 4};   // shared with AudioProbe.cpp in ShengAudioControl::state
#define kPlugInBundleID "org.unixnu.sheng.audio"
#define kDeviceUID "ShengAudioDevice"
#define kModelUID "ShengAudioModel"
static const Float64 kRate = SHENG_AUDIO_RATE;
// The time stamp period must exceed the safety offset plus an IO cycle, or the audio server never runs IO (i543: 8192, no writes).
// Latched once in connectService() from gControl->zero_period_frames so GetZeroTimeStamp() never jumps period mid-stream.
static UInt32 gZeroPeriod = SHENG_AUDIO_RING_FRAMES;
static const UInt32 kSafetyOffset = 5 * SHENG_AUDIO_PERIOD_FRAMES;   /* audio8c */
// The time stamps start at the frame IO started on, as in Apple's sample driver, not on a grid from boot: the audio server took the first
// stamp, up to a period old, for the start, and wrote that much late (least write-ahead -734 frames with a 16384 period, i539; about
// -9700 with 65536, i540 to i542). Sample times stay those of the shared timeline. Playback is smooth this way (i544); i545 went back to
// the grid with a 32768 period and SimpleIIR, and both directions stuttered.
static uint64_t gZeroOrigin, gZeroSeed;
static uint64_t gMicZeroOrigin, gMicZeroSeed;   // mic2a

static AudioServerPlugInHostRef gHost;
static pthread_mutex_t gLock = PTHREAD_MUTEX_INITIALIZER;
static atomic_uint gRefs = 1;
static io_connect_t gConnect;
static ShengAudioControl *gControl;
static int16_t *gOut, *gIn;
static UInt32 gIoUsers;
static UInt32 gMicUsers;   // mic2a: the Microphone device's IO users (StartInput / StopInput only)
static S9uMicHal gMH;   // mic2b: micStartIO / micStopIO / micReadInput / failed Microphone property reads; micHalPub copies it to the page
static _Atomic(Float32) gVolume = 1.0f;   // the volume control's scalar (slider position)
static _Atomic(Float32) gInVolume = SHENG_AUDIO_MIC_DEFAULT_SCALAR;   // microphone input gain scalar (0.75 = 0 dB)
static _Atomic(UInt32) gMuted = 0;   // output mute control (0 = unmuted, 1 = muted)

static void syncMutedState(void) {
    if (!gControl) return;
    if (atomic_load_explicit(&gMuted, memory_order_acquire))
        __atomic_or_fetch(&gControl->state, kShengAudioOutputMuted, __ATOMIC_ACQ_REL);
    else
        __atomic_and_fetch(&gControl->state, ~kShengAudioOutputMuted, __ATOMIC_ACQ_REL);
}

static Float64 gHostTicksPerFrame;
static void setHostClock(void);

// ---- Kernel service ------------------------------------------------------------------------------------------------------------
static int mapType(uint32_t type, void **out) {
    mach_vm_address_t address = 0;
    mach_vm_size_t size = 0;
    if (IOConnectMapMemory64(gConnect, type, mach_task_self(), &address, &size, kIOMapAnywhere) != kIOReturnSuccess) return -1;
    *out = (void *)(uintptr_t)address;
    return 0;
}
static int connectService(void) {
    if (gControl) {
        __atomic_store_n(&gControl->effects_mode, 0, __ATOMIC_RELEASE);
        syncMutedState();
        return 0;
    }
    io_service_t service = IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching(SHENG_AUDIO_CLASS));
    if (!service) return -1;
    kern_return_t kr = IOServiceOpen(service, mach_task_self(), 0, &gConnect);
    IOObjectRelease(service);
    if (kr != KERN_SUCCESS) return -1;
    void *control = NULL, *out = NULL, *in = NULL;
    if (mapType(ShengAudioMemoryControl, &control) || mapType(ShengAudioMemoryOutput, &out)) {
        IOServiceClose(gConnect); gConnect = 0; return -1;
    }
    ShengAudioControl *c = control;
    if (c->magic != SHENG_AUDIO_MAGIC || c->version != SHENG_AUDIO_VERSION) {IOServiceClose(gConnect); gConnect = 0; return -1;}
    (void)mapType(ShengAudioMemoryInput, &in); // input approval is independent of playback
    gOut = out; gIn = in; gControl = c;
    gZeroPeriod = c->zero_period_frames ? c->zero_period_frames : SHENG_AUDIO_RING_FRAMES;
    __atomic_store_n(&c->effects_mode, 0, __ATOMIC_RELEASE);
    syncMutedState();
    gHostTicksPerFrame = (Float64)c->ticks_per_frame_q32 / 4294967296.0;
    setHostClock();
    return 0;
}
static kern_return_t call(uint32_t selector) {return gConnect ? IOConnectCallScalarMethod(gConnect, selector, NULL, 0, NULL, NULL) : KERN_FAILURE;}

// CoreAudio's host clock frequency is a constant of 24 MHz (Apple's timer) that its IO clock and IO thread read directly; this board's timer
// runs at 19.2 MHz, so the audio server's IO cycles came 25 % late (i546), and each recording fell silent from about 1.0 to 1.8 s until its
// clock caught up (i548 to i551; gone with the constant set, i552). AudioGetHostClockFrequency loads it with adrp and ldr d0: the address
// is taken from those two instructions and the service sets the constant (on the shared page it cannot be written from here).
static void setHostClock(void) {
    ShengAudioDiag *diag = (ShengAudioDiag *)((uint8_t *)gControl + SHENG_AUDIO_DIAG_OFFSET);
#if TARGET_OS_OSX
    // macOS keeps the constant in CoreAudio's __TEXT,__const, a code-signed page: rewriting it invalidated the page and the kernel killed
    // the driver service helper (SIGKILL, Code Signature Invalid, macOS run32). The clock difference stays to be handled another way.
    diag->host_clock_result = -2;
    return;
#endif
    // dlsym signs the pointer for an arm64e caller: the code is read through the stripped address and called through the signed one
    // (an arm64 build sees the signature bits only in an arm64e server, and neither reads nor calls through them).
    void *const signed_symbol = dlsym(RTLD_DEFAULT, "AudioGetHostClockFrequency");
#if __has_feature(ptrauth_calls)
    const uintptr_t symbol = (uintptr_t)ptrauth_strip(signed_symbol, ptrauth_key_function_pointer);
    Float64 (*frequency)(void) = (Float64 (*)(void))signed_symbol;
#else
    const uintptr_t symbol = (uintptr_t)signed_symbol & (((uintptr_t)1 << 47) - 1);
    Float64 (*frequency)(void) = (Float64 (*)(void))symbol;
#endif
    if (!symbol) {diag->host_clock_result = -1; return;}
    const uint32_t *code = (const uint32_t *)symbol, adrp = code[0], ldr = code[1];
    if ((adrp & 0x9f000000u) != 0x90000000u || (ldr & 0xffc00000u) != 0xfd400000u || ((ldr >> 5) & 31) != (adrp & 31)) {
        diag->host_clock_result = -1;
        return;
    }
    int64_t page = (int64_t)(((adrp >> 5) & 0x7ffffu) << 2 | ((adrp >> 29) & 3u));
    if (page & (1 << 20)) page -= 1 << 21;
    const uint64_t address = ((uintptr_t)code & ~(uintptr_t)0xfff) + (uint64_t)(page << 12) + ((ldr >> 10) & 0xfffu) * 8;
    const kern_return_t r = IOConnectCallScalarMethod(gConnect, ShengAudioSetHostClock, &address, 1, NULL, NULL);
    diag->host_clock_result = r;
    diag->host_clock = (uint32_t)frequency();
}

// mic2b: the Microphone's counters (S9uMicHal.h) onto the control page; nothing to copy them to before the plug-in is connected (the
// service is published at s9aus, after the audio server loaded the plug-in: then only the os_log lines below carry them)
static void micHalPub(void) {
    if (!gControl) return;
    gMH.magic = S9U_MICHAL_MAGIC;
    volatile uint32_t *pg = (volatile uint32_t *)((uint8_t *)gControl + S9U_MICHAL_OFFSET);
    const volatile uint32_t *src = (const volatile uint32_t *)&gMH;
    for (unsigned i = 0; i < sizeof(S9uMicHal) / sizeof(uint32_t); ++i) pg[i] = src[i];
}
// mic2b: one micStartIO outcome (gLock held). step 0 started; 1 no ShengAudio service; 4 the service is there but open / map failed;
// 2 connected without the page or the input ring; 3 the service refused StartInput. Looking the service up opens nothing.
static void micHalNote(OSStatus r, UInt32 step) {
    if (step == 1) {
        io_service_t sv = IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching(SHENG_AUDIO_CLASS));
        if (sv) {step = 4; IOObjectRelease(sv);}
    }
    gMH.starts += 1;
    if (r) {gMH.start_fail += 1; gMH.last_step = step; if (step == 1 || step == 4) gMH.conn_fail += 1;} else gMH.start_ok += 1;
    gMH.last_r = r;
    micHalPub();
    os_log_error(OS_LOG_DEFAULT, "s9u mic2b hal v1 start r=%d step=%u n=%u ok=%u", (int)r, (unsigned)step, (unsigned)gMH.starts, (unsigned)gMH.start_ok);   // mic2b: rule 31 marker
}
// mic2b: a failed property read of the Microphone (objects 6..8): counted; the first 16 distinct ones logged (selector, scope, error)
static void micPropFail(AudioObjectID o, const AudioObjectPropertyAddress *a, OSStatus r) {
    static UInt64 seen[16];
    static atomic_uint nseen;
    const UInt32 v = a->mSelector, sc = a->mScope;
    gMH.prop_fail += 1; gMH.last_prop_sel = v; gMH.last_prop_obj = (UInt32)o << 24 | (sc >> 24) << 16 | ((UInt32)r & 0xffffu);
    micHalPub();
    const UInt64 key = (UInt64)o << 56 ^ (UInt64)v << 24 ^ sc;
    unsigned n = atomic_load(&nseen);
    for (unsigned i = 0; i < n && i < 16; ++i) if (seen[i] == key) return;
    n = atomic_fetch_add(&nseen, 1);
    if (n >= 16) return;
    seen[n] = key;
    os_log_error(OS_LOG_DEFAULT, "s9u mic2b hal v1 prop o=%u sel=%c%c%c%c scope=%c%c%c%c r=%d n=%u", (unsigned)o, (char)(v >> 24), (char)(v >> 16),
                 (char)(v >> 8), (char)v, (char)(sc >> 24), (char)(sc >> 16), (char)(sc >> 8), (char)sc, (int)r, (unsigned)gMH.prop_fail);   // mic2b
}

// ---- Helpers ---------------------------------------------------------------------------------------------------------------------
static AudioStreamBasicDescription format(UInt32 channels) {
    AudioStreamBasicDescription f = {0};
    f.mSampleRate = kRate;
    f.mFormatID = kAudioFormatLinearPCM;
    f.mFormatFlags = kAudioFormatFlagIsFloat | kAudioFormatFlagsNativeEndian | kAudioFormatFlagIsPacked;
    f.mBytesPerPacket = 4 * channels; f.mFramesPerPacket = 1; f.mBytesPerFrame = 4 * channels;
    f.mChannelsPerFrame = channels; f.mBitsPerChannel = 32;
    return f;
}
#define REPLY(type, value) do { if (inDataSize < sizeof(type)) return kAudioHardwareBadPropertySizeError; *(type *)outData = (value); *outDataSize = sizeof(type); return 0; } while (0)
#define REPLY_STR(text) REPLY(CFStringRef, CFSTR(text))
static UInt32 periodFrames(void) {return gControl && gControl->period_frames ? gControl->period_frames : SHENG_AUDIO_PERIOD_FRAMES;}
#if !TARGET_OS_OSX
static UInt32 latencyFrames(void) {return gControl ? gControl->lead_frames : 2 * periodFrames();}
#endif
static UInt32 outputLatencyFrames(void) {
#if TARGET_OS_OSX
    // On macOS, lead_frames is the ring write-ahead (SafetyOffset); DeviceLatency reports only post-playhead DSP/I2S/DAC delay.
    return periodFrames();
#else
    return latencyFrames();
#endif
}
static UInt32 outputSafetyOffsetFrames(void) {
#if TARGET_OS_OSX
    return kSafetyOffset; // S9U: 2400 even before the service publishes lead_frames
#else
    return latencyFrames() + 2 * periodFrames();
#endif
}
static UInt32 inputLatencyFrames(void) {
#if TARGET_OS_OSX
    return periodFrames();
#else
    return SHENG_AUDIO_MIC_LATENCY_FRAMES;
#endif
}
static UInt32 inputSafetyOffsetFrames(void) {
#if TARGET_OS_OSX
    return gControl && gControl->in_lead_frames ? gControl->in_lead_frames : periodFrames();
#else
    return SHENG_AUDIO_MIC_SAFETY_FRAMES;
#endif
}

// ---- IUnknown --------------------------------------------------------------------------------------------------------------------
static HRESULT QueryInterface(void *self, REFIID uuid, LPVOID *out);
static ULONG AddRef(void *self) {(void)self; return atomic_fetch_add(&gRefs, 1) + 1;}
static ULONG Release(void *self) {(void)self; UInt32 r = atomic_load(&gRefs); if (r) r = atomic_fetch_sub(&gRefs, 1) - 1; return r;}

// Connects at once, so the service sees the audio server load the plug-in; a failure here is retried at the first StartIO.
// The I/O thread runs this image's code and data every cycle. Under memory pressure a page of them that was paged out costs the
// cycle a page-in (the audio server counts it as an overload with "PageFaultsOnIOThread"), so the image's segments stay resident.
// A refused mlock (a sandbox or a limit) changes nothing.
#include <mach-o/dyld.h>
#include <mach-o/loader.h>
#include <sys/mman.h>
static void keepImageResident(void) {
    Dl_info info;
    if (!dladdr((const void *)&keepImageResident, &info) || !info.dli_fbase) return;
    const struct mach_header_64 *header = info.dli_fbase;
    if (header->magic != MH_MAGIC_64) return;
    intptr_t slide = 0;
    const struct load_command *command = (const struct load_command *)(header + 1);
    const struct load_command *first = command;
    for (uint32_t i = 0; i < header->ncmds; ++i, command = (const struct load_command *)((const uint8_t *)command + command->cmdsize)) {
        const struct segment_command_64 *segment = (const struct segment_command_64 *)command;
        if (command->cmd == LC_SEGMENT_64 && !strcmp(segment->segname, "__TEXT")) slide = (intptr_t)header - (intptr_t)segment->vmaddr;
    }
    command = first;
    for (uint32_t i = 0; i < header->ncmds; ++i, command = (const struct load_command *)((const uint8_t *)command + command->cmdsize)) {
        const struct segment_command_64 *segment = (const struct segment_command_64 *)command;
        if (command->cmd != LC_SEGMENT_64 || !segment->vmsize || !strcmp(segment->segname, "__LINKEDIT")) continue;
        (void)mlock((const void *)(uintptr_t)(segment->vmaddr + (uint64_t)slide), (size_t)segment->vmsize);
    }
}
#if TARGET_OS_OSX
// macOS: without the kernel's service (audio off, or not started yet) the plug-in lists no device. A thread looks for it once a second and
// announces the devices when it comes; with the service there at the start, nothing differs.
static _Atomic(int) gListed = 0;
static void *awaitService(void *unused) {
    (void)unused;
    for (;;) {
        sleep(1);
        pthread_mutex_lock(&gLock);
        const int connected = connectService();
        pthread_mutex_unlock(&gLock);
        if (connected) continue;
        atomic_store(&gListed, 1);
        const AudioObjectPropertyAddress changed[2] = {{kAudioPlugInPropertyDeviceList, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain},
                                                       {kAudioObjectPropertyOwnedObjects, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain}};
        gHost->PropertiesChanged(gHost, kPlugIn, 2, changed);
        os_log_error(OS_LOG_DEFAULT, "ShengAudio: service found, devices listed");
        return NULL;
    }
}
#endif
static OSStatus Initialize(AudioServerPlugInDriverRef d, AudioServerPlugInHostRef host) {
    keepImageResident();
    (void)d;
    gHost = host;
    // Retired generic effects never restore the legacy ShengEffectsMode preference.
    pthread_mutex_lock(&gLock);
    const int connected = connectService();
    pthread_mutex_unlock(&gLock);
#if TARGET_OS_OSX
    if (!connected) atomic_store(&gListed, 1);
    else {
        pthread_t thread;
        if (!pthread_create(&thread, NULL, awaitService, NULL)) pthread_detach(thread);
    }
#endif
    os_log_error(OS_LOG_DEFAULT, "ShengAudio: loaded, service %{public}s", connected ? "not connected" : "connected");
    os_log_error(OS_LOG_DEFAULT, "s9u hal v2 split so=%u", (unsigned)kSafetyOffset);   // audio8c: rule 31 marker
    os_log_error(OS_LOG_DEFAULT, "s9u mic2a hal v1 mic dev=%u src=%u", (unsigned)kMicDevice, (unsigned)kMicItem);   // mic2a: rule 31 marker
    os_log_error(OS_LOG_DEFAULT, "s9u mic2b hal v1 diag off=%u size=%u", (unsigned)S9U_MICHAL_OFFSET, (unsigned)sizeof(S9uMicHal));   // mic2b: rule 31 marker
    micHalPub();   // mic2b
    if (gControl) {
        ShengAudioDiag *diag = (ShengAudioDiag *)((uint8_t *)gControl + SHENG_AUDIO_DIAG_OFFSET);
        diag->loads += 1;
        diag->volume_milli = (UInt32)(gVolume * 1000.0f);
    }
    return 0;
}
static OSStatus CreateDevice(AudioServerPlugInDriverRef d, CFDictionaryRef desc, const AudioServerPlugInClientInfo *c, AudioObjectID *o) {(void)d; (void)desc; (void)c; (void)o; return kAudioHardwareUnsupportedOperationError;}
static OSStatus DestroyDevice(AudioServerPlugInDriverRef d, AudioObjectID o) {(void)d; (void)o; return kAudioHardwareUnsupportedOperationError;}
static OSStatus AddDeviceClient(AudioServerPlugInDriverRef d, AudioObjectID o, const AudioServerPlugInClientInfo *c) {(void)d; (void)o; (void)c; return 0;}
static OSStatus RemoveDeviceClient(AudioServerPlugInDriverRef d, AudioObjectID o, const AudioServerPlugInClientInfo *c) {(void)d; (void)o; (void)c; return 0;}
static OSStatus PerformDeviceConfigurationChange(AudioServerPlugInDriverRef d, AudioObjectID o, UInt64 a, void *i) {(void)d; (void)o; (void)a; (void)i; return 0;}
static OSStatus AbortDeviceConfigurationChange(AudioServerPlugInDriverRef d, AudioObjectID o, UInt64 a, void *i) {(void)d; (void)o; (void)a; (void)i; return 0;}

// ---- Properties ------------------------------------------------------------------------------------------------------------------
static Boolean HasProperty(AudioServerPlugInDriverRef d, AudioObjectID o, pid_t pid, const AudioObjectPropertyAddress *a);
static OSStatus GetPropertyDataSize(AudioServerPlugInDriverRef d, AudioObjectID o, pid_t pid, const AudioObjectPropertyAddress *a,
                                    UInt32 qs, const void *q, UInt32 *size);
static OSStatus GetPropertyData(AudioServerPlugInDriverRef d, AudioObjectID o, pid_t pid, const AudioObjectPropertyAddress *a, UInt32 qs,
                                const void *q, UInt32 inDataSize, UInt32 *outDataSize, void *outData);

static void trace(AudioObjectID o, const AudioObjectPropertyAddress *a, UInt32 kind, OSStatus r) {
    if (!gControl) return;
    ShengAudioTrace *tr = (ShengAudioTrace *)((uint8_t *)gControl + SHENG_AUDIO_TRACE_OFFSET);
    const UInt32 info = (UInt32)o << 24 | (a->mScope >> 24) << 16 | kind | (r ? 2u : 0u);
    const UInt32 n = tr->count < SHENG_AUDIO_TRACE_SLOTS ? tr->count : SHENG_AUDIO_TRACE_SLOTS;
    for (UInt32 i = 0; i < n; ++i) if (tr->entry[i][0] == a->mSelector && tr->entry[i][1] == info) return;
    if (n < SHENG_AUDIO_TRACE_SLOTS) {tr->entry[n][0] = a->mSelector; tr->entry[n][1] = info; tr->count = n + 1;}
}

static OSStatus IsPropertySettable(AudioServerPlugInDriverRef d, AudioObjectID o, pid_t pid, const AudioObjectPropertyAddress *a, Boolean *out) {
    (void)d; (void)pid;
    *out = ((o == kVolume || o == kInVolume) && (a->mSelector == kAudioLevelControlPropertyScalarValue || a->mSelector == kAudioLevelControlPropertyDecibelValue)) ||
           (o == kMute && a->mSelector == kAudioBooleanControlPropertyValue) ||
           ((o == kOutStream || o == kInStream) && (a->mSelector == kAudioStreamPropertyVirtualFormat || a->mSelector == kAudioStreamPropertyPhysicalFormat ||
                                                     a->mSelector == kAudioStreamPropertyIsActive)) ||
           (o == kDevice && a->mSelector == kAudioDevicePropertyNominalSampleRate);
    if (o == kMicStream && (a->mSelector == kAudioStreamPropertyVirtualFormat || a->mSelector == kAudioStreamPropertyPhysicalFormat ||   // mic2a
                            a->mSelector == kAudioStreamPropertyIsActive)) *out = true;   // mic2a
    if (o == kMicDevice && a->mSelector == kAudioDevicePropertyNominalSampleRate) *out = true;   // mic2a
    return HasProperty(d, o, pid, a) ? 0 : kAudioHardwareUnknownPropertyError;
}

// Board-specific quiet range and the normalized stock speaker curve. Scalar zero mutes.
static const Float32 kMinDb = SHENG_VOLUME_MIN_DB;
static Float32 toDb(Float32 scalar) { return sheng_volume_to_db(scalar); }
static Float32 toScalar(Float32 db) { return sheng_volume_to_scalar(db); }
static Float32 gain(void) {
    if (atomic_load_explicit(&gMuted, memory_order_acquire)) return 0.0f;
    Float32 v = atomic_load(&gVolume);
    return v <= 0 ? 0 : powf(10.0f, toDb(v) / 20.0f);
}

static OSStatus setProperty(AudioObjectID o, const AudioObjectPropertyAddress *a, UInt32 size, const void *data) {
    if (o == kMicStream && (a->mSelector == kAudioStreamPropertyVirtualFormat || a->mSelector == kAudioStreamPropertyPhysicalFormat)) {   // mic2a
        const AudioStreamBasicDescription *f = data;   // mic2a
        return size >= sizeof *f && f->mSampleRate == kRate && f->mChannelsPerFrame == 1u ? 0 : kAudioDeviceUnsupportedFormatError;   // mic2a
    }   // mic2a
    if (o == kMicDevice && a->mSelector == kAudioDevicePropertyNominalSampleRate)   // mic2a
        return size >= sizeof(Float64) && *(const Float64 *)data == kRate ? 0 : kAudioDeviceUnsupportedFormatError;   // mic2a
    if (o == kMicStream && a->mSelector == kAudioStreamPropertyIsActive) return size >= sizeof(UInt32) ? 0 : kAudioHardwareBadPropertySizeError;   // mic2a
    if (o == kDevice && a->mSelector == SHENG_AUDIO_EFFECTS_PROPERTY) {
        if(size != sizeof(CFPropertyListRef) || !data) return kAudioHardwareBadPropertySizeError;
        CFPropertyListRef value=*(CFPropertyListRef const *)data;
        Float64 raw=-1;
        if(!value || CFGetTypeID(value)!=CFNumberGetTypeID() || !CFNumberGetValue((CFNumberRef)value,kCFNumberFloat64Type,&raw) || raw!=0)
            return kAudioHardwareIllegalOperationError;
        // Advertised read-only; direct legacy zero writes are harmless compatibility no-ops.
        // No storage, notifications or effect activation (including Dolby) is implied.
        return 0;
    }
    if (o == kVolume && size >= sizeof(Float32)) {
        Float32 v = *(const Float32 *)data;
        if (!isfinite(v)) return kAudioHardwareIllegalOperationError;
        if (a->mSelector == kAudioLevelControlPropertyDecibelValue) v = toScalar(v);
        else if (a->mSelector != kAudioLevelControlPropertyScalarValue) return kAudioHardwareUnknownPropertyError;
        gVolume = v < 0 ? 0 : v > 1 ? 1 : v;
        if (gControl) {
            ShengAudioDiag *diag = (ShengAudioDiag *)((uint8_t *)gControl + SHENG_AUDIO_DIAG_OFFSET);
            diag->volume_milli = (UInt32)(gVolume * 1000.0f);
            diag->volume_sets += 1;
        }
        AudioObjectPropertyAddress changed[2] = {{kAudioLevelControlPropertyScalarValue, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain},
                                                 {kAudioLevelControlPropertyDecibelValue, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain}};
        gHost->PropertiesChanged(gHost, kVolume, 2, changed);
        return 0;
    }
    if (o == kMute) {
        if (a->mSelector != kAudioBooleanControlPropertyValue) return kAudioHardwareUnknownPropertyError;
        if (size < sizeof(UInt32) || !data) return kAudioHardwareBadPropertySizeError;
        const UInt32 muted = (*(const UInt32 *)data) ? 1u : 0u;
        const UInt32 prev = atomic_exchange_explicit(&gMuted, muted, memory_order_acq_rel);
        syncMutedState();
        if (prev != muted && gHost) {
            AudioObjectPropertyAddress changed = {kAudioBooleanControlPropertyValue, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain};
            gHost->PropertiesChanged(gHost, kMute, 1, &changed);
        }
        return 0;
    }
    if (o == kInVolume && size >= sizeof(Float32)) {
        Float32 v = *(const Float32 *)data;
        if (a->mSelector == kAudioLevelControlPropertyDecibelValue) v = sheng_mic_db_to_scalar(v);
        else if (a->mSelector != kAudioLevelControlPropertyScalarValue) return kAudioHardwareUnknownPropertyError;
        atomic_store_explicit(&gInVolume, v < 0.0f ? 0.0f : v > 1.0f ? 1.0f : v, memory_order_release);
        AudioObjectPropertyAddress changed[2] = {{kAudioLevelControlPropertyScalarValue, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain},
                                                 {kAudioLevelControlPropertyDecibelValue, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain}};
        gHost->PropertiesChanged(gHost, kInVolume, 2, changed);
        return 0;
    }
    if ((o == kOutStream || o == kInStream) && (a->mSelector == kAudioStreamPropertyVirtualFormat || a->mSelector == kAudioStreamPropertyPhysicalFormat)) {
        const AudioStreamBasicDescription *f = data;
        return size >= sizeof *f && f->mSampleRate == kRate && f->mChannelsPerFrame == (o == kOutStream ? 2u : 1u) ? 0 : kAudioDeviceUnsupportedFormatError;
    }
    if (o == kDevice && a->mSelector == kAudioDevicePropertyNominalSampleRate)
        return size >= sizeof(Float64) && *(const Float64 *)data == kRate ? 0 : kAudioDeviceUnsupportedFormatError;
    // The audio server turns streams it does not use off and on (i530); both streams stay running, so this only acknowledges it.
    if ((o == kOutStream || o == kInStream) && a->mSelector == kAudioStreamPropertyIsActive) return size >= sizeof(UInt32) ? 0 : kAudioHardwareBadPropertySizeError;
    return kAudioHardwareUnknownPropertyError;
}

static OSStatus SetPropertyData(AudioServerPlugInDriverRef d, AudioObjectID o, pid_t pid, const AudioObjectPropertyAddress *a, UInt32 qs,
                                const void *q, UInt32 size, const void *data) {
    (void)d; (void)pid; (void)qs; (void)q;
    const OSStatus r = setProperty(o, a, size, data);
    trace(o, a, 1, r);
    return r;
}

static Boolean HasProperty(AudioServerPlugInDriverRef d, AudioObjectID o, pid_t pid, const AudioObjectPropertyAddress *a) {
    UInt32 size = 0;
    return GetPropertyDataSize(d, o, pid, a, 0, NULL, &size) == 0;
}

static OSStatus GetPropertyDataSize(AudioServerPlugInDriverRef d, AudioObjectID o, pid_t pid, const AudioObjectPropertyAddress *a,
                                    UInt32 qs, const void *q, UInt32 *size) {
    if(o==kDevice && a->mSelector==SHENG_AUDIO_EFFECTS_PROPERTY) {*size=sizeof(CFPropertyListRef);return 0;}
    UInt8 scratch[1024];
    UInt32 written = 0;
    OSStatus r = GetPropertyData(d, o, pid, a, qs, q, sizeof scratch, &written, scratch);
    if (r == 0) *size = written;
    return r;
}

static UInt32 objects(AudioObjectID o, AudioObjectPropertyScope scope, AudioObjectID *list) {
    UInt32 n = 0;
    if (o == kPlugIn) list[n++] = kDevice;
    else if (o == kDevice) {
        if (scope != kAudioObjectPropertyScopeInput) list[n++] = kOutStream;
        if (scope != kAudioObjectPropertyScopeInput) {list[n++] = kVolume; list[n++] = kMute;}
    }
    return n;
}

// mic2a: the Microphone device (6), its input stream (7) and its data source (8). Answers as the Speaker device does where they share a
// meaning; input scope only. kAudioHardwareBadObjectError for any other object (the caller goes on to the Speaker's switch).
static OSStatus micPropertyData(AudioObjectID o, const AudioObjectPropertyAddress *a, UInt32 qs, const void *q, UInt32 inDataSize,
                                UInt32 *outDataSize, void *outData) {
    const AudioObjectPropertySelector s = a->mSelector;
    (void)qs; (void)q;
    if (s == kAudioObjectPropertyCustomPropertyInfoList || (s == 'taps' && o == kMicStream)) {*outDataSize = 0; return 0;}
    switch (o) {
    case kMicDevice:
        switch (s) {
        case kAudioObjectPropertyBaseClass: REPLY(AudioClassID, kAudioObjectClassID);
        case kAudioObjectPropertyClass: REPLY(AudioClassID, kAudioDeviceClassID);
        case kAudioObjectPropertyOwner: REPLY(AudioObjectID, kPlugIn);
        case kAudioObjectPropertyName: REPLY_STR("Microphone");
        case kAudioObjectPropertyManufacturer: REPLY_STR("UniXNU");
        case kAudioDevicePropertyDeviceUID: REPLY_STR(kMicDeviceUID);
        case kAudioDevicePropertyModelUID: REPLY_STR(kMicModelUID);
        case kAudioObjectPropertyModelName: REPLY_STR("Microphone");
        case kAudioObjectPropertySerialNumber: REPLY_STR("0001");
        case kAudioObjectPropertyFirmwareVersion: REPLY_STR("1.0");
        case kAudioObjectPropertyIdentify: REPLY(UInt32, 0);
        case 'accs': REPLY(UInt32, 0);
        case 'auto': REPLY(UInt32, 0);
        case kAudioObjectPropertyElementName: REPLY_STR("");
        case kAudioDevicePropertyConfigurationApplication: REPLY_STR("com.apple.Preferences");
        case kAudioDevicePropertyTransportType: REPLY(UInt32, kAudioDeviceTransportTypeThunderbolt);   // as the Speaker (i529)
        case kAudioDevicePropertyRelatedDevices: REPLY(AudioObjectID, kMicDevice);
        case kAudioDevicePropertyClockDomain: REPLY(UInt32, 0);
        case kAudioDevicePropertyDeviceIsAlive: REPLY(UInt32, 1);
        case kAudioDevicePropertyDeviceIsRunning: REPLY(UInt32, gMicUsers > 0);
        case kAudioDevicePropertyDeviceCanBeDefaultDevice: REPLY(UInt32, a->mScope != kAudioObjectPropertyScopeOutput);
        case kAudioDevicePropertyDeviceCanBeDefaultSystemDevice: REPLY(UInt32, 0);
        case kAudioDevicePropertyLatency: REPLY(UInt32, inputLatencyFrames());
        case kAudioDevicePropertySafetyOffset: REPLY(UInt32, kSafetyOffset);
        case kAudioDevicePropertyNominalSampleRate: REPLY(Float64, kRate);
        case kAudioDevicePropertyAvailableNominalSampleRates: REPLY(AudioValueRange, ((AudioValueRange){kRate, kRate}));
        case kAudioDevicePropertyIsHidden: REPLY(UInt32, 0);
        case kAudioDevicePropertyZeroTimeStampPeriod: REPLY(UInt32, gZeroPeriod);
        case kAudioDevicePropertyClockIsStable: REPLY(UInt32, 1);
        case kAudioDevicePropertyClockAlgorithm: REPLY(UInt32, kAudioDeviceClockAlgorithmRaw);
        case kAudioDevicePropertyPreferredChannelsForStereo: {
            if (inDataSize < 2 * sizeof(UInt32)) return kAudioHardwareBadPropertySizeError;
            ((UInt32 *)outData)[0] = 1; ((UInt32 *)outData)[1] = 1;
            *outDataSize = 2 * sizeof(UInt32); return 0;
        }
        case kAudioDevicePropertyPreferredChannelLayout: {
            const UInt32 bytes = (UInt32)(offsetof(AudioChannelLayout, mChannelDescriptions) + sizeof(AudioChannelDescription));
            if (inDataSize < bytes) return kAudioHardwareBadPropertySizeError;
            AudioChannelLayout *l = outData;
            memset(l, 0, bytes);
            l->mChannelLayoutTag = kAudioChannelLayoutTag_UseChannelDescriptions;
            l->mNumberChannelDescriptions = 1;
            l->mChannelDescriptions[0].mChannelLabel = kAudioChannelLabel_Mono;
            *outDataSize = bytes; return 0;
        }
        case kAudioObjectPropertyOwnedObjects:
        case kAudioDevicePropertyStreams:
        case kAudioObjectPropertyControlList: {
            // input scope (or global): the stream (7) and the data source (8); output scope: nothing
            AudioObjectID list[2]; UInt32 n = 0, out = 0;
            if (a->mScope != kAudioObjectPropertyScopeOutput) {list[n++] = kMicStream; list[n++] = kMicSource;}
            for (UInt32 i = 0; i < n; ++i) {
                if (s == kAudioDevicePropertyStreams && list[i] != kMicStream) continue;
                if (s == kAudioObjectPropertyControlList && list[i] != kMicSource) continue;
                if ((out + 1) * sizeof(AudioObjectID) > inDataSize) break;
                ((AudioObjectID *)outData)[out++] = list[i];
            }
            *outDataSize = out * (UInt32)sizeof(AudioObjectID); return 0;
        }
        // the fixed source on the device too (DictationServices reads the current one; erhai 59ae6a5)
        case 'ssrc': REPLY(UInt32, kMicItem);   // kAudioDevicePropertyDataSource (AudioHardware.h:1313, not in the server plug-in headers)
        case 'ssc#': REPLY(UInt32, kMicItem);   // kAudioDevicePropertyDataSources (AudioHardware.h:1314)
        case 'lscn': {   // kAudioDevicePropertyDataSourceNameForIDCFString (AudioHardware.h:1315)
            if (inDataSize < sizeof(AudioValueTranslation)) return kAudioHardwareBadPropertySizeError;
            AudioValueTranslation *v = outData;
            if (v->mInputDataSize < sizeof(UInt32) || v->mOutputDataSize < sizeof(CFStringRef) || *(const UInt32 *)v->mInputData != kMicItem)
                return kAudioHardwareIllegalOperationError;
            *(CFStringRef *)v->mOutputData = CFSTR("Internal Microphone");
            *outDataSize = sizeof(AudioValueTranslation); return 0;
        }
        default: return kAudioHardwareUnknownPropertyError;
        }
    case kMicStream:
        switch (s) {
        case kAudioObjectPropertyBaseClass: REPLY(AudioClassID, kAudioObjectClassID);
        case kAudioObjectPropertyClass: REPLY(AudioClassID, kAudioStreamClassID);
        case kAudioObjectPropertyOwner: REPLY(AudioObjectID, kMicDevice);
        case kAudioObjectPropertyName: REPLY_STR("Microphone");
        case kAudioObjectPropertyOwnedObjects: *outDataSize = 0; return 0;
        case kAudioStreamPropertyIsActive: REPLY(UInt32, 1);
        case kAudioStreamPropertyDirection: REPLY(UInt32, 1);
        case kAudioStreamPropertyTerminalType: REPLY(UInt32, kAudioStreamTerminalTypeMicrophone);
        case kAudioStreamPropertyStartingChannel: REPLY(UInt32, 1);
        case kAudioStreamPropertyLatency: REPLY(UInt32, 0);
        case kAudioStreamPropertyVirtualFormat:
        case kAudioStreamPropertyPhysicalFormat: REPLY(AudioStreamBasicDescription, format(1));
        case kAudioStreamPropertyAvailableVirtualFormats:
        case kAudioStreamPropertyAvailablePhysicalFormats: {
            AudioStreamRangedDescription r = {format(1), {kRate, kRate}};
            REPLY(AudioStreamRangedDescription, r);
        }
        default: return kAudioHardwareUnknownPropertyError;
        }
    case kMicSource:   // one read-only item, its ID the current value (erhai 59ae6a5 AudioDataSource.h)
        switch (s) {
        case kAudioObjectPropertyBaseClass: REPLY(AudioClassID, kAudioSelectorControlClassID);
        case kAudioObjectPropertyClass: REPLY(AudioClassID, kAudioDataSourceControlClassID);
        case kAudioObjectPropertyOwner: REPLY(AudioObjectID, kMicDevice);
        case kAudioObjectPropertyOwnedObjects: *outDataSize = 0; return 0;
        case kAudioControlPropertyScope: REPLY(AudioObjectPropertyScope, kAudioObjectPropertyScopeInput);
        case kAudioControlPropertyElement: REPLY(AudioObjectPropertyElement, kAudioObjectPropertyElementMain);
        case kAudioSelectorControlPropertyCurrentItem: REPLY(UInt32, kMicItem);
        case kAudioSelectorControlPropertyAvailableItems: REPLY(UInt32, kMicItem);
        case kAudioSelectorControlPropertyItemName: {
            if (qs < sizeof(UInt32) || !q || *(const UInt32 *)q != kMicItem) return kAudioHardwareIllegalOperationError;
            REPLY_STR("Internal Microphone");
        }
        case kAudioSelectorControlPropertyItemKind: REPLY(UInt32, 0);
        default: return kAudioHardwareUnknownPropertyError;
        }
    default:
        return kAudioHardwareBadObjectError;
    }
}

static OSStatus propertyData(AudioObjectID o, const AudioObjectPropertyAddress *a, UInt32 qs, const void *q, UInt32 inDataSize,
                             UInt32 *outDataSize, void *outData) {
    const AudioObjectPropertySelector s = a->mSelector;
    if (o >= kMicDevice && o <= kMicSource) return micPropertyData(o, a, qs, q, inDataSize, outDataSize, outData);   // mic2a
    if (o == kPlugIn && (s == kAudioObjectPropertyOwnedObjects || s == kAudioPlugInPropertyDeviceList)) {   // mic2a: Speaker, then Microphone
#if TARGET_OS_OSX
        if (!atomic_load(&gListed)) {*outDataSize = 0; return 0;}
#endif
        const UInt32 n = inDataSize / (UInt32)sizeof(AudioObjectID) < 2 ? inDataSize / (UInt32)sizeof(AudioObjectID) : 2;   // mic2a
        if (n > 0) ((AudioObjectID *)outData)[0] = kDevice;   // mic2a
        if (n > 1) ((AudioObjectID *)outData)[1] = kMicDevice;   // mic2a
        *outDataSize = n * (UInt32)sizeof(AudioObjectID); return 0;   // mic2a
    }   // mic2a
    if (o == kPlugIn && s == kAudioPlugInPropertyTranslateUIDToDevice) {   // mic2a: the Microphone's UID; the Speaker's below as before
        CFStringRef uid = qs >= sizeof(CFStringRef) ? *(const CFStringRef *)q : NULL;   // mic2a
        if (uid && CFStringCompare(uid, CFSTR(kMicDeviceUID), 0) == kCFCompareEqualTo) REPLY(AudioObjectID, kMicDevice);   // mic2a
    }   // mic2a
    if(o==kDevice && s==SHENG_AUDIO_EFFECTS_PROPERTY) {
        if(inDataSize<sizeof(CFPropertyListRef))return kAudioHardwareBadPropertySizeError;
        int mode=0; // Only the retired generic effects' bypass state; no Dolby capability claim.
        CFNumberRef value=CFNumberCreate(NULL,kCFNumberIntType,&mode);
        if(!value)return kAudioHardwareUnspecifiedError;
        *(CFPropertyListRef *)outData=value;*outDataSize=sizeof value;return 0;
    }
    if(o==kDevice && s==kAudioObjectPropertyCustomPropertyInfoList) {
        if(inDataSize < sizeof(AudioServerPlugInCustomPropertyInfo))return kAudioHardwareBadPropertySizeError;
        *(AudioServerPlugInCustomPropertyInfo *)outData=(AudioServerPlugInCustomPropertyInfo){SHENG_AUDIO_EFFECTS_PROPERTY,kAudioServerPlugInCustomPropertyDataTypeCFPropertyList,kAudioServerPlugInCustomPropertyDataTypeNone};
        *outDataSize=sizeof(AudioServerPlugInCustomPropertyInfo);return 0;
    }
    // Lists every object answers, empty here: custom properties ('cust'), and on the plug-in its boxes and clock devices. The audio
    // server's device manager reads them for each new device and drops a device whose answer is an unknown-property error (i525).
    if (o <= kMute && (s == kAudioObjectPropertyCustomPropertyInfoList || ((s == kAudioPlugInPropertyBoxList ||
        s == kAudioPlugInPropertyClockDeviceList) && o == kPlugIn) || ((s == 'taps') && (o == kOutStream || o == kInStream)))) {
        *outDataSize = 0;
        return 0;
    }
    switch (o) {
    case kPlugIn:
        switch (s) {
        case kAudioObjectPropertyBaseClass: REPLY(AudioClassID, kAudioObjectClassID);
        case kAudioObjectPropertyClass: REPLY(AudioClassID, kAudioPlugInClassID);
        case kAudioObjectPropertyOwner: REPLY(AudioObjectID, kAudioObjectUnknown);
        case kAudioObjectPropertyManufacturer: REPLY_STR("UniXNU");
        case kAudioObjectPropertyOwnedObjects:
        case kAudioPlugInPropertyDeviceList: {
            if (inDataSize < sizeof(AudioObjectID)) {*outDataSize = 0; return 0;}
            ((AudioObjectID *)outData)[0] = kDevice; *outDataSize = sizeof(AudioObjectID); return 0;
        }
        case kAudioPlugInPropertyTranslateUIDToDevice: {
            CFStringRef uid = qs >= sizeof(CFStringRef) ? *(const CFStringRef *)q : NULL;
            REPLY(AudioObjectID, uid && CFStringCompare(uid, CFSTR(kDeviceUID), 0) == kCFCompareEqualTo ? kDevice : kAudioObjectUnknown);
        }
        case kAudioPlugInPropertyResourceBundle: REPLY_STR("");
        default: return kAudioHardwareUnknownPropertyError;
        }
    case kDevice:
        switch (s) {
        case kAudioObjectPropertyBaseClass: REPLY(AudioClassID, kAudioObjectClassID);
        case kAudioObjectPropertyClass: REPLY(AudioClassID, kAudioDeviceClassID);
        case kAudioObjectPropertyOwner: REPLY(AudioObjectID, kPlugIn);
        case kAudioObjectPropertyName: REPLY_STR("Speaker");
        case kAudioObjectPropertyManufacturer: REPLY_STR("UniXNU");
        case kAudioDevicePropertyDeviceUID: REPLY_STR(kDeviceUID);
        case kAudioDevicePropertyModelUID: REPLY_STR(kModelUID);
        case kAudioObjectPropertyModelName: REPLY_STR("Speaker");
        case kAudioObjectPropertySerialNumber: REPLY_STR("0001");
        case kAudioObjectPropertyFirmwareVersion: REPLY_STR("1.0");
        case kAudioObjectPropertyIdentify: REPLY(UInt32, 0);
        // Private device properties the audio server reads for each new device (i526: 'accs' and 'auto' were its last unanswered ones).
        case 'accs': REPLY(UInt32, 0);
        case 'auto': REPLY(UInt32, 0);
        case kAudioObjectPropertyElementName: REPLY_STR("");
        case kAudioDevicePropertyConfigurationApplication: REPLY_STR("com.apple.Preferences");
        // Thunderbolt: the audio server's routing layer makes a device of this transport a driver device with one output and one input
        // port of its own. Built-in devices are only used through Apple's port descriptions, and a USB device must carry a USB location
        // ('lcID') that the HAL does not take from a plug-in (i529).
        case kAudioDevicePropertyTransportType: REPLY(UInt32, kAudioDeviceTransportTypeThunderbolt);
        case kAudioDevicePropertyRelatedDevices: REPLY(AudioObjectID, kDevice);
        case kAudioDevicePropertyClockDomain: REPLY(UInt32, 0);
        case kAudioDevicePropertyDeviceIsAlive: REPLY(UInt32, 1);
        case kAudioDevicePropertyDeviceIsRunning: REPLY(UInt32, gIoUsers > 0);
        case kAudioDevicePropertyDeviceCanBeDefaultDevice: REPLY(UInt32, 1);
        case kAudioDevicePropertyDeviceCanBeDefaultSystemDevice: REPLY(UInt32, 1);
        case kAudioDevicePropertyLatency:
            REPLY(UInt32, a->mScope == kAudioObjectPropertyScopeInput ? inputLatencyFrames() : outputLatencyFrames());
        // SafetyOffset is the ring-buffer lead/lag margin the audio server needs around the shared timeline; input and output
        // scopes are reported separately so DAWs do not double-count output ring lead as both latency and safety offset.
        case kAudioDevicePropertySafetyOffset:
            REPLY(UInt32, a->mScope == kAudioObjectPropertyScopeInput ? inputSafetyOffsetFrames() : outputSafetyOffsetFrames());
        case kAudioDevicePropertyNominalSampleRate: REPLY(Float64, kRate);
        case kAudioDevicePropertyAvailableNominalSampleRates: REPLY(AudioValueRange, ((AudioValueRange){kRate, kRate}));
        case kAudioDevicePropertyIsHidden: REPLY(UInt32, 0);
        case kAudioDevicePropertyZeroTimeStampPeriod: REPLY(UInt32, gZeroPeriod);
        case kAudioDevicePropertyClockIsStable: REPLY(UInt32, 1);
        // Raw: the zero time stamps are exact (one host clock), so smoothing only delays the audio server's view of them.
        case kAudioDevicePropertyClockAlgorithm: REPLY(UInt32, kAudioDeviceClockAlgorithmRaw);
        case kAudioDevicePropertyPreferredChannelsForStereo: {
            if (inDataSize < 2 * sizeof(UInt32)) return kAudioHardwareBadPropertySizeError;
            ((UInt32 *)outData)[0] = 1; ((UInt32 *)outData)[1] = a->mScope == kAudioObjectPropertyScopeInput ? 1 : 2;
            *outDataSize = 2 * sizeof(UInt32); return 0;
        }
        case kAudioDevicePropertyPreferredChannelLayout: {
            const UInt32 channels = a->mScope == kAudioObjectPropertyScopeInput ? 1 : 2;
            const UInt32 bytes = (UInt32)(offsetof(AudioChannelLayout, mChannelDescriptions) + channels * sizeof(AudioChannelDescription));
            if (inDataSize < bytes) return kAudioHardwareBadPropertySizeError;
            AudioChannelLayout *l = outData;
            memset(l, 0, bytes);
            l->mChannelLayoutTag = kAudioChannelLayoutTag_UseChannelDescriptions;
            l->mNumberChannelDescriptions = channels;
            l->mChannelDescriptions[0].mChannelLabel = channels == 1 ? kAudioChannelLabel_Mono : kAudioChannelLabel_Left;
            if (channels == 2) l->mChannelDescriptions[1].mChannelLabel = kAudioChannelLabel_Right;
            *outDataSize = bytes; return 0;
        }
        case kAudioObjectPropertyOwnedObjects:
        case kAudioDevicePropertyStreams:
        case kAudioObjectPropertyControlList: {
            AudioObjectID list[5];
            UInt32 n = objects(kDevice, a->mScope, list), out = 0;
            for (UInt32 i = 0; i < n; ++i) {
                const Boolean isControl = list[i] == kVolume || list[i] == kMute || list[i] == kInVolume;
                if (s == kAudioDevicePropertyStreams && isControl) continue;
                if (s == kAudioObjectPropertyControlList && !isControl) continue;
                if ((out + 1) * sizeof(AudioObjectID) > inDataSize) break;
                ((AudioObjectID *)outData)[out++] = list[i];
            }
            *outDataSize = out * (UInt32)sizeof(AudioObjectID); return 0;
        }
        default: return kAudioHardwareUnknownPropertyError;
        }
    case kOutStream:
    case kInStream: {
        const UInt32 channels = o == kOutStream ? 2 : 1;
        switch (s) {
        case kAudioObjectPropertyBaseClass: REPLY(AudioClassID, kAudioObjectClassID);
        case kAudioObjectPropertyClass: REPLY(AudioClassID, kAudioStreamClassID);
        case kAudioObjectPropertyOwner: REPLY(AudioObjectID, kDevice);
        case kAudioObjectPropertyName: if (o == kOutStream) REPLY_STR("Speaker"); REPLY_STR("Microphone");
        case kAudioObjectPropertyOwnedObjects: *outDataSize = 0; return 0;
        case kAudioStreamPropertyIsActive: REPLY(UInt32, 1);
        case kAudioStreamPropertyDirection: REPLY(UInt32, o == kInStream);
        case kAudioStreamPropertyTerminalType: REPLY(UInt32, o == kOutStream ? kAudioStreamTerminalTypeSpeaker : kAudioStreamTerminalTypeMicrophone);
        case kAudioStreamPropertyStartingChannel: REPLY(UInt32, 1);
        case kAudioStreamPropertyLatency: REPLY(UInt32, 0);
        case kAudioStreamPropertyVirtualFormat:
        case kAudioStreamPropertyPhysicalFormat: REPLY(AudioStreamBasicDescription, format(channels));
        case kAudioStreamPropertyAvailableVirtualFormats:
        case kAudioStreamPropertyAvailablePhysicalFormats: {
            AudioStreamRangedDescription r = {format(channels), {kRate, kRate}};
            REPLY(AudioStreamRangedDescription, r);
        }
        default: return kAudioHardwareUnknownPropertyError;
        }
    }
    case kVolume:
        switch (s) {
        case kAudioObjectPropertyBaseClass: REPLY(AudioClassID, kAudioLevelControlClassID);
        case kAudioObjectPropertyClass: REPLY(AudioClassID, kAudioVolumeControlClassID);
        case kAudioObjectPropertyOwner: REPLY(AudioObjectID, kDevice);
        case kAudioObjectPropertyOwnedObjects: *outDataSize = 0; return 0;
        case kAudioControlPropertyScope: REPLY(AudioObjectPropertyScope, kAudioObjectPropertyScopeOutput);
        case kAudioControlPropertyElement: REPLY(AudioObjectPropertyElement, kAudioObjectPropertyElementMain);
        case kAudioLevelControlPropertyScalarValue: REPLY(Float32, gVolume);
        case kAudioLevelControlPropertyDecibelValue: REPLY(Float32, toDb(gVolume));
        case kAudioLevelControlPropertyDecibelRange: REPLY(AudioValueRange, ((AudioValueRange){kMinDb, 0.0}));
        case kAudioLevelControlPropertyConvertScalarToDecibels:
            if (inDataSize < sizeof(Float32)) return kAudioHardwareBadPropertySizeError;
            *(Float32 *)outData = toDb(*(Float32 *)outData); *outDataSize = sizeof(Float32); return 0;
        case kAudioLevelControlPropertyConvertDecibelsToScalar:
            if (inDataSize < sizeof(Float32)) return kAudioHardwareBadPropertySizeError;
            *(Float32 *)outData = toScalar(*(Float32 *)outData); *outDataSize = sizeof(Float32); return 0;
        default: return kAudioHardwareUnknownPropertyError;
        }
    case kMute:
        switch (s) {
        case kAudioObjectPropertyBaseClass: REPLY(AudioClassID, kAudioBooleanControlClassID);
        case kAudioObjectPropertyClass: REPLY(AudioClassID, kAudioMuteControlClassID);
        case kAudioObjectPropertyOwner: REPLY(AudioObjectID, kDevice);
        case kAudioObjectPropertyOwnedObjects: *outDataSize = 0; return 0;
        case kAudioControlPropertyScope: REPLY(AudioObjectPropertyScope, kAudioObjectPropertyScopeOutput);
        case kAudioControlPropertyElement: REPLY(AudioObjectPropertyElement, kAudioObjectPropertyElementMain);
        case kAudioBooleanControlPropertyValue: REPLY(UInt32, atomic_load_explicit(&gMuted, memory_order_acquire));
        default: return kAudioHardwareUnknownPropertyError;
        }
    case kInVolume: {
        const Float32 cur = atomic_load_explicit(&gInVolume, memory_order_acquire);
        switch (s) {
        case kAudioObjectPropertyBaseClass: REPLY(AudioClassID, kAudioLevelControlClassID);
        case kAudioObjectPropertyClass: REPLY(AudioClassID, kAudioVolumeControlClassID);
        case kAudioObjectPropertyOwner: REPLY(AudioObjectID, kDevice);
        case kAudioObjectPropertyOwnedObjects: *outDataSize = 0; return 0;
        case kAudioControlPropertyScope: REPLY(AudioObjectPropertyScope, kAudioObjectPropertyScopeInput);
        case kAudioControlPropertyElement: REPLY(AudioObjectPropertyElement, kAudioObjectPropertyElementMain);
        case kAudioLevelControlPropertyScalarValue: REPLY(Float32, cur);
        case kAudioLevelControlPropertyDecibelValue: REPLY(Float32, sheng_mic_volume_to_db(cur));
        case kAudioLevelControlPropertyDecibelRange: REPLY(AudioValueRange, ((AudioValueRange){SHENG_AUDIO_MIC_MIN_DB, SHENG_AUDIO_MIC_MAX_DB}));
        case kAudioLevelControlPropertyConvertScalarToDecibels:
            if (inDataSize < sizeof(Float32)) return kAudioHardwareBadPropertySizeError;
            *(Float32 *)outData = sheng_mic_volume_to_db(*(Float32 *)outData); *outDataSize = sizeof(Float32); return 0;
        case kAudioLevelControlPropertyConvertDecibelsToScalar:
            if (inDataSize < sizeof(Float32)) return kAudioHardwareBadPropertySizeError;
            *(Float32 *)outData = sheng_mic_db_to_scalar(*(Float32 *)outData); *outDataSize = sizeof(Float32); return 0;
        default: return kAudioHardwareUnknownPropertyError;
        }
    }
    default:
        return kAudioHardwareBadObjectError;
    }
}

// Every property the audio server asks for and the plug-in does not answer is logged once (object, selector, scope), so a client that
// drops the device after an unknown-property error names what it wanted.
static OSStatus GetPropertyData(AudioServerPlugInDriverRef d, AudioObjectID o, pid_t pid, const AudioObjectPropertyAddress *a, UInt32 qs,
                                const void *q, UInt32 inDataSize, UInt32 *outDataSize, void *outData) {
    (void)d;
    const OSStatus r = propertyData(o, a, qs, q, inDataSize, outDataSize, outData);
    trace(o, a, 0, r);
    if (r && o >= kMicDevice && o <= kMicSource) micPropFail(o, a, r);   // mic2b
    if (r == kAudioHardwareUnknownPropertyError) {
        static UInt64 seen[128];
        static atomic_uint count;
        const UInt64 key = (UInt64)o << 56 ^ (UInt64)a->mSelector << 24 ^ a->mScope;
        unsigned n = atomic_load(&count);
        for (unsigned i = 0; i < n && i < 128; ++i) if (seen[i] == key) return r;
        n = atomic_fetch_add(&count, 1);
        if (n < 128) seen[n] = key;
        const UInt32 v = a->mSelector, sc = a->mScope;
        if (gControl && n < SHENG_AUDIO_DIAG_SLOTS) {
            ShengAudioDiag *diag = (ShengAudioDiag *)((uint8_t *)gControl + SHENG_AUDIO_DIAG_OFFSET);
            diag->selector[n] = v;
            diag->where[n] = (UInt32)o << 24 | (sc >> 24);
            diag->count = n + 1;
        }
        os_log_error(OS_LOG_DEFAULT, "ShengAudio: unknown property object %u selector '%c%c%c%c' scope '%c%c%c%c' element %u pid %d", o,
               (char)(v >> 24), (char)(v >> 16), (char)(v >> 8), (char)v, (char)(sc >> 24), (char)(sc >> 16), (char)(sc >> 8), (char)sc,
               a->mElement, pid);
    }
    return r;
}

// ---- The audio server's view of the device ---------------------------------------------------------------------------------------
// The routing layer of the audio server (VirtualAudio.plugin, in the same process) drops the device after a 'who?' error that never
// reaches this plug-in (i528). Its HAL calls and C++ throws are rebound here through its symbol pointers: every failing call (object,
// selector, scope, status) and every throw (the thrower's offset in the image, the exception's first word) is logged once and added to the
// trace with kind 4 (call) or 8 (throw, the offset in place of the selector).
#include <dlfcn.h>
#include <mach/mach.h>
#include <mach-o/dyld.h>
#include <mach-o/loader.h>
#include <mach-o/nlist.h>
#include <sys/mman.h>
static OSStatus (*gRealGet)(AudioObjectID, const AudioObjectPropertyAddress *, UInt32, const void *, UInt32 *, void *);
static OSStatus (*gRealGetSize)(AudioObjectID, const AudioObjectPropertyAddress *, UInt32, const void *, UInt32 *);
static Boolean (*gRealHas)(AudioObjectID, const AudioObjectPropertyAddress *);
static void (*gRealThrow)(void *, void *, void (*)(void *));
static uintptr_t gVaBase;

static void noteCall(AudioObjectID o, const AudioObjectPropertyAddress *a, OSStatus r, const char *what) {
    const AudioObjectPropertyAddress t = {a->mSelector, a->mScope, 0};
    if (!gControl) return;
    ShengAudioTrace *tr = (ShengAudioTrace *)((uint8_t *)gControl + SHENG_AUDIO_TRACE_OFFSET);
    const UInt32 before = tr->count;
    trace(o & 0xff, &t, 4, r ? r : 1);
    if (tr->count == before) return;
    const UInt32 v = a->mSelector, sc = a->mScope;
    os_log_error(OS_LOG_DEFAULT, "ShengAudio: va %{public}s object %u '%c%c%c%c' scope '%c%c%c%c' element %u status %d", what, o,
                 (char)(v >> 24), (char)(v >> 16), (char)(v >> 8), (char)v, (char)(sc >> 24), (char)(sc >> 16), (char)(sc >> 8), (char)sc,
                 a->mElement, (int)r);
}
static OSStatus hookGet(AudioObjectID o, const AudioObjectPropertyAddress *a, UInt32 qs, const void *q, UInt32 *size, void *data) {
    const OSStatus r = gRealGet(o, a, qs, q, size, data);
    if (r && o) noteCall(o, a, r, "get");
    return r;
}
static OSStatus hookGetSize(AudioObjectID o, const AudioObjectPropertyAddress *a, UInt32 qs, const void *q, UInt32 *size) {
    const OSStatus r = gRealGetSize(o, a, qs, q, size);
    if (r && o) noteCall(o, a, r, "size");
    return r;
}
static Boolean hookHas(AudioObjectID o, const AudioObjectPropertyAddress *a) {
    const Boolean r = gRealHas(o, a);
    if (!r && o) noteCall(o, a, 0, "has");
    return r;
}
static void hookThrow(void *thrown, void *type, void (*destroy)(void *)) {
    const uintptr_t at = (uintptr_t)__builtin_return_address(0) - gVaBase;
    const UInt32 first = thrown ? *(const UInt32 *)thrown : 0;
    const char *name = type ? ((const char *const *)type)[1] : "";
    if (gControl) {
        const AudioObjectPropertyAddress t = {(UInt32)at, kAudioObjectPropertyScopeGlobal, 0};
        trace(0, &t, 8, (OSStatus)(first | 1));
    }
    os_log_error(OS_LOG_DEFAULT, "ShengAudio: va throw at 0x%lx type %{public}s first 0x%08x", (unsigned long)at, name, first);
    __attribute__((musttail)) return gRealThrow(thrown, type, destroy);
}

// Rebinds the named imports of one image: its non-lazy and lazy symbol pointer sections, through the indirect symbol table.
static void rebind(const struct mach_header_64 *h, intptr_t slide) {
    const struct load_command *lc = (const void *)(h + 1);
    const struct segment_command_64 *linkedit = NULL;
    const struct symtab_command *symtab = NULL;
    const struct dysymtab_command *dysymtab = NULL;
    for (uint32_t i = 0; i < h->ncmds; ++i, lc = (const void *)((const uint8_t *)lc + lc->cmdsize)) {
        if (lc->cmd == LC_SEGMENT_64 && !strcmp(((const struct segment_command_64 *)lc)->segname, SEG_LINKEDIT)) linkedit = (const void *)lc;
        else if (lc->cmd == LC_SYMTAB) symtab = (const void *)lc;
        else if (lc->cmd == LC_DYSYMTAB) dysymtab = (const void *)lc;
    }
    if (!linkedit || !symtab || !dysymtab) return;
    const uintptr_t base = (uintptr_t)slide + linkedit->vmaddr - linkedit->fileoff;
    const struct nlist_64 *syms = (const void *)(base + symtab->symoff);
    const char *strs = (const char *)(base + symtab->stroff);
    const uint32_t *indirect = (const void *)(base + dysymtab->indirectsymoff);
    static const char *const names[] = {"_AudioObjectGetPropertyData", "_AudioObjectGetPropertyDataSize", "_AudioObjectHasProperty", "___cxa_throw"};
    void *const hooks[] = {(void *)hookGet, (void *)hookGetSize, (void *)hookHas, (void *)hookThrow};
    void **const reals[] = {(void **)&gRealGet, (void **)&gRealGetSize, (void **)&gRealHas, (void **)&gRealThrow};
    lc = (const void *)(h + 1);
    for (uint32_t i = 0; i < h->ncmds; ++i, lc = (const void *)((const uint8_t *)lc + lc->cmdsize)) {
        if (lc->cmd != LC_SEGMENT_64) continue;
        const struct segment_command_64 *seg = (const void *)lc;
        const struct section_64 *sect = (const void *)(seg + 1);
        for (uint32_t s = 0; s < seg->nsects; ++s, ++sect) {
            const uint32_t type = sect->flags & SECTION_TYPE;
            if (type != S_NON_LAZY_SYMBOL_POINTERS && type != S_LAZY_SYMBOL_POINTERS) continue;
            void **slots = (void **)((uintptr_t)slide + sect->addr);
            for (uint64_t k = 0; k < sect->size / sizeof(void *); ++k) {
                const uint32_t index = indirect[sect->reserved1 + k];
                if (index & (INDIRECT_SYMBOL_ABS | INDIRECT_SYMBOL_LOCAL)) continue;
                const char *name = strs + syms[index].n_un.n_strx;
                for (unsigned n = 0; n < 4; ++n) {
                    if (strcmp(name, names[n]) || slots[k] == hooks[n]) continue;
                    const uintptr_t page = (uintptr_t)&slots[k] & ~(uintptr_t)(getpagesize() - 1);
                    if (mprotect((void *)page, (size_t)getpagesize(), PROT_READ | PROT_WRITE) &&
                        vm_protect(mach_task_self(), page, (vm_size_t)getpagesize(), false, VM_PROT_READ | VM_PROT_WRITE | VM_PROT_COPY)) {
                        os_log_error(OS_LOG_DEFAULT, "ShengAudio: va rebind %{public}s failed", name);
                        continue;
                    }
                    if (!*reals[n]) *reals[n] = slots[k];
                    slots[k] = hooks[n];
                    os_log_error(OS_LOG_DEFAULT, "ShengAudio: va rebind %{public}s", name);
                }
            }
        }
    }
}
__attribute__((unused)) static void imageAdded(const struct mach_header *h, intptr_t slide) {
    Dl_info info;
    if (h->magic != MH_MAGIC_64 || !dladdr(h, &info) || !info.dli_fname || !strstr(info.dli_fname, "VirtualAudio.plugin/")) return;
    gVaBase = (uintptr_t)h;
    rebind((const struct mach_header_64 *)h, slide);
}
// arm64e (iPadOS 27's server): the symbol pointers are authenticated with their slot address, so a plain rebind faults; the trace is off.
#if !__has_feature(ptrauth_calls)
__attribute__((constructor)) static void watchAudioServer(void) {_dyld_register_func_for_add_image(imageAdded);}
#endif

// ---- IO ----------------------------------------------------------------------------------------------------------------------------
// mic2a: the Microphone's IO. Input only: StartInput on the first user, StopInput on the last; ShengAudioStartOutput / StopOutput are
// never called from here (static gate: test/halgate.py), so recording never powers the amplifiers.
static OSStatus micStartIO(void) {
    pthread_mutex_lock(&gLock);
    OSStatus r = 0;
    if (gMicUsers == 0) {
        if (connectService()) r = kAudioHardwareNotRunningError;
        else if (!gControl || !gIn) r = kAudioHardwareNotRunningError;
        else if (call(ShengAudioStartInput) != KERN_SUCCESS) r = kAudioHardwareNotRunningError;
        else {
            const uint64_t host = mach_absolute_time(), anchor = gControl->in_anchor_host;
            gMicZeroOrigin = host > anchor ? (uint64_t)((Float64)(host - anchor) / gHostTicksPerFrame) : 0;
            gMicZeroSeed++;
        }
    }
    micHalNote(r, r ? (!gControl ? 1u : !gIn ? 2u : 3u) : 0u);   // mic2b
    if (!r) gMicUsers++;
    pthread_mutex_unlock(&gLock);
    return r;
}
static OSStatus micStopIO(void) {
    pthread_mutex_lock(&gLock);
    gMH.stops += 1; micHalPub();   // mic2b
    if (gMicUsers && --gMicUsers == 0) call(ShengAudioStopInput);
    pthread_mutex_unlock(&gLock);
    return 0;
}
// mic2a: the Microphone's zero time stamps: the same timeline (one anchor for the boot), its own origin and seed (gControl checked by the caller)
static OSStatus micZeroTimeStamp(Float64 *sampleTime, UInt64 *hostTime, UInt64 *seed) {
    const uint64_t now = mach_absolute_time(), anchor = gControl->in_anchor_host;
    const Float64 period = gHostTicksPerFrame * gZeroPeriod;
    const uint64_t origin = anchor + (uint64_t)((Float64)gMicZeroOrigin * gHostTicksPerFrame);
    const uint64_t wraps = now > origin ? (uint64_t)((Float64)(now - origin) / period) : 0;
    *sampleTime = (Float64)(gMicZeroOrigin + wraps * gZeroPeriod);
    *hostTime = origin + (uint64_t)((Float64)wraps * period);
    *seed = 1 + gMicZeroSeed;
    return 0;
}
// mic2a: the Microphone does ReadInput only
static OSStatus micWillDo(UInt32 op, Boolean *will, Boolean *inPlace) {
    *will = op == kAudioServerPlugInIOOperationReadInput; *inPlace = true;
    return 0;
}
static OSStatus StartIO(AudioServerPlugInDriverRef d, AudioObjectID o, UInt32 client) {
    (void)d; (void)client;
    if (o == kMicDevice) return micStartIO();   // mic2a
    if (o != kDevice) return kAudioHardwareBadObjectError;
    pthread_mutex_lock(&gLock);
    OSStatus r = 0;
    if (gIoUsers == 0) {
        if (connectService()) r = kAudioHardwareNotRunningError;
        else if (!gControl) r = kAudioHardwareNotRunningError;
        else {
            setHostClock();   // again: the shared page may have been read back from disk since
            if (call(ShengAudioStartOutput) != KERN_SUCCESS) r = kAudioHardwareNotRunningError;
            else {
                const uint64_t host = mach_absolute_time(), anchor = gControl->out_anchor_host;
                gZeroOrigin = host > anchor ? (uint64_t)((Float64)(host - anchor) / gHostTicksPerFrame) : 0;
                gZeroSeed++;
            }
        }
    }
    if (!r) gIoUsers++;
    pthread_mutex_unlock(&gLock);
    return r;
}
static OSStatus StopIO(AudioServerPlugInDriverRef d, AudioObjectID o, UInt32 client) {
    (void)d; (void)client;
    if (o == kMicDevice) return micStopIO();   // mic2a
    if (o != kDevice) return kAudioHardwareBadObjectError;
    pthread_mutex_lock(&gLock);
    if (gIoUsers && --gIoUsers == 0) call(ShengAudioStopOutput);
    pthread_mutex_unlock(&gLock);
    return 0;
}
static OSStatus GetZeroTimeStamp(AudioServerPlugInDriverRef d, AudioObjectID o, UInt32 client, Float64 *sampleTime, UInt64 *hostTime, UInt64 *seed) {
    (void)d; (void)o; (void)client;
    if (!gControl) return kAudioHardwareNotRunningError;
    if (o == kMicDevice) return micZeroTimeStamp(sampleTime, hostTime, seed);   // mic2a
    uint32_t seq;
    uint64_t anchor;
    do {seq = gControl->out_seq; anchor = gControl->out_anchor_host;} while ((seq & 1) || seq != gControl->out_seq);
    const uint64_t now = mach_absolute_time();
    const Float64 period = gHostTicksPerFrame * gZeroPeriod;
    const uint64_t origin = anchor + (uint64_t)((Float64)gZeroOrigin * gHostTicksPerFrame);
    const uint64_t wraps = now > origin ? (uint64_t)((Float64)(now - origin) / period) : 0;
    *sampleTime = (Float64)(gZeroOrigin + wraps * gZeroPeriod);
    *hostTime = origin + (uint64_t)((Float64)wraps * period);
    *seed = 1 + seq / 2 + gZeroSeed;
    return 0;
}
static OSStatus WillDoIOOperation(AudioServerPlugInDriverRef d, AudioObjectID o, UInt32 client, UInt32 op, Boolean *will, Boolean *inPlace) {
    (void)d; (void)o; (void)client;
    if (o == kMicDevice) return micWillDo(op, will, inPlace);   // mic2a
    *will = op == kAudioServerPlugInIOOperationWriteMix;   // audio8c: output only
    *inPlace = true;
    return 0;
}
static OSStatus BeginIOOperation(AudioServerPlugInDriverRef d, AudioObjectID o, UInt32 client, UInt32 op, UInt32 frames, const AudioServerPlugInIOCycleInfo *info) {
    (void)d; (void)o; (void)client; (void)op; (void)frames; (void)info; return 0;
}
// Records how the audio server schedules its IO thread (i545: 98 gaps of more than 160 ms between IO cycles).
static void noteThread(ShengAudioDiag *diag) {
    const thread_act_t self = mach_thread_self();
    thread_extended_info_data_t info;
    mach_msg_type_number_t count = THREAD_EXTENDED_INFO_COUNT;
    if (thread_info(self, THREAD_EXTENDED_INFO, (thread_info_t)&info, &count) == KERN_SUCCESS) {
        diag->io_pri = info.pth_curpri;
        diag->io_base = info.pth_priority;
        diag->io_policy = info.pth_policy;
        if (!diag->io_pri_min || info.pth_curpri < diag->io_pri_min) diag->io_pri_min = info.pth_curpri;
    }
    thread_time_constraint_policy_data_t tc;
    count = THREAD_TIME_CONSTRAINT_POLICY_COUNT;
    boolean_t def = false;
    if (thread_policy_get(self, THREAD_TIME_CONSTRAINT_POLICY, (thread_policy_t)&tc, &count, &def) == KERN_SUCCESS) {
        diag->io_tc = def ? 0 : 1;
        diag->io_period = tc.period;
        diag->io_computation = tc.computation;
        diag->io_constraint = tc.constraint;
    } else diag->io_tc = -1;
    mach_port_deallocate(mach_task_self(), self);
}
// Quantization uses a deterministic per-frame seed; IO contexts share no PRNG state.
// mic2a: ReadInput as audio8c removed it (audio8b's DoIOOperation), on the Microphone's stream: frames the service has not captured
// yet read as silence and count in in_misses; S16 -> Float32 (/ 32768). Nothing is kept: the server's buffer only.
static OSStatus micReadInput(UInt32 op, AudioObjectID stream, UInt32 frames, const AudioServerPlugInIOCycleInfo *info, void *main) {
    if (op != kAudioServerPlugInIOOperationReadInput || stream != kMicStream || !gIn) return 0;
    gMH.reads += 1;   // mic2b
    if (gMH.reads % 64u == 1u) micHalPub();   // mic2b
    ShengAudioDiag *diag = (ShengAudioDiag *)((uint8_t *)gControl + SHENG_AUDIO_DIAG_OFFSET);
    const uint64_t host = mach_absolute_time(), anchor = gControl->in_anchor_host;
    const int64_t nowFrames = host > anchor ? (int64_t)((Float64)(host - anchor) / gHostTicksPerFrame) : 0;
    const int32_t behind = (int32_t)(nowFrames - (int64_t)info->mInputTime.mSampleTime);
    if (!diag->behind_max || behind < diag->behind_min) diag->behind_min = behind;
    if (behind > diag->behind_max) diag->behind_max = behind;
    Float32 *dst = main;
    uint64_t t = (uint64_t)info->mInputTime.mSampleTime;
    const uint64_t written = gControl->in_written;
    if (sheng_mic_read_frames(gIn, SHENG_AUDIO_RING_FRAMES, written, 1, t, frames, 1.0f, dst)) diag->in_misses += 1;
    return 0;
}
static OSStatus DoIOOperation(AudioServerPlugInDriverRef d, AudioObjectID o, AudioObjectID stream, UInt32 client, UInt32 op, UInt32 frames,
                              const AudioServerPlugInIOCycleInfo *info, void *main, void *secondary) {
    (void)d; (void)o; (void)client; (void)secondary;
    if (!gControl) return 0;
    if (o == kMicDevice) return micReadInput(op, stream, frames, info, main);   // mic2a
    // The play position now, on the timeline GetZeroTimeStamp gives the audio server.
    const uint64_t host = mach_absolute_time(), anchor = gControl->out_anchor_host;
    const int64_t nowFrames = host > anchor ? (int64_t)((Float64)(host - anchor) / gHostTicksPerFrame) : 0;
    ShengAudioDiag *diag = (ShengAudioDiag *)((uint8_t *)gControl + SHENG_AUDIO_DIAG_OFFSET);
    if (op == kAudioServerPlugInIOOperationWriteMix && stream == kOutStream) {
        const int32_t ahead = (int32_t)((int64_t)info->mOutputTime.mSampleTime - nowFrames);
        // Where the audio server places now, against the timeline.
        const int32_t skew = (int32_t)((int64_t)info->mCurrentTime.mSampleTime - nowFrames);
        if (!diag->writes || skew < diag->skew_min) diag->skew_min = skew;
        if (!diag->writes || skew > diag->skew_max) diag->skew_max = skew;
        if (!diag->writes || ahead < diag->ahead_min) diag->ahead_min = ahead;
        if (!diag->writes || ahead > diag->ahead_max) diag->ahead_max = ahead;
        diag->io_frames = frames;
        if (diag->writes % 256 == 0) noteThread(diag);
        diag->writes += 1;
        const Float32 *src = main;
        uint64_t t = (uint64_t)info->mOutputTime.mSampleTime;
        const Float32 targetGain = gain();
        __atomic_store_n(&gControl->volume_gain_q24,(uint32_t)(targetGain*(1u<<24)),__ATOMIC_RELEASE);
        static _Thread_local Float32 previousGain = -1.0f;
        if(previousGain < 0) previousGain=targetGain;
        const Float32 startGain=previousGain;
        previousGain=frames>=480?targetGain:startGain+(targetGain-startGain)*(Float32)frames/480.0f;
        Float32 peak = 0;
        for (UInt32 i = 0; i < 2 * frames; ++i) {const Float32 v = fabsf(src[i]); if (v > peak) peak = v;}
        const UInt32 p = (UInt32)(fminf(peak, 1.0f) * 32767.0f);
        if (p > diag->mix_peak) diag->mix_peak = p;
        // The audio server runs more than one IO context on the device (i539: 65291 writes of 1024 frames in a 600 s run, 2.3 times the
        // frames that played), each with its own mix. Each is added to what the ring holds, so a context writing silence does not replace
        // another one's sound; the service clears every period it takes.
        if (diag->last_host) {
            const Float64 ms = (Float64)(host - diag->last_host) / gHostTicksPerFrame / (kRate / 1000.0);
            diag->interval[ms < 15 ? 0 : ms < 25 ? 1 : ms < 40 ? 2 : ms < 80 ? 3 : ms < 160 ? 4 : 5] += 1;
            if (ms < 160 && t > diag->last_end) {diag->gaps += 1; diag->gap_frames += (uint32_t)(t - diag->last_end);}
        }
        diag->last_host = host;
        diag->last_end = t + frames;
        diag->frames_total += frames;
        const uint64_t written = gControl->out_written;
        if (t < written) {
            diag->overlaps += 1;
            if (written - t > diag->overlap_max) diag->overlap_max = (uint32_t)(written - t);
        }
        // Never write into ring slots the kernel service already consumed & cleared: doing so would leave stale samples
        // in the ring that play back one full ring wrap (1.37 s) later as a ghost echo.
        const uint64_t consumed = __atomic_load_n(&gControl->out_consumed, __ATOMIC_ACQUIRE);
        uint32_t dropped = 0;
        for (UInt32 i = 0; i < frames; ++i, ++t) {
            if (t < consumed) {dropped++; continue;}
            int16_t *dst = gOut + 2 * (t % SHENG_AUDIO_RING_FRAMES);
            const Float32 ramp=(Float32)(i+1)/480.0f;
            const Float32 g=ramp>=1?targetGain:startGain+(targetGain-startGain)*ramp;
            const uint32_t seed=sheng_audio_hash((uint32_t)t ^ (uint32_t)(t>>32) ^ client);
            dst[0]=sheng_audio_quantize(dst[0]/32767.0f+src[2*i]*g,seed,src[2*i]!=0 && g>0);
            dst[1]=sheng_audio_quantize(dst[1]/32767.0f+src[2*i+1]*g,seed^0x9e3779b9u,src[2*i+1]!=0 && g>0);
        }
        if (dropped) gControl->late_drops = gControl->late_drops + dropped;
        if (t > gControl->out_written) gControl->out_written = t;
        gControl->out_written_host = host;

    }
    return 0;
}
static OSStatus EndIOOperation(AudioServerPlugInDriverRef d, AudioObjectID o, UInt32 client, UInt32 op, UInt32 frames, const AudioServerPlugInIOCycleInfo *info) {
    (void)d; (void)o; (void)client; (void)op; (void)frames; (void)info; return 0;
}

static AudioServerPlugInDriverInterface gInterface = {
    NULL, QueryInterface, AddRef, Release, Initialize, CreateDevice, DestroyDevice, AddDeviceClient, RemoveDeviceClient,
    PerformDeviceConfigurationChange, AbortDeviceConfigurationChange, HasProperty, IsPropertySettable, GetPropertyDataSize,
    GetPropertyData, SetPropertyData, StartIO, StopIO, GetZeroTimeStamp, WillDoIOOperation, BeginIOOperation, DoIOOperation, EndIOOperation};
static AudioServerPlugInDriverInterface *gInterfacePtr = &gInterface;

static HRESULT QueryInterface(void *self, REFIID uuid, LPVOID *out) {
    CFUUIDRef requested = CFUUIDCreateFromUUIDBytes(NULL, uuid);
    HRESULT r = E_NOINTERFACE;
    if (CFEqual(requested, IUnknownUUID) || CFEqual(requested, kAudioServerPlugInDriverInterfaceUUID)) {
        AddRef(self);
        *out = &gInterfacePtr;
        r = S_OK;
    }
    CFRelease(requested);
    return r;
}

__attribute__((visibility("default"))) void *ShengAudio_Create(CFAllocatorRef allocator, CFUUIDRef type) {
    (void)allocator;
    if (!CFEqual(type, kAudioServerPlugInTypeUUID)) return NULL;
    if (!gHostTicksPerFrame) {
        mach_timebase_info_data_t tb;
        mach_timebase_info(&tb);
        gHostTicksPerFrame = 1e9 / kRate * tb.denom / tb.numer;
    }
    return &gInterfacePtr;
}
