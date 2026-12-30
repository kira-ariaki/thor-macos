// SPDX-License-Identifier: BSD-2-Clause-Patent
// The AYN Thor's microSD card as a write-protected macOS disk (thor-sd=3; ThorSd.cpp owns the card). Compiled with the flags of
// NativeRamBlock.cpp, below the source IOBlockStorageDevice; registered late by ThorSd.cpp.
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/storage/IOBlockStorageDevice.h>
#include <IOKit/storage/IOStorageDeviceCharacteristics.h>
#include <IOKit/storage/IOStorageProtocolCharacteristics.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSString.h>

extern "C" {
int thor_sd_read(uint64_t lba, uint32_t count, void *out);
void thor_sd_eject(void);
IOService *thor_sd_disk_create(IOService *provider, uint64_t blocks);
void thor_sd_disk_offline(IOService *disk);
}

class ThorSdDisk : public IOBlockStorageDevice {
    OSDeclareDefaultStructors(ThorSdDisk)
    static constexpr uint32_t kChunk = 128;      // blocks per command
    uint8_t *bounce;
    IOLock *gate;                                // bounce
    volatile bool online;
public:
    uint64_t blocks;
    void offline() {online = false;}
    bool start(IOService *provider) override;
    void free() override;
    IOReturn doEjectMedia() override {online = false; thor_sd_eject(); return kIOReturnSuccess;}
    IOReturn doFormatMedia(UInt64) override {return kIOReturnNotWritable;}
    UInt32 doGetFormatCapacities(UInt64 *, UInt32) const override {return 0;}
    char *getVendorString() override {return const_cast<char *>("AYN Thor");}
    char *getProductString() override {return const_cast<char *>("microSD");}
    char *getRevisionString() override {return const_cast<char *>("1.0");}
    char *getAdditionalDeviceInfoString() override {return const_cast<char *>("read only");}
    IOReturn reportBlockSize(UInt64 *value) override {*value = 512; return kIOReturnSuccess;}
    IOReturn reportEjectability(bool *value) override {*value = true; return kIOReturnSuccess;}
    IOReturn reportMaxValidBlock(UInt64 *value) override {*value = blocks - 1; return kIOReturnSuccess;}
    IOReturn reportMediaState(bool *present, bool *changed) override {*present = online; if (changed) *changed = false; return kIOReturnSuccess;}
    IOReturn reportRemovability(bool *value) override {*value = true; return kIOReturnSuccess;}
    IOReturn reportWriteProtection(bool *value) override {*value = true; return kIOReturnSuccess;}
    IOReturn doSynchronizeCache() override {return kIOReturnSuccess;}
    IOReturn doSynchronize(UInt64, UInt64, IOOptionBits) override {return kIOReturnSuccess;}
    IOReturn getWriteCacheState(bool *value) override {*value = false; return kIOReturnSuccess;}
    IOReturn setWriteCacheState(bool) override {return kIOReturnUnsupported;}
    IOReturn doAsyncReadWrite(IOMemoryDescriptor *, UInt64, UInt64, IOStorageAttributes *, IOStorageCompletion *) override;
};
OSDefineMetaClassAndStructors(ThorSdDisk, IOBlockStorageDevice)

static void describe(IOService *disk, const char *key, const char *name, const char *value, const char *name2, const char *value2) {
    OSDictionary *d = OSDictionary::withCapacity(2);
    OSString *a = OSString::withCString(value), *b = value2 ? OSString::withCString(value2) : nullptr;
    if (d && a) {
        d->setObject(name, a);
        if (b) d->setObject(name2, b);
        disk->setProperty(key, d);
    }
    OSSafeReleaseNULL(a); OSSafeReleaseNULL(b); OSSafeReleaseNULL(d);
}

bool ThorSdDisk::start(IOService *provider) {
    if (!blocks || !IOBlockStorageDevice::start(provider)) return false;
    gate = IOLockAlloc();
    bounce = static_cast<uint8_t *>(IOMallocData(kChunk * 512u));
    if (!gate || !bounce) {IOBlockStorageDevice::stop(provider); return false;}
    describe(this, kIOPropertyDeviceCharacteristicsKey, kIOPropertyMediumTypeKey, kIOPropertyMediumTypeSolidStateKey, nullptr, nullptr);
    describe(this, kIOPropertyProtocolCharacteristicsKey, kIOPropertyPhysicalInterconnectTypeKey, kIOPropertyPhysicalInterconnectTypeSecureDigital,
             kIOPropertyPhysicalInterconnectLocationKey, kIOPropertyExternalKey);
    online = true;
    registerService();
    return true;
}
void ThorSdDisk::free() {
    if (bounce) {IOFreeData(bounce, kChunk * 512u); bounce = nullptr;}
    if (gate) {IOLockFree(gate); gate = nullptr;}
    IOBlockStorageDevice::free();
}
IOReturn ThorSdDisk::doAsyncReadWrite(IOMemoryDescriptor *buffer, UInt64 block, UInt64 count, IOStorageAttributes *, IOStorageCompletion *completion) {
    if (!buffer || !completion || !completion->action || !count || block >= blocks || count > blocks - block || buffer->getLength() < count * 512)
        return kIOReturnBadArgument;
    if (buffer->getDirection() != kIODirectionIn) return kIOReturnNotWritable;
    if (!online) return kIOReturnNoMedia;
    IOReturn result = kIOReturnSuccess;
    uint64_t done = 0;
    IOLockLock(gate);
    while (done < count) {
        const uint32_t n = count - done > kChunk ? kChunk : static_cast<uint32_t>(count - done);
        if (!online) {result = kIOReturnNoMedia; break;}
        if (thor_sd_read(block + done, n, bounce) || buffer->writeBytes(done * 512, bounce, n * 512u) != n * 512u) {result = kIOReturnIOError; break;}
        done += n;
    }
    IOLockUnlock(gate);
    completion->action(completion->target, completion->parameter, result, done * 512);
    return kIOReturnSuccess;
}

extern "C" IOService *thor_sd_disk_create(IOService *provider, uint64_t blocks) {
    ThorSdDisk *disk = new ThorSdDisk;
    if (!disk) return nullptr;
    disk->blocks = blocks;
    if (!disk->init(nullptr) || !disk->attach(provider)) {disk->release(); return nullptr;}
    if (!disk->start(provider)) {disk->detach(provider); disk->release(); return nullptr;}
    return disk;
}
extern "C" void thor_sd_disk_offline(IOService *disk) {static_cast<ThorSdDisk *>(disk)->offline();}
