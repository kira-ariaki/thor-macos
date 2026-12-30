// SPDX-License-Identifier: BSD-2-Clause-Patent
// The kernel interfaces AdspProbe.cpp, ThorAdsp.cpp and BatteryProbe.cpp use, declared for the T62 host tests and the break tests of
// tools/thor-adsp-lock.py. ThorAdspGlueTests.cpp defines them over simulated memory, time, threads and boot arguments.
#ifndef THOR_ADSP_HOST_KERNEL_H
#define THOR_ADSP_HOST_KERNEL_H
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <errno.h>
typedef int boolean_t, wait_result_t, kern_return_t, IOReturn;
typedef uint32_t IOOptionBits;
typedef uint64_t IOPhysicalAddress, IOPhysicalLength, IOVirtualAddress, IOByteCount, mach_vm_address_t, vm_size_t;
typedef void *event_t;
typedef struct host_thread *thread_t;
typedef struct host_task *task_t;
typedef struct host_lock IOLock;
typedef void (*thread_continue_t)(void *, wait_result_t);
enum {KERN_SUCCESS = 0, kIOReturnSuccess = 0, kIOReturnNoDevice = -1, kIOReturnNotReady = -2};
enum {THREAD_UNINT = 0, THREAD_AWAKENED = 0, kMillisecondScale = 1000000, kSecondScale = 1000000000};
#define THREAD_CONTINUE_NULL ((thread_continue_t)0)
#ifndef PAGE_SIZE
#define PAGE_SIZE 4096   // T80: Thor has 4 KiB CPU pages
#endif
// IOTypes.h / IOMemoryDescriptor.h values
enum : uint32_t {kIOMapAnywhere = 1, kIOMapInhibitCache = 0x100, kIOMapWriteCombineCache = 0x400, kIOMapReadOnly = 0x1000,
                 kIODirectionInOut = 3, kIOMemoryPhysicallyContiguous = 0x10, kIOMemoryKernelUserShared = 0x10000, kIOMemoryMapperNone = 0x800};
extern "C" {
extern task_t kernel_task;
int IOLog(const char *, ...) __attribute__((format(printf, 1, 2)));
void IOSleep(unsigned);
void IODelay(unsigned);
void *IOMallocData(size_t);
void IOFreeData(void *, size_t);
void *IOMalloc(size_t);   // T80: December's AdspProbe.cpp
void *IOMallocZero(size_t);
void IOFree(void *, size_t);
IOLock *IOLockAlloc(void);
void IOLockLock(IOLock *);
void IOLockUnlock(IOLock *);
boolean_t PE_parse_boot_argn(const char *, void *, int);
kern_return_t kernel_thread_start(thread_continue_t, void *, thread_t *);
void thread_deallocate(thread_t);
kern_return_t thread_terminate(thread_t);
void thread_set_thread_name(thread_t, const char *);
thread_t current_thread(void);
void thread_wakeup(event_t);
wait_result_t assert_wait_timeout(event_t, int, uint32_t, uint32_t);
kern_return_t clear_wait(thread_t, wait_result_t);
wait_result_t thread_block(thread_continue_t);
uint64_t mach_absolute_time(void);
void absolutetime_to_nanoseconds(uint64_t, uint64_t *);
void nanoseconds_to_absolutetime(uint64_t, uint64_t *);
void clock_interval_to_deadline(uint32_t, uint32_t, uint64_t *);
struct mach_timebase_info {uint32_t numer, denom;};
void clock_timebase_info(struct mach_timebase_info *);
size_t host_strlcpy(char *, const char *, size_t);
}
typedef struct mach_timebase_info mach_timebase_info_data_t;
#undef strlcpy
#define strlcpy host_strlcpy
struct IOMemoryMap {
    virtual ~IOMemoryMap() {}
    virtual IOVirtualAddress getVirtualAddress();
    virtual void release();
    void *va; size_t bytes;
};
struct IOMemoryDescriptor {
    virtual ~IOMemoryDescriptor() {}
    virtual IOMemoryMap *map(IOOptionBits options = 0);
    virtual IOReturn prepare(IOOptionBits direction = 0);
    virtual uint64_t getPhysicalSegment(IOByteCount, IOByteCount *, IOOptionBits = 0);
    virtual void release();
    virtual void retain();
    uint64_t phys, bytes;
};
struct IODeviceMemory : IOMemoryDescriptor {static IODeviceMemory *withRange(IOPhysicalAddress, IOPhysicalLength);};
struct IOBufferMemoryDescriptor : IOMemoryDescriptor {
    static IOBufferMemoryDescriptor *inTaskWithPhysicalMask(task_t, IOOptionBits, uint64_t, uint64_t);
    static IOBufferMemoryDescriptor *inTaskWithOptions(task_t, IOOptionBits, uint64_t, uint64_t = 1);
    virtual void *getBytesNoCopy();
};
// BatteryProbe.cpp; ThorBattery.cpp's power source (power.h). Only what is used is defined by a test.
struct OSSymbol;
struct IOPlatformExpert;
struct IOService {
    static IOService *getServiceRoot();
    static IOPlatformExpert *getPlatform();
    virtual IOReturn waitQuiet(uint64_t);
    bool attach(IOService *);
    void registerService(IOOptionBits = 0);
    void removeProperty(const OSSymbol *);
};
struct IOPlatformExpert : IOService {};
struct OSMetaClass {static void *preModLoad(const char *); static IOReturn postModLoad(void *);};
typedef struct {char name[64];} kmod_info_t;
// AdspProbe.cpp's sysctls
struct proc;
struct sysctl_req {struct proc *p; uint64_t newptr; size_t newlen;};
struct sysctl_oid_list;
struct sysctl_oid {
    struct sysctl_oid_list *oid_parent; int oid_number, oid_kind; void *oid_arg1; int oid_arg2; const char *oid_name;
    int (*oid_handler)(struct sysctl_oid *, void *, int, struct sysctl_req *); const char *oid_fmt, *oid_descr; int oid_version;
};
struct sysctl_oid_list {int unused;};
extern struct sysctl_oid_list sysctl__kern_children;
extern "C" void sysctl_register_oid(struct sysctl_oid *);
extern "C" int host_sysctl_out(struct sysctl_req *, const void *, size_t);
#define SYSCTL_OUT(r, p, l) host_sysctl_out(r, p, l)
enum {OID_AUTO = -1, CTLTYPE_STRING = 3, CTLFLAG_RD = 1 << 28, CTLFLAG_LOCKED = 1 << 23, CTLFLAG_OID2 = 1 << 22, SYSCTL_OID_VERSION = 1};
#define SYSCTL_HANDLER_ARGS struct sysctl_oid *oidp, void *arg1, int arg2, struct sysctl_req *req
#endif
