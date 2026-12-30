// Host stand-ins for the kernel calls VideoProbe.cpp and S9uVideo.cpp make (tests only).
#pragma once
#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifndef ENOTSUP
#define ENOTSUP EOPNOTSUPP
#endif
typedef int wait_result_t, IOReturn, IOInterruptState;
typedef unsigned IOOptionBits;
typedef uint64_t IOByteCount, addr64_t;
typedef void *event_t;
typedef struct fake_thread *thread_t;
struct IOLock; struct IOSimpleLock;
enum {THREAD_UNINT = 0, THREAD_AWAKENED = 0, KERN_SUCCESS = 0, kIOReturnSuccess = 0, kMillisecondScale = 1000000};
enum {kIOMapAnywhere = 1, kIOMapInhibitCache = 2, kIOMapWriteCombineCache = 4, kIOMemoryMapperNone = 8};
enum IODirection {kIODirectionInOut = 3};
enum {kIOMemoryPhysicallyContiguous = 16, kIOMemoryPageable = 32};
#define THREAD_CONTINUE_NULL nullptr
#define kernel_task nullptr
extern "C" {
int PE_parse_boot_argn(const char *, void *, int);
void absolutetime_to_nanoseconds(uint64_t, uint64_t *);
uint64_t mach_absolute_time(void);
void clock_interval_to_deadline(uint32_t, uint32_t, uint64_t *);
IOLock *IOLockAlloc(void); void IOLockLock(IOLock *); void IOLockUnlock(IOLock *);
void IOLockWakeup(IOLock *, void *, bool); int IOLockSleepDeadline(IOLock *, void *, uint64_t, int);
IOSimpleLock *IOSimpleLockAlloc(void);
IOInterruptState IOSimpleLockLockDisableInterrupt(IOSimpleLock *); void IOSimpleLockUnlockEnableInterrupt(IOSimpleLock *, IOInterruptState);
void *IOMallocData(size_t); void IOFreeData(void *, size_t);
void IOLog(const char *, ...); void IOSleep(unsigned); void IODelay(unsigned);
int kernel_thread_start(void (*)(void *, wait_result_t), void *, thread_t *);
void thread_deallocate(thread_t); void thread_terminate(thread_t); thread_t current_thread(void);
void thread_set_thread_name(thread_t, const char *);
void assert_wait(event_t, int); void assert_wait_deadline(event_t, int, uint64_t); void clear_wait(thread_t, int);
void thread_block(void *); void thread_wakeup(event_t);
uint32_t host_load(volatile uint8_t *, uint32_t); void host_store(volatile uint8_t *, uint32_t, uint32_t);
void host_smc(uint64_t *x);
}
#define IOMallocType(T) static_cast<T *>(calloc(1, sizeof(T)))
#define IOFreeType(p, T) free(p)
#define IONewData(T, n) static_cast<T *>(calloc(n, sizeof(T)))
#define IODeleteData(p, T, n) free(p)
struct IOMemoryMap {uintptr_t getVirtualAddress(); void release();};
struct IODeviceMemory {static IODeviceMemory *withRange(uint64_t, uint64_t); IOMemoryMap *map(unsigned); void release();};
struct IOMemoryDescriptor {
    uint8_t *host = nullptr; uint64_t physical = 0, length = 0;
    uint64_t getLength() const {return length;}
    int prepare(int = 0) {return 0;}
    void complete(int = 0) {}
    void retain() {}
    void release() {}
    addr64_t getPhysicalSegment(uint64_t at, IOByteCount *n, unsigned = 0);
};
struct IOBufferMemoryDescriptor : IOMemoryDescriptor {
    static IOBufferMemoryDescriptor *inTaskWithPhysicalMask(void *, IOOptionBits, uint64_t, uint64_t);
    static IOBufferMemoryDescriptor *inTaskWithOptions(void *, IOOptionBits, uint64_t, uint64_t);
    void *getBytesNoCopy() {return host;}
};
static inline char *test_strnstr(const char *s, const char *f, size_t) {return const_cast<char *>(strstr(s, f));}
#define strnstr test_strnstr
static inline size_t test_strlcpy(char *d, const char *s, size_t n) {snprintf(d, n, "%s", s); return strlen(s);}
#define strlcpy test_strlcpy
