// Host stand-ins for the kernel interfaces ThorWcn.cpp uses (ThorWcnTests.cpp defines the functions). Not part of any kernel build.
#pragma once
#include <stddef.h>
#include <stdint.h>
// Renamed: a macOS SDK header may already have declared these (thread_t as a port there).
#define kern_return_t host_kern_return_t
#define wait_result_t host_wait_result_t
#define thread_t host_thread_t
#undef KERN_SUCCESS
typedef int kern_return_t;
typedef int wait_result_t;
typedef struct host_thread *thread_t;
typedef void (*thread_continue_t)(void *, wait_result_t);
#define KERN_SUCCESS 0
enum {kIOMapAnywhere = 1, kIOMapInhibitCache = 0x100, kIOMapReadOnly = 0x1000};
extern "C" {
void IOSleep(unsigned ms);
void IODelay(unsigned us);
char *PE_boot_args(void);
bool PE_parse_boot_argn(const char *name, void *value, int size);
uint64_t mach_absolute_time(void);
void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns);
kern_return_t kernel_thread_start(thread_continue_t f, void *arg, thread_t *thread);
void thread_deallocate(thread_t);
void thread_set_thread_name(thread_t, const char *);
thread_t current_thread(void);
}
void *host_alloc(size_t bytes, bool zero);
void host_free(void *p, size_t bytes);
#define IOMallocZero(n) host_alloc(n, true)
#define IOMallocData(n) host_alloc(n, false)
#define IOFree(p, n) host_free(p, n)
#define IOFreeData(p, n) host_free(p, n)
struct IOMemoryMap {uintptr_t va; uint64_t getVirtualAddress() const {return va;} void release();};
struct IODeviceMemory {uint64_t phys, len; static IODeviceMemory *withRange(uint64_t phys, uint64_t len); IOMemoryMap *map(unsigned options); void release();};
