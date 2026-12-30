// Host stand-ins for the kernel interfaces BluetoothProbe.cpp uses; thor_bluetooth_host.cpp defines the functions. Not part of any kernel build.
#pragma once
#include <errno.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <map>
#include <string>
#include <vector>
typedef int kern_return_t, wait_result_t, IOReturn;
typedef uint32_t IOOptionBits, natural_t;
typedef uint64_t IOByteCount;
typedef struct host_thread *thread_t;
typedef void *event_t;
typedef void (*thread_continue_t)(void *, wait_result_t);
enum {KERN_SUCCESS = 0, THREAD_UNINT = 0, THREAD_AWAKENED = 0};
#define THREAD_CONTINUE_NULL nullptr
enum {kIOMapAnywhere = 1, kIOMapInhibitCache = 0x100, kIOMapReadOnly = 0x1000};
enum {kIODirectionInOut = 3, kIOMemoryPhysicallyContiguous = 16, kIOMemoryMapperNone = 0x800};
struct proc;
extern "C" {
void IOSleep(unsigned ms);
void IODelay(unsigned us);
bool PE_parse_boot_argn(const char *name, void *value, int size);
uint64_t mach_absolute_time(void);
void thread_wakeup(event_t);
void assert_wait(event_t, int);
void assert_wait_deadline(event_t, int, uint64_t);
void clear_wait(thread_t, int);
int thread_block(thread_continue_t);
void thread_yield_to_preemption(void);
kern_return_t kernel_thread_start(thread_continue_t f, void *arg, thread_t *thread);
}
const char *proc_best_name(struct proc *);
inline void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns) {*ns = t;}
inline void nanoseconds_to_absolutetime(uint64_t ns, uint64_t *t) {*t = ns;}
inline void thread_deallocate(thread_t) {}
inline void thread_set_thread_name(thread_t, const char *) {}
inline thread_t current_thread(void) {return nullptr;}
#define IOMallocData(n) malloc(n)
#define IOMallocZeroData(n) calloc(1, n)
#define IOFreeData(p, n) free(p)
struct OSObject {virtual ~OSObject() {} void release() {}};
struct OSData : OSObject {
    std::vector<uint8_t> b;
    unsigned getLength() const {return static_cast<unsigned>(b.size());}
    const void *getBytesNoCopy() const {return b.data();}
};
#define OSDynamicCast(T, p) dynamic_cast<T *>(p)
extern int gIODTPlane;
struct IORegistryEntry : OSObject {
    std::map<std::string, OSObject *> props;
    OSObject *getProperty(const char *n) {auto i = props.find(n); return i == props.end() ? nullptr : i->second;}
    bool setProperty(const char *n, const void *p, unsigned size) {OSData *d = new OSData; auto c = static_cast<const uint8_t *>(p); d->b.assign(c, c + size); props[n] = d; return true;}
    bool setProperty(const char *n, OSObject *o) {props[n] = o; return true;}
    bool setProperty(const char *n, const char *s) {return setProperty(n, s, static_cast<unsigned>(strlen(s)) + 1u);}
    void setName(const char *) {}
    static IORegistryEntry *fromPath(const char *, int);
};
struct IOService : IORegistryEntry {
    bool init() {return true;}
    bool attach(IOService *) {return true;}
    void registerService() {}
    static IOService *getPlatform();
};
struct IOMemoryMap {uintptr_t va; uint64_t getVirtualAddress() const {return va;}};
struct IODeviceMemory {uint64_t phys, len; static IODeviceMemory *withRange(uint64_t, uint64_t); IOMemoryMap *map(unsigned options); void release() {}};
extern int kernel_task;
struct IOBufferMemoryDescriptor {
    static IOBufferMemoryDescriptor *inTaskWithOptions(int, IOOptionBits, size_t, size_t);
    uint64_t getPhysicalSegment(uint64_t, IOByteCount *n, unsigned) {*n = 32768; return 0x90000000ull;}
    void *getBytesNoCopy();
};
