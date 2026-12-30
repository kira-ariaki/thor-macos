// The kernel's STARTUP for the host tests: when the function would run, as text.
#include "../kernel.h"
typedef uintptr_t vm_offset_t;
enum {KERN_PROTECTION_FAILURE = 2, KERN_ALREADY_IN_SET = 11};
#define STARTUP(when, rank, function) extern "C" {extern const char host_startup_##function[]; const char host_startup_##function[] = #when " " #rank;}
