#!/usr/bin/env python3
"""The arm64 instructions and raw register accesses of the wired VideoProbe.cpp and of IrisHfi.c replaced by calls into the model.
Nothing else changes; a line that is not found exactly once is an error. usage: hostify.py IN OUT video|hfi"""
import re, sys
s = open(sys.argv[1]).read()
def sub(a, b):
    global s
    if s.count(a) != 1: raise SystemExit('hostify: %d times: %s' % (s.count(a), a))
    s = s.replace(a, b)
BAR = '__asm__ volatile("dsb sy" ::: "memory");'
sub(BAR, '__sync_synchronize();')
if sys.argv[3] == 'video':
    sub('return *reinterpret_cast<volatile uint32_t *>(w.va + at);', 'return host_load(w.va, (uint32_t)at);')
    sub('*reinterpret_cast<volatile uint32_t *>(w.va + at) = value;', 'host_store(w.va, (uint32_t)at, value);')
    sub('__asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));', 'ctr = 4u << 16;')
    sub('__asm__ volatile("dc civac, %0" :: "r"(a) : "memory");', '(void)a;')
    sub('*value = *reinterpret_cast<volatile uint64_t *>(v.smmu.va + at);', '*value = host_load(v.smmu.va, at) | (uint64_t)host_load(v.smmu.va, at + 4) << 32;')
    sub('*reinterpret_cast<volatile uint64_t *>(v.smmu.va + at) = value;', 'host_store(v.smmu.va, at, (uint32_t)value); host_store(v.smmu.va, at + 4, (uint32_t)(value >> 32));')
    n = len(re.findall(r'(x\d) __asm__\("x\d"\)', s))
    if n != 8: raise SystemExit('hostify: smc registers %d' % n)
    s = re.sub(r'(x\d) __asm__\("x\d"\)', r'\1', s).replace('register uint64_t x0', 'uint64_t x0')
    s, n = re.subn(r'__asm__ volatile\("smc #0".*?"memory"\);', 'uint64_t r_[8] = {x0, x1, x2, x3, x4, x5, x6, x7}; host_smc(r_); x0 = r_[0]; x1 = r_[1]; x6 = r_[6];', s, flags=re.S)
    if n != 1: raise SystemExit('hostify: smc')
if '__asm__' in s: raise SystemExit('hostify: assembly left')
open(sys.argv[2], 'w').write(s)
