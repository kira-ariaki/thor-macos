// SPDX-License-Identifier: BSD-2-Clause-Patent
// Declarations for the arm64 compiles of tools/thor-adsp-lock-breaks.py (no SDK).
#pragma once
#include <stddef.h>
extern "C" {void *memcpy(void*,const void*,size_t);void *memset(void*,int,size_t);void *memmove(void*,const void*,size_t);int memcmp(const void*,const void*,size_t);
int strcmp(const char*,const char*);int strncmp(const char*,const char*,size_t);size_t strlen(const char*);}
