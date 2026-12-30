// SPDX-License-Identifier: BSD-2-Clause-Patent
// libkern/crypto/sha2.h's interface; the start test defines the functions.
#pragma once
#include <stddef.h>
#include <stdint.h>
#define SHA256_DIGEST_LENGTH 32
typedef struct {uint64_t bytes, sum;} SHA256_CTX;
#ifdef __cplusplus
extern "C" {
#endif
void SHA256_Init(SHA256_CTX *);
void SHA256_Update(SHA256_CTX *, const void *, size_t);
void SHA256_Final(void *, SHA256_CTX *);
#ifdef __cplusplus
}
#endif
