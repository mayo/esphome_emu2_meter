#ifndef MURMUR3_H
#define MURMUR3_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

uint32_t murmur3_32(const char *key, uint32_t len, uint32_t seed);

#ifdef __cplusplus
}
#endif

#endif
