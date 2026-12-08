#include "murmur3.h"

//From https://stackoverflow.com/questions/32795453/use-of-murmurhash-in-c

uint32_t murmur3_32(const char *key, uint32_t len, uint32_t seed) {
    static const uint32_t c1 = 0xcc9e2d51;
    static const uint32_t c2 = 0x1b873593;
    static const uint32_t r1 = 15;
    static const uint32_t r2 = 13;
    static const uint32_t m = 5;
    static const uint32_t n = 0xe6546b64;

    uint32_t hash = seed;

    const int nblocks = len / 4;
    const uint8_t *data = (const uint8_t *) key;
    int i;
    for (i = 0; i < nblocks; i++) {
        // Assemble each block byte by byte rather than casting key to a
        // uint32_t pointer: that would need key to be 4-byte aligned (Xtensa
        // faults otherwise) and would make the result depend on the CPU's byte
        // order. This always reads little-endian, matching Python's mmh3, which
        // gen.py uses to compute the tag IDs.
        const uint8_t *b = data + i * 4;
        uint32_t k = (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
        k *= c1;
        k = (k << r1) | (k >> (32 - r1));
        k *= c2;

        hash ^= k;
        hash = ((hash << r2) | (hash >> (32 - r2))) * m + n;
    }

    const uint8_t *tail = data + nblocks * 4;
    uint32_t k1 = 0;

    // The 1-3 leftover bytes. Written as ifs rather than the usual switch with
    // fall-through, which compilers disagree on how to annotate.
    const uint32_t tail_len = len & 3;

    if (tail_len >= 3) {
        k1 ^= (uint32_t)tail[2] << 16;
    }
    if (tail_len >= 2) {
        k1 ^= (uint32_t)tail[1] << 8;
    }
    if (tail_len >= 1) {
        k1 ^= tail[0];

        k1 *= c1;
        k1 = (k1 << r1) | (k1 >> (32 - r1));
        k1 *= c2;
        hash ^= k1;
    }

    hash ^= len;
    hash ^= (hash >> 16);
    hash *= 0x85ebca6b;
    hash ^= (hash >> 13);
    hash *= 0xc2b2ae35;
    hash ^= (hash >> 16);

    return hash;
}