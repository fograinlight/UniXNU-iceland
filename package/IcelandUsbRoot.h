// SPDX-License-Identifier: BSD-2-Clause-Patent
// Freestanding checked reader, also compiled by the host-side test.
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>

namespace IcelandUsb {
constexpr uint64_t chunk = 1ULL << 20;
struct Window { uint64_t offset, size; };
using Hash = uint8_t[32];
using Input = bool (*)(uint64_t offset, uint8_t *dst);
using Digest = void (*)(const uint8_t *src, uint8_t *out);

// All metadata and hashes are generated from pinned raw disks at build time.
// The caller serializes access and owns a private MiB, never DMA-mapped.
struct Reader {
    const Hash *hashes;
    uint64_t count;
    uint8_t *cache;
    Input read;
    Digest digest;
    uint64_t cached;

    void invalidate() { cached = UINT64_MAX; }

    bool load(uint64_t index) {
        if (!cache || !read || !digest || !hashes || !count || count > 65536 || index >= count)
            return false;
        if (index == cached) return true;
        invalidate();
        if (!read(index * chunk, cache)) return false;
        uint8_t actual[32];
        digest(cache, actual);
        if (memcmp(actual, hashes[index], sizeof(actual))) return false;
        cached = index;
        return true;
    }

    bool copy(const Window &win, uint64_t relative, size_t size, uint8_t *dst) {
        if (!dst || !size || count > 65536 || win.offset < chunk ||
            win.offset % chunk || win.size % 512 || win.offset > count * chunk ||
            win.size > count * chunk - win.offset ||
            relative > win.size || size > win.size - relative) return false;
        uint64_t pos = win.offset + relative;
        while (size) {
            const size_t skip = pos % chunk;
            const size_t take = size < chunk - skip ? size : chunk - skip;
            if (!load(pos / chunk)) return false;
            memcpy(dst, cache + skip, take);
            dst += take;
            pos += take;
            size -= take;
        }
        return true;
    }
};
}
