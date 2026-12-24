// Host test for the exact reader included by the XNU driver.
#include "IcelandUsbRoot.h"
#include "IcelandUsbIndex.h"
#include <cassert>
#include <cstdio>
#include <openssl/sha.h>

using namespace IcelandUsb;
static FILE *disk;
static unsigned requests;
static bool unplugged, tamper;
static uint8_t privatePage[chunk], out[2048];
static bool readDisk(uint64_t offset, uint8_t *p) {
    ++requests;
    if (unplugged || fseek(disk, static_cast<long>(offset), SEEK_SET) ||
        fread(p, 1, chunk, disk) != chunk) return false;
    if (tamper) p[17] ^= 1;
    return true;
}
static void digest(const uint8_t *p, uint8_t *out) { SHA256(p, chunk, out); }
int main(int argc, char **argv) {
    assert(argc == 2);
    disk = fopen(argv[1], "rb");
    assert(disk);
    Reader r{ kUsbHashes, sizeof(kUsbHashes) / sizeof(Hash), privatePage,
              readDisk, digest, UINT64_MAX };
    const Window &os = kUsbWindows[0];
    assert(r.load(0));
    assert(r.copy(os, chunk - 512, 1024, out));
    assert(requests == 3);
    for (int n = 0; n < 1024; ++n) assert(out[n] == (n < 512 ? 'a' : 'b'));
    assert(r.copy(os, chunk, 512, out) && requests == 3);
    assert(!r.copy(os, 0, 0, out));
    assert(!r.copy(os, os.size - 511, 512, out));
    assert(!r.copy(os, UINT64_MAX, 512, out));
    assert(!r.copy({0, 512}, 0, 512, out));
    assert(!r.copy({chunk, UINT64_MAX - 511}, 0, 512, out));
    assert(!r.copy({UINT64_MAX - chunk + 1, 512}, 0, 512, out));
    assert(!r.load(r.count));
    assert(requests == 3);
    tamper = true;
    memset(out, 0, sizeof(out));
    assert(!r.copy(kUsbWindows[1], 0, 512, out));
    for (auto b : out) assert(b == 0);
    assert(!r.load(0));
    tamper = false;
    unplugged = true;
    assert(!r.copy(os, chunk, 512, out)); // no stale page after failed read
    unplugged = false;
    assert(r.copy(kUsbWindows[1], 0, 512, out) && out[0] == 'c');
    assert(r.copy(kUsbWindows[2], 0, 512, out) && out[0] == 'd');
    fclose(disk);
}
