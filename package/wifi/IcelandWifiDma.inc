// SPDX-License-Identifier: BSD-2-Clause-Patent
// OnePlus Pad 3 Pro (OPD2513 / SM8850P) Wi-Fi Apps SMMU & 128 MiB <4 GB DMA Arena.
// Dynamically allocates a free SMR slot (never hardcoding SMR 13 / bank 9) and verifies UFS SMR0/S2CR0/CB0
// remain completely untouched before and after SMMU programming and teardown.

namespace {

constexpr uint64_t kAppsSmmuPa   = 0x15000000ULL;
constexpr uint64_t kAppsSmmuSz   = 0x00100000ULL;
constexpr uint64_t kWifiDmaPa    = 0xb0000000ULL; // board.toml owned_memory_outside_reserved (128 MiB <4 GB)
constexpr uint32_t kWifiDmaSz    = 128u * 1024u * 1024u;
constexpr uint16_t kPcie0SidBase = 0x1400u;
constexpr uint16_t kPcie0SidMask = 0x0001u; // covers RC 0x1400 and EP 0x1401
constexpr unsigned kArenaBlocks  = 16384u;

struct WifiDmaArena {
    Region win;
    IOLock *lock = nullptr;
    uint8_t *va = nullptr;
    uint64_t iova = 0;
    size_t bytes = 0;
    struct Block { uint32_t off, size; bool used; } *blocks = nullptr;
    unsigned count = 0;
    size_t used = 0, peak = 0;
    unsigned failures = 0;
} gArena;

bool wifiArenaInit() {
    // Map <4 GB DMA arena (0xb0000000..0xb8000000) as true ARM64 Normal-NC via kIOMapWriteCombineCache
    // (supported by patches/xnu-12377/iceland-wifi-dma-normal-nc.patch): allows dc zva / unaligned 64/128-bit MHI
    // stores while eliminating CPU write-back cache incoherence against WCN7860 DMA over Apps SMMU bypass bank.
    if (!mapRegion(kWifiDmaPa, kWifiDmaSz, gArena.win, kIOMapWriteCombineCache)) return false;
    gArena.lock = IOLockAlloc();
    gArena.blocks = static_cast<WifiDmaArena::Block *>(IOMalloc(kArenaBlocks * sizeof(WifiDmaArena::Block)));
    if (!gArena.lock || !gArena.blocks) return false;
    gArena.va = reinterpret_cast<uint8_t *>(gArena.win.va);
    gArena.iova = kWifiDmaPa;
    gArena.bytes = kWifiDmaSz;
    gArena.blocks[0] = { 4096u, kWifiDmaSz - 4096u, false }; // page 0 reserved as MSI sink
    gArena.count = 1u;
    gArena.used = gArena.peak = 4096u;
    gArena.failures = 0u;
    bzero(gArena.va, 4096u);
    for (uintptr_t a = reinterpret_cast<uintptr_t>(gArena.va); a < reinterpret_cast<uintptr_t>(gArena.va) + 4096u; a += 64u) {
        __asm__ volatile("dc civac, %0" :: "r"(a) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
    return true;
}

void *wifiArenaAlloc(size_t n, uint64_t *bus) {
    // Match Linux dma_alloc_coherent:
    // always page-align (4096 B minimum) so DP SPT pages and rings never share a 4 KiB page.
    n = (n + 4095u) & ~static_cast<size_t>(4095u);
    uint32_t align = 4096u;
    while (align < n && align < (16u << 20)) align <<= 1;
    if (gArena.lock) IOLockLock(gArena.lock);
    for (unsigned i = 0; i < gArena.count; ++i) {
        WifiDmaArena::Block &b = gArena.blocks[i];
        if (b.used) continue;
        const uint32_t start = (b.off + align - 1u) & ~(align - 1u);
        const uint32_t pad = start - b.off;
        if (b.size < pad + n) continue;
        const bool tail = b.size > pad + n;
        const unsigned extra = (pad ? 1u : 0u) + (tail ? 1u : 0u);
        if (gArena.count + extra > kArenaBlocks) continue;
        const WifiDmaArena::Block whole = b;
        memmove(&gArena.blocks[i + extra], &gArena.blocks[i], (gArena.count - i) * sizeof(WifiDmaArena::Block));
        gArena.count += extra;
        unsigned at = i;
        if (pad) { gArena.blocks[at] = { whole.off, pad, false }; ++at; }
        gArena.blocks[at] = { start, static_cast<uint32_t>(n), true };
        if (tail) gArena.blocks[at + 1u] = { start + static_cast<uint32_t>(n), whole.size - pad - static_cast<uint32_t>(n), false };
        uint8_t *p = gArena.va + start;
        gArena.used += n;
        if (gArena.used > gArena.peak) gArena.peak = gArena.used;
        if (gArena.lock) IOLockUnlock(gArena.lock);
        bzero(p, n);
        for (uintptr_t a = reinterpret_cast<uintptr_t>(p); a < reinterpret_cast<uintptr_t>(p) + n; a += 64u) {
            __asm__ volatile("dc civac, %0" :: "r"(a) : "memory");
        }
        __asm__ volatile("dsb sy" ::: "memory");
        if (bus) *bus = gArena.iova + start;
        return p;
    }
    ++gArena.failures;
    if (gArena.lock) IOLockUnlock(gArena.lock);
    return nullptr;
}

void wifiArenaFree(void *p) {
    if (!p || static_cast<uint8_t *>(p) < gArena.va || static_cast<uint8_t *>(p) >= gArena.va + gArena.bytes) return;
    const uint32_t off = static_cast<uint32_t>(static_cast<uint8_t *>(p) - gArena.va);
    if (gArena.lock) IOLockLock(gArena.lock);
    for (unsigned i = 0; i < gArena.count; ++i) {
        if (gArena.blocks[i].off != off || !gArena.blocks[i].used) continue;
        gArena.used -= gArena.blocks[i].size;
        gArena.blocks[i].used = false;
        if (i + 1u < gArena.count && !gArena.blocks[i + 1u].used) {
            gArena.blocks[i].size += gArena.blocks[i + 1u].size;
            memmove(&gArena.blocks[i + 1u], &gArena.blocks[i + 2u], (gArena.count - i - 2u) * sizeof(WifiDmaArena::Block));
            --gArena.count;
        }
        if (i > 0u && !gArena.blocks[i - 1u].used) {
            gArena.blocks[i - 1u].size += gArena.blocks[i].size;
            memmove(&gArena.blocks[i], &gArena.blocks[i + 1u], (gArena.count - i - 1u) * sizeof(WifiDmaArena::Block));
            --gArena.count;
        }
        break;
    }
    if (gArena.lock) IOLockUnlock(gArena.lock);
}

uint64_t wifiArenaMap(void *p, size_t, int) {
    if (!gArena.va || static_cast<uint8_t *>(p) < gArena.va || static_cast<uint8_t *>(p) >= gArena.va + gArena.bytes) return 0;
    return gArena.iova + static_cast<uint64_t>(static_cast<uint8_t *>(p) - gArena.va);
}

void wifiArenaSync(uint64_t bus, size_t n, int) {
    (void)bus;
    (void)n;
    // The 128 MiB DMA arena (0xb0000000..0xb8000000) is mapped ARM64 Normal-NC
    // (kIOMapWriteCombineCache via iceland-wifi-dma-normal-nc.patch), so CPU lines
    // are never allocated in L1/L2/L3 cache. A single outer-shareable barrier drains
    // the write-combining buffer before PCIe DMA reads and orders reads after DMA
    // without paying ~32 dc civac instructions per packet.
    __asm__ volatile("dsb osh" ::: "memory");
}

uint32_t smmuReadCb(void *ctx, unsigned off) {
    return rd32(reinterpret_cast<uintptr_t>(ctx), off);
}

void smmuWriteCb(void *ctx, unsigned off, uint32_t val) {
    wr32(reinterpret_cast<uintptr_t>(ctx), off, val);
}

bool wifiUfsCensus(const char *when, bool compare) {
    if (!gHw.smmu.va) return false;
    const uint32_t smr0 = rd32(gHw.smmu.va, 0x800u);
    const uint32_t s2cr0 = rd32(gHw.smmu.va, 0xc00u);
    const uint32_t cbSctlr = gHw.ufsCbOff ? rd32(gHw.smmu.va, gHw.ufsCbOff + 0x00u) : 0u;
    const uint32_t cbTtbr0 = gHw.ufsCbOff ? rd32(gHw.smmu.va, gHw.ufsCbOff + 0x20u) : 0u;
    const uint32_t cur[4] = { smr0, s2cr0, cbSctlr, cbTtbr0 };

    if (!compare) {
        if (smr0 == 0xffffffffu || s2cr0 == 0xffffffffu ||
            (gHw.ufsCbOff && (cbSctlr == 0xffffffffu || cbTtbr0 == 0xffffffffu))) {
            iceland_power_log("iceland-wifi: SMMU UFS census (%s) all-ones -> aborting\n", when);
            return false;
        }
        memcpy(gHw.saved.ufsCensus, cur, sizeof(cur));
        gHw.saved.ufsCensusValid = true;
        iceland_power_log("iceland-wifi: SMMU UFS census (%s): SMR0=%08x S2CR0=%08x CB0=(%08x,%08x)\n",
                          when, smr0, s2cr0, cbSctlr, cbTtbr0);
        return true;
    }

    const bool ok = gHw.saved.ufsCensusValid && (memcmp(cur, gHw.saved.ufsCensus, sizeof(cur)) == 0);
    iceland_power_log("iceland-wifi: SMMU UFS census (%s): SMR0=%08x S2CR0=%08x CB0=(%08x,%08x) (%s)\n",
                      when, smr0, s2cr0, cbSctlr, cbTtbr0, ok ? "unchanged" : "CHANGED!");
    return ok;
}

bool wifiSmmuMap() {
    if (!mapRegion(kAppsSmmuPa, kAppsSmmuSz, gHw.smmu)) {
        iceland_power_log("iceland-wifi: apps-smmu map failed\n");
        return false;
    }

    const uint32_t idr1 = rd32(gHw.smmu.va, 0x24u);
    const uint32_t ncb = idr1 & 0xffu;
    gHw.smmuPages = 1u << (((idr1 >> 28) & 7u) + 1u);
    const uint32_t s2cr0 = rd32(gHw.smmu.va, 0xc00u);
    if (((s2cr0 >> 16) & 3u) == 0u && (s2cr0 & 0xffu) < ncb) {
        gHw.ufsCbOff = (gHw.smmuPages + (s2cr0 & 0xffu)) * 4096u;
    }

    if (!wifiUfsCensus("before", false)) return false;

    const struct smmu_io sio = { reinterpret_cast<void *>(gHw.smmu.va), smmuReadCb, smmuWriteCb };
    gHw.smmuPlan = smmu_plan_bypass_masked(&sio, kPcie0SidBase, kPcie0SidMask, kWifiDmaPa, kWifiDmaSz);
    if (gHw.smmuPlan.error) {
        iceland_power_log("iceland-wifi: SMMU plan failed: %s (slot=%u bank=%u)\n",
                          gHw.smmuPlan.error, gHw.smmuPlan.slot, gHw.smmuPlan.bank);
        return false;
    }

    if (gHw.smmuPlan.slot == 0u) {
        iceland_power_log("iceland-wifi: SMMU refused slot 0 (reserved for UFS)\n");
        return false;
    }

    gHw.done |= kDoneSmmu;
    const char *err = smmu_configure_bypass_masked(&sio, &gHw.smmuPlan, kPcie0SidBase, kPcie0SidMask);
    if (err) {
        iceland_power_log("iceland-wifi: SMMU configure failed: %s (slot=%u bank=%u)\n",
                          err, gHw.smmuPlan.slot, gHw.smmuPlan.bank);
        return false;
    }

    const uint32_t gfsr = rd32(gHw.smmu.va, 0x48u);
    const uint32_t cbOff = (gHw.smmuPlan.pages + gHw.smmuPlan.bank) * 4096u;
    const uint32_t cbFsr = rd32(gHw.smmu.va, cbOff + 0x58u);
    iceland_power_log("iceland-wifi: SMMU SID 0x%04x/mask 0x%x -> dynamic SMR %u / bypass bank %u (reuse=%d, GFSR=0x%x, FSR=0x%x)\n",
                      kPcie0SidBase, kPcie0SidMask, gHw.smmuPlan.slot, gHw.smmuPlan.bank,
                      gHw.smmuPlan.reuse, gfsr, cbFsr);

    if (!wifiUfsCensus("after-map", true)) return false;
    return true;
}

void wifiSmmuQuiesce(uint32_t d) {
    if (!(d & kDoneSmmu) || !gHw.smmu.va) return;
    const struct smmu_io sio = { reinterpret_cast<void *>(gHw.smmu.va), smmuReadCb, smmuWriteCb };
    smmu_teardown_bypass(&sio, &gHw.smmuPlan);
    (void)wifiUfsCensus("after-quiesce", true);
}

}  // namespace
