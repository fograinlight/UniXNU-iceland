"""Build only the native arm64e kernel from published sources on GitHub macOS.
No private configuration, firmware, prelinking or boot images. Do not deploy.
"""
import concurrent.futures
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import time
import tomllib

SOURCE = {
    'core': ('UniXNU/UniXNU', '46e733132a52b16fb92f12802cfbe244814e6f2b'),
    'device': ('Lolip-Box/UniXNU-iceland-12g', '6cbf2be8752b280cf75cb12bec8ea44671f8ddb4'),
    'soc': ('hzt2476141507/UniXNU-sm8850-common', 'd578c762ea54e31de459954afbee0cd6b9384ebb'),
}
COMPONENTS = {
    'drivers/GopFramebuffer': '2bb3503f0d6206a14011abe5104448e82700f19d',
    'drivers/ArmCpu': '7620b6517dd101e13467d1bf7eb27602ea6b2d2a',
    'drivers/ArmDTPlatform': 'e8bd8d5de395c6cbc00d762c1bef57dbd15a448d',
    'drivers/RamBlock': '00a6e5dd6bb1709e817e13daec7986308cfb6d0f',
    'kits/VerifiedRoot': '974f043d0c71ba2e60331483a41c6c6d35274ee3',
}
REFS = ('xnu', 'libplatform', 'libdispatch', 'libpthread', 'IOStorageFamily',
        'AvailabilityVersions', 'corecrypto-2023')
SKIP = ('-Wno-unnecessary-virtual-specifier', '-Wno-unused-but-set-global')


def need(predicate, why):
    if not predicate:
        raise RuntimeError(why)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def capture(*args, cwd=None):
    return subprocess.check_output(args, cwd=cwd, text=True).strip()


def checkout(entry):
    dst, (repo, revision) = entry
    need(re.fullmatch('[0-9a-f]{40}', revision), repo)
    need(not dst.exists() or not any(dst.iterdir()), str(dst))
    dst.mkdir(parents=True, exist_ok=True)
    git = ['git', '-C', str(dst)]
    subprocess.run(git + ['init', '-q'], check=True)
    for attempt in range(3):
        rc = subprocess.run(git + ['fetch', '-q', '--depth=1', '--no-tags',
                                   'https://github.com/' + repo + '.git', revision]).returncode
        if not rc:
            break
        time.sleep(2 ** attempt)
    need(not rc, 'Public source unavailable: ' + repo)
    subprocess.run(git + ['checkout', '--detach', '-q', 'FETCH_HEAD'], check=True)
    need(capture(*git, 'rev-parse', 'HEAD') == revision, repo)
    print('Locked', repo, revision[:12])


def get_sources(base):
    with concurrent.futures.ThreadPoolExecutor(3) as pool:
        list(pool.map(checkout, [(base / k, v) for k, v in SOURCE.items()]))
        lock = tomllib.loads((base / 'device/unixnu.lock').read_text())['source']
        sources = {base / 'core' / k: ('UniXNU/' + Path(k).name, v) for k, v in COMPONENTS.items()}
        for name in REFS:
            org = 'ONLYA' if name == 'corecrypto-2023' else 'apple-oss-distributions'
            sources[base / 'core/refer' / name] = (org + '/' + name, lock[name]['commit'])
        list(pool.map(checkout, sources.items()))
    return lock


def configure(core, device, lock):
    profile = core / 'profiles/os/macos-27.3-26C5035r/profile.toml'
    settings = tomllib.loads(profile.read_text())
    system, root = settings['os'], settings['root']
    need(system['xnu_revision'] == lock['xnu']['commit'], 'XNU revision mismatch')
    need(system['arch'] == 'arm64e' and system['target'] == 'macosx', 'Wrong kernel platform')
    options = {}
    for cfg in (core / 'profiles/arch/arm64e/configs/common.config',
                core / 'profiles/os/macos-27.3-26C5035r/configs/macos.config',
                device / 'configs/iceland_macos_defconfig'):
        for line in cfg.read_text().splitlines():
            if line.startswith('CONFIG_XNU_'):
                name, value = line.removeprefix('CONFIG_').split('=', 1)
                options[name] = {'y': '1', 'n': '0'}.get(value, value.strip('"'))
    options.update(XNU_NATIVE_LEGACY_DISPLAY='1', XNU_NATIVE_ADRENO='0')
    need(options['XNU_CRYPTO_BOOTSTRAP'] == 'source' and options['XNU_SOURCE_STORAGE'] == '1',
         'Expected native source storage and source bootstrap')
    generated = core / 'build/generated'
    generated.mkdir(parents=True)
    return dict(os.environ, **options, JOBS='3', ZERO_AR_DATE='1', UNIXNU_DEVICE=str(device),
                UNIXNU_XNU_TAG='xnu-' + system['xnu_version'], UNIXNU_XNU_VERSION=system['xnu_version'],
                UNIXNU_XNU_COMMIT=system['xnu_revision'], UNIXNU_XNU_ARCH=system['arch'],
                UNIXNU_XNU_DARWIN=system['darwin'], UNIXNU_IOS_VERSION=system['ios_version'],
                UNIXNU_XNU_TARGET=system['target'], UNIXNU_DRIVERKIT_TAG=system['driverkit_tag'],
                UNIXNU_TRUSTCACHE_TAG=system['trustcache_tag'], UNIXNU_OS_PROFILE=str(profile),
                UNIXNU_PATCH_LIST=str(core / 'build/applied.list'), UNIXNU_GENERATED_DIR=str(generated),
                UNIXNU_IOSTORAGEFAMILY_COMMIT=lock['IOStorageFamily']['commit'],
                UNIXNU_LIBPTHREAD_COMMIT=lock['libpthread']['commit'],
                XNU_OWNER_ROOT_VOLUME_UUID=root['os_volume_uuid'],
                XNU_OWNER_CACHE_VOLUME_UUID=root['systemos_volume_uuid'],
                XNU_OWNER_APP_VOLUME_UUID=root['app_volume_uuid'])


SOLO = r'''/* The caller holds the UFS hardware lock. The scratch buffers are not on
 * the kernel stack. Accept only matching, checksummed GPT copies. */
static uint8_t solo_table[128 * 128] __attribute__((aligned(8)));
static uint8_t solo_header[OPD_SECTOR_SIZE] __attribute__((aligned(8)));
static uint64_t solo_blocks;
static uint64_t solo_limit;

static uint32_t
solo_crc(const uint8_t *p, size_t n)
{
	uint32_t c = ~0U;
	while (n--) {
		c ^= *p++;
		for (unsigned j = 0; j < 8; ++j) {
			c = (c >> 1) ^ ((0U - (c & 1U)) & 0xedb88320U);
		}
	}
	return ~c;
}

static bool
solo_copy(uint64_t blocks, bool backup)
{
	uint64_t pos = backup ? blocks - 1 : 1;
	uint8_t *h = opd_hdr_staging;
	if (blocks < 12 || blocks > 0x100000000ULL ||
	    opd_ufs_read10(pos, 1, h) != 0 || bcmp(h, "EFI PART", 8) != 0 ||
	    *(uint32_t *)(h + 8) != 0x10000 || *(uint32_t *)(h + 12) != 92 ||
	    *(uint64_t *)(h + 24) != pos ||
	    *(uint64_t *)(h + 32) != (backup ? 1 : blocks - 1) ||
	    *(uint32_t *)(h + 84) != 128) {
		return false;
	}
	uint32_t sum = *(uint32_t *)(h + 16);
	*(uint32_t *)(h + 16) = 0;
	uint32_t count = *(uint32_t *)(h + 80);
	if (solo_crc(h, 92) != sum || count == 0 || count > 128) {
		return false;
	}
	uint64_t first = *(uint64_t *)(h + 40), last = *(uint64_t *)(h + 48);
	uint64_t table = *(uint64_t *)(h + 72);
	uint32_t sectors = (count + 31U) / 32U;
	if (first < 2 + sectors || first > last || last >= blocks - 1 - sectors ||
	    table < 2 || table > blocks - 1 - sectors ||
	    (backup ? table <= last : table + sectors > first)) {
		return false;
	}
	if (!backup) {
		bcopy(h, solo_header, 92);
	} else if (bcmp(h + 40, solo_header + 40, 32) ||
	    bcmp(h + 80, solo_header + 80, 12)) {
		return false;
	}
	for (uint32_t i = 0; i < sectors; ++i) {
		if (opd_ufs_read10(table + i, 1, h) != 0) {
			return false;
		}
		uint8_t *dst = solo_table + i * OPD_SECTOR_SIZE;
		if (!backup) {
			bcopy(h, dst, OPD_SECTOR_SIZE);
		} else if (bcmp(h, dst, OPD_SECTOR_SIZE)) {
			return false;
		}
	}
	return solo_crc(solo_table, count * 128U) == *(uint32_t *)(solo_header + 88);
}

static bool
solo_layout(uint64_t blocks, uint64_t *start, uint64_t *end)
{
	if (!solo_copy(blocks, false) || !solo_copy(blocks, true)) {
		return false;
	}
	uint32_t count = *(uint32_t *)(solo_header + 80);
	uint64_t first = *(uint64_t *)(solo_header + 40);
	uint64_t last = *(uint64_t *)(solo_header + 48);
	const uint8_t zero[16] = {0};
	unsigned found = 0, logs = 0;
	for (uint32_t i = 0; i < count; ++i) {
		uint8_t *e = solo_table + 128U * i;
		if (bcmp(e, zero, 16) == 0) {
			continue;
		}
		uint64_t a = *(uint64_t *)(e + 32), b = *(uint64_t *)(e + 40);
		if (a < first || b > last || a > b || !bcmp(e + 16, zero, 16)) {
			return false;
		}
		for (uint32_t j = 0; j < i; ++j) {
			uint8_t *o = solo_table + 128U * j;
			if (bcmp(o, zero, 16) && (bcmp(o + 16, e + 16, 16) == 0 ||
			    (a <= *(uint64_t *)(o + 40) && b >= *(uint64_t *)(o + 32)))) {
				return false;
			}
		}
		const uint16_t *name = (const uint16_t *)(e + 56);
		if (opd_utf16_eq(name, "unixnu")) {
			return false;
		}
		if (opd_utf16_eq(name, "rawdump")) {
			if (a != OPD_LOG_FIRST_LBA || b != OPD_RAWDUMP_LAST_LBA) {
				return false;
			}
			++logs;
		}
		if (opd_utf16_eq(name, "userdata")) {
			*start = a;
			*end = b;
			++found;
		}
	}
	return logs == 1 && found == 1 && *end > *start &&
	    *end - *start + 1 >= OPD_UNIXNU_MIN_SECTORS;
}

/* A normal Android partition must never be published as a root disk.
 * The upper layer also checks the header digest and OS profile pins. */
static uint64_t
solo_root_size(uint64_t first, uint64_t last)
{
	uint8_t *h = opd_hdr_staging;
	if (opd_ufs_read10(first, 1, h) != 0 || bcmp(h, "SHNGROOT", 8) != 0) {
		return 0;
	}
	uint64_t bytes = *(uint64_t *)(h + 16);
	if (bytes < 0x100000ULL || bytes % OPD_SECTOR_SIZE ||
	    bytes / OPD_SECTOR_SIZE > last - first + 1) {
		return 0;
	}
	return bytes / OPD_SECTOR_SIZE;
}

'''


def between(src, left, right, new):
    need(src.count(left) == 1, 'Missing region: ' + left)
    a = src.index(left)
    return src[:a] + new + src[src.index(right, a + len(left)):]


def once(src, before, after):
    need(src.count(before) == 1, 'Changed input: ' + before)
    return src.replace(before, after)


def readonly(work, pkg):
    path = work / 'pexpert/arm/pe_kprintf.c'
    s = path.read_text()
    s = once(s, 'opd_hdr_staging[OPD_SECTOR_SIZE];', 'opd_hdr_staging[OPD_SECTOR_SIZE] __attribute__((aligned(8)));')
    s = between(s, 'static bool\nopd_scan_lun0_gpt_locked(', 'static bool\nopd_verify_gpt_locked(', SOLO)
    s = between(s, '\tuint64_t raw_first = 0, raw_last = 0;', '\treturn opd_gpt_verified;', r'''	uint64_t first = 0, last = 0;
	opd_unixnu_verified = false;
	opd_gpt_verified = solo_layout(blocks, &first, &last);
	solo_limit = 0;
	if (opd_gpt_verified) {
		solo_blocks = blocks;
		solo_limit = solo_root_size(first, last);
		if (solo_limit) {
			opd_unixnu_first_lba = first;
			opd_unixnu_last_lba = last;
			opd_unixnu_sectors = last - first + 1;
			opd_unixnu_verified = true;
		}
	}
''')
    s = once(s, 'opd_scan_lun0_gpt_locked("unixnu", &ux_first, &ux_last, NULL, NULL)',
             'solo_layout(solo_blocks, &ux_first, &ux_last)')
    s = once(s, 'rel_lba >= opd_unixnu_sectors || sectors > opd_unixnu_sectors - rel_lba) {\n\t\treturn -1;\n\t}\n\topd_guardian_ping();',
             'rel_lba >= solo_limit || sectors > solo_limit - rel_lba) {\n\t\treturn -1;\n\t}\n\topd_guardian_ping();')
    s = between(s, '\t/* Zone B: unixnu persistent', '\n}\n', '\treturn false; /* no persistent data writes */')
    s = between(s, '\t\t} else if (lun == OPD_BOOTB_LUN) {', '\t\t} else {', '')
    s = once(s, '\tif (dir == 1) {', '''	if (!cdb || !cdb_len || dir > 2 ||
	    (dir == 0 && cdb[0] != 0x00 && cdb[0] != 0x1b && cdb[0] != 0x35) ||
	    (dir == 2 && cdb[0] != 0x28 && cdb[0] != 0x9e)) {
		return -1;
	}
	if (dir == 1) {''')
    s = once(s, 'opd_unixnu_data_min_lba = opd_unixnu_first_lba + min_rel_lba;',
             'opd_unixnu_data_min_lba = 0; /* immutable source */')
    need('opd_scan_lun0_gpt_locked' not in s and 'Zone B: unixnu persistent' not in s, 'storage edits')
    path.write_text(s)
    path = pkg / 'IcelandSourceStorage.cpp'
    s = path.read_text()
    s = between(s, '    uint32_t persist_arg = 2;', '\n}', '    return 0; /* RAM Data only */')
    s = between(s, '    g_data_store_sectors = (g_unixnu_total_sectors', '    iceland_ufs_io_lock();',
                '    g_data_store_sectors = 0;\n')
    s = once(s, 'IcelandUfs: verified GPT unixnu', 'IcelandUfs: solo read-only SHNGROOT')
    s = once(s, 'IcelandUfs: opd_ufs_unixnu_init failed', 'IcelandUfs: solo no validated SHNGROOT')
    # Expose only the three pinned read-only volumes, in the canonical order.
    s = between(s, '    /* Expose the remaining unused unixnu tail', '    iceland_ufs_io_lock();', '')
    s = once(s, '(version != 1 && version != 2) || count == 0 || count > 8',
             'version != 1 || count != 3')
    s = once(s, '    unsigned num_windows = 0;', '''    unsigned num_windows = 0;
    uint64_t next_min = 0x100000ULL;''')
    s = once(s, 'woff + wsize > image_bytes || (woff & 4095) || (wsize & 511)',
             '''woff < next_min || woff >= image_bytes || !wsize || wsize > image_bytes - woff ||
            (woff & 4095) || (wsize & 4095) || strcmp(wname, kPins[i].name) != 0''')
    s = once(s, '        num_windows++;', '''        if (!sp.volume_uuid[0]) {
            IOFree(hdr, 4096);
            return false;
        }
        next_min = woff + wsize;
        num_windows++;''')
    s = once(s, '    if (num_windows == 0) {','    if (num_windows != 3) {')
    path.write_text(s)


def panel(pkg):
    # Keep only the built-in panel via the firmware framebuffer. No Adreno,
    # DPU reprogramming, private firmware or extra peripheral initialization.
    probe = pkg / 'IcelandLegacyDisplayProbe.cpp'
    s = probe.read_text()
    s = between(s, '    // 1. Software AES provider', '    IOService *display = pendingLegacyDisplay;', '')
    s = between(s, 'extern "C" void iceland_power_log(', '\n', '')
    s = s.replace('iceland_power_log(', 'IOLog(')
    s = once(s, '        iceland_adreno840_irq_diag(girq);', '')
    s = once(s, ' girq=(n=%u fat=0x%x)', '')
    s = once(s, '        uint32_t girq[6] = {};', '')
    s = re.sub(r',\s*girq\[0\], girq\[2\]\);', ');', s)
    need('girq[' not in s, 'unexpected GPU dependency')
    # Darwin kernel links cannot defer optional weak imports to a userspace
    # dynamic loader. Fold the provider-presence tests at compile time.
    # Keep the real call expressions for type checking. A surviving import
    # must still fail the final link. Never publish a fabricated provider.
    disp = pkg / 'dp/NativeLegacyDisplay.cpp'
    d = disp.read_text()
    d = once(d, 'bool icelandDpu=false,directRetired=false;',
             'static constexpr bool icelandDpu=false; bool directRetired=false;')
    d = once(d, 'icelandDpu=useIceland;', 'if (useIceland) return;')
    d = once(d, '(&iceland_dpout_max_width)?iceland_dpout_max_width():2560u', '2560u')
    def absent(text):
        return re.sub(r'(?<!&)&((?:native_adreno_|native_gpu_trace_|iceland_dpu_|iceland_dpout_|iceland_backlight_|iceland_dp_init)\w*)\b',
                      r'static_cast<decltype(&\1)>(nullptr)', text)
    d = absent(d)
    disp.write_text(d)
    s = between(s, '        if (status == kIOReturnSuccess && iceland_backlight_display_power) {', '\n    }', '')
    s = absent(s)
    trace = pkg.parents[1] / 'core/drivers/GopFramebuffer/NativeGpuTrace.h'
    trace.write_text(once(trace.read_text(), 'if(!&native_gpu_trace_record)return;', 'return; /* No GPU tracing provider */'))
    probe.write_text(s)
    recipe = pkg / 'build-iceland-legacy-display.py'
    s = recipe.read_text()
    s = between(s, '    dpu_src = pkg /', '    support_src = out /', '')
    s = between(s, '    # 5. Compile AppleKeyStoreState', '    # 7. Archive', '')
    s = once(s, "out / 'IcelandDpuDirect.o', ", '')
    s = between(s, "        out / 'KeyStoreProbe.o', aks_late,", '    ]', '')
    s = between(s, "        probe_src, abi_path, pkg / 'KeyStoreProbe.cpp'", '    ]',
                '        probe_src, abi_path, support_src, disp_orig, Path(__file__),\n')
    s = between(s, "    print(f'SUCCESS NativeLegacyDisplay+AKS+AES", "if __name__ ==",
                "    print('Verified internal panel and GOP presenter', sha(archive))\n\n\n")
    compile(s, str(recipe), 'exec')
    recipe.write_text(s)


DIAG_SCREEN = r'''/* Diagnostic only. All supplied labels have static lifetime. The periodic
 * worker paints one scanline at a time under the console remap lock. */
void opd_panel_set(unsigned row, const char *label);
void opd_panel_paint(void);

static const char *opd_lines[] = {
    "R22  XNU  |  STORAGE START",
    "UFS     WAIT", "GPT     WAIT", "ROOT    WAIT", "LOG     WAIT",
    "IMAGES  WAIT", "DATA    WAIT", "APFS    WAIT", "MOUNT   WAIT",
    "GRAPH   WAIT", "PANEL   WAIT", "FRAME   WAIT"
};

void
opd_panel_set(unsigned row, const char *label)
{
    if (row < sizeof(opd_lines) / sizeof(opd_lines[0]) && label != NULL) {
        __atomic_store_n(&opd_lines[row], label, __ATOMIC_RELAXED);
    }
}

void
opd_panel_paint(void)
{
    if (!vm_initialized || !vc_progress) {
        return;
    }
    for (unsigned r = 0; r < sizeof(opd_lines) / sizeof(opd_lines[0]); ++r) {
        const char *s = __atomic_load_n(&opd_lines[r], __ATOMIC_RELAXED);
        unsigned len = 0;
        while (len < 28U && s[len] != 0) {
            ++len;
        }
        for (unsigned y = 0; y < 16U; ++y) {
            simple_lock(&vc_progress_lock, LCK_GRP_NULL);
            unsigned w = vinfo.v_width, h = vinfo.v_height, stride = vinfo.v_rowbytes;
            uintptr_t base = (uintptr_t)vinfo.v_baseaddr;
            if (!base || (base & 3U) || vinfo.v_depth != 32 || w < 320U || h < 256U ||
                w > 16384U || h > 16384U || stride < w * 4U || stride > 131072U ||
                (stride & 3U) || base + (uintptr_t)stride * h < base) {
                simple_unlock(&vc_progress_lock);
                return;
            }
            unsigned z = 6U;
            while (z > 1U && (32U + 224U * z > w || 32U + 192U * z > h)) {
                --z;
            }
            unsigned pos = 16U + (r * 16U + y) * z;
            for (unsigned dy = 0; dy < z; ++dy) {
                volatile uint32_t *dst = (volatile uint32_t *)(base + (uintptr_t)(pos + dy) * stride) + 16U;
                for (unsigned x = 0; x < 28U; ++x) {
                    unsigned ch = x < len ? (unsigned char)s[x] : 32U;
                    unsigned bits = iso_font[(ch < 128U ? ch : 63U) * 16U + y];
                    for (unsigned bit = 0; bit < 8U; ++bit) {
                        uint32_t color = (bits & (1U << bit)) ? 0xffffffffU :
                            (r == 0 ? 0xff136147U : 0xff101828U);
                        for (unsigned dx = 0; dx < z; ++dx) {
                            *dst++ = color;
                        }
                    }
                }
            }
            simple_unlock(&vc_progress_lock);
        }
    }
}

'''


def instrument(work, pkg):
    path = work / 'osfmk/console/video_console.c'
    hook = 'void vcattach(void);'
    path.write_text(once(path.read_text(), hook, DIAG_SCREEN + hook))
    decl = 'void opd_panel_set(unsigned, const char *);\n'
    path = work / 'pexpert/arm/pe_kprintf.c'
    s = path.read_text()
    def after(mark, change):
        nonlocal s
        s = once(s, mark, mark + '\n\t' + change)
    def before(mark, change):
        nonlocal s
        s = once(s, mark, change + '\n\t' + mark)
    before('static bool opd_gpt_verified = false;', 'extern ' + decl)
    after('if (!opd_ufs_ensure_mapped()) {', '\topd_panel_set(1, "UFS     MAP FAIL");')
    after('if (!(hce & 1U) || !(hcs & OPD_HCS_DP) || (mcq & 1U)) {',
          '\topd_panel_set(1, (mcq & 1U) ? "UFS     MCQ ON" : "UFS     LINK DOWN");')
    before('uint8_t tur[6] = {0};', 'opd_panel_set(1, "UFS     NOT READY");')
    before('uint8_t cdb16[16] = {0};','opd_panel_set(1, "UFS     CAP FAIL");')
    after('if (blksz != OPD_SECTOR_SIZE || blocks <= OPD_RAWDUMP_LAST_LBA) {',
          '\topd_panel_set(1, blksz ? "UFS     SIZE FAIL" : "UFS     CAP FAIL");')
    before('opd_gpt_verified = solo_layout(blocks, &first, &last);', 'opd_panel_set(1, "UFS     CAP OK");')
    s = once(s, 'if (!solo_copy(blocks, false) || !solo_copy(blocks, true)) {',
             '''opd_panel_set(2, "GPT     PRIMARY FAIL");
	if (!solo_copy(blocks, false)) {
		return false;
	}
	opd_panel_set(2, "GPT     BACKUP FAIL");
	if (!solo_copy(blocks, true)) {''')
    before('unsigned found = 0, logs = 0;', 'opd_panel_set(2, "GPT     LAYOUT FAIL");')
    after('if (a != OPD_LOG_FIRST_LBA || b != OPD_RAWDUMP_LAST_LBA) {',
          '\t\t\t\topd_panel_set(2, "GPT     LOG RANGE FAIL");')
    before('solo_limit = solo_root_size(first, last);', 'opd_panel_set(2, "GPT     BOTH OK");')
    s = once(s, 'if (opd_ufs_read10(first, 1, h) != 0 || bcmp(h, "SHNGROOT", 8) != 0) {',
             '''if (opd_ufs_read10(first, 1, h) != 0) {
		opd_panel_set(3, "ROOT    READ FAIL");
		return 0;
	}
	if (bcmp(h, "SHNGROOT", 8) != 0) {
		opd_panel_set(3, "ROOT    NO SHNGROOT");''')
    after('solo_limit = solo_root_size(first, last);',
          '\tif (solo_limit) { opd_panel_set(3, "ROOT    HEADER SIZE OK"); }')
    after('bytes / OPD_SECTOR_SIZE > last - first + 1) {','\topd_panel_set(3, "ROOT    SIZE FAIL");')
    before('boolean_t intr = panic_mode ? ml_set_interrupts_enabled(FALSE) : FALSE;', 'opd_panel_set(4, "LOG     UFS BLOCK");')
    before('uint64_t total_written = __atomic_load_n(&opd_ring_total, __ATOMIC_RELAXED);','opd_panel_set(4, "LOG     BODY PENDING");')
    after('if (opd_ufs_write10_bounded(cur_lba, secs, opd_chunk_staging, true) != 0) {',
          '\t\t\t\t\topd_panel_set(4, "LOG     BODY FAIL");')
    before('if (opd_ufs_write10_bounded(OPD_LOG_FIRST_LBA, 1, hdr, true) == 0) {',
           'opd_panel_set(4, "LOG     HEADER FAIL");')
    s = once(s, '(void)opd_ufs_scsi(0, sync10, 10, 0, 0, 0);',
             'opd_panel_set(4, opd_ufs_scsi(0, sync10, 10, 0, 0, 0) == 0 ? "LOG     SYNC OK" : "LOG     SYNC FAIL");')
    after('if (strcmp(tag, "xnu-post-iokit") == 0) {', '\topd_panel_set(0, "R22  XNU  |  IOKIT DONE");')
    before('opd_cp_append("cp=");','''if (strcmp(tag, "xnu-pre-mountroot") == 0) {
		opd_panel_set(8, "MOUNT   ENTER");
	} else if (strcmp(tag, "xnu-post-mountroot") == 0) {
		opd_panel_set(8, "MOUNT   OK PRE-AUTH");
	}''')
    s = once(s, 'if (!opd_gpt_verified) {\n\t\t\t(void)opd_verify_gpt_locked();',
             'if (!opd_gpt_verified) {\n\t\t\topd_panel_set(4, "LOG     GPT BLOCK");\n\t\t\t(void)opd_verify_gpt_locked();')
    path.write_text(s)

    path = pkg / 'IcelandSourceStorage.cpp'
    s = path.read_text().replace('extern "C" {', 'static uint32_t opd_diag;\nextern "C" {\n' + decl + 'void opd_panel_paint(void);', 1)
    after('g_hb_ticks++;', 'if (opd_diag == 1U) { opd_panel_paint(); }')
    before('g_hb_call = thread_call_allocate(heartbeat_tick, nullptr);',
           '(void)PE_parse_boot_argn("opd-panel", &opd_diag, sizeof(opd_diag));')
    before('iceland_ufs_io_lock();\n    int ufs_rc', 'if (opd_diag == 1U) { opd_panel_paint(); }')
    before('uint8_t *hdr = static_cast<uint8_t *>(IOMalloc(4096));','opd_panel_set(5, "IMAGES  HEADER CHECK");')
    before("/* Load Apple's prelinked IOStorageFamily", 'opd_panel_set(5, "IMAGES  PROFILE OK");')
    before('for (unsigned i = 0; i < num_windows; ++i) {','unsigned published = 0;')
    after('IOService *win = iceland_create_ufs_window(&specs[i], this);',
          '    if (win) { ++published; }\n        opd_panel_set(5, published == 3 ? "IMAGES  3 PUBLISHED" : "IMAGES  INCOMPLETE");')
    after('IOService *ram = iceland_create_ram_block(this);','opd_panel_set(6, ram ? "DATA    RAM DEVICE" : "DATA    RAM FAIL");')
    path.write_text(s)

    path = pkg / 'IcelandLegacyDisplayProbe.cpp'
    s = path.read_text().replace('extern "C" {', 'extern "C" {\n' + decl, 1)
    after('void native_legacy_display_checkpoint(void) {',
          'opd_panel_set(10, native_legacy_stage == 10 ? "PANEL   STAGE 10" : "PANEL   PROBING");')
    after('native_legacy_frame_count = n + 1;', 'opd_panel_set(11, "FRAME   CALLBACK");')
    path.write_text(s)

    path = work / 'bsd/kern/bsd_init.c'
    s = path.read_text()
    for mark, var, idx, name in [('com.apple.filesystems.apfs', 'native_apfs_load_status', 7, 'APFS'),
                                 ('com.apple.iokit.IOMobileGraphicsFamily', 'native_mobile_graphics_load_status', 9, 'GRAPH')]:
        after(var + ' = OSKextLoadKextWithIdentifier("' + mark + '");',
              '{ extern ' + decl.strip() + ' opd_panel_set(' + str(idx) + ', ' + var + ' == 0 ? "' + name + '    LOAD OK" : "' + name + '    LOAD FAIL"); }')
    after('opd2513_ufs_checkpoint("xnu-post-mountroot"); }\n\t\t\tbreak;\n\t\t}',
          '\t{ extern ' + decl.strip() + ' opd_panel_set(8, "MOUNT   FAILED"); }')
    path.write_text(s)


def prepare(base):
    core, device = base / 'core', base / 'device'
    work = core / '.cache/xnu-work'
    work.parent.mkdir(exist_ok=True)
    subprocess.run(['git', 'clone', '-q', '--shared', core / 'refer/xnu', work], check=True)
    arch = core / 'profiles/arch/arm64e'
    manifests = (arch / 'patches/xnu/series',
                 base / 'soc/patches/xnu-12377/series',
                 core / 'profiles/os/macos-27.3-26C5035r/patches/xnu/series',
                 device / 'patches/xnu-12377/series')
    # Retain the original security config. The optional performance patch
    # requires a different machine config and is omitted with its prerequisites.
    # The board shutdown hook is paired with IcelandPlatformPower in the
    # full desktop archive. Keep native XNU shutdown in this kernel-only job.
    omit = {'iceland-shutdown-watchdog.patch', 'zzyc-owner-skip-launch-constraints.patch',
            'macos-disable-ios-cs-enforcement.patch', 'macos-perf-strip-dev-overhead.patch'}
    selected = []
    for series in manifests:
        for line in series.read_text().splitlines():
            ref = line.strip()
            if not ref or ref.startswith('#'):
                continue
            path = (arch / ref[5:] if ref.startswith('arch:') else series.parent / ref).resolve()
            if path.name in omit:
                continue
            need(path.is_relative_to(base) and path.is_file() and path.suffix == '.patch'
                 and path not in selected, 'Bad upstream series entry ' + ref)
            selected.append(path)
    need(len(selected) == 158, 'Upstream patch sequence changed')
    for path in selected:
        subprocess.run(['git', 'apply', '--whitespace=nowarn', path], cwd=work, check=True)
    (core / 'build/applied.list').write_text(''.join(str(p) + chr(10) for p in selected))
    print('Applied', len(selected), 'public patches')
    readonly(work, device / 'package')
    panel(device / 'package')
    instrument(work, device / 'package')
    for path in (core / 'scripts').glob('*'):
        if path.suffix not in ('.sh', '.py') or not path.is_file():
            continue
        old = path.read_text()
        new = old
        for flag in SKIP:
            new = new.replace("'" + flag + "',", '').replace(', ' + "'" + flag + "'", '')
            new = new.replace(' ' + flag, '')
        if new != old:
            if path.suffix == '.py':
                compile(new, str(path), 'exec')
            path.write_text(new)


def build(core, device, env):
    obj = core / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837'
    baseline = ['bash', 'scripts/build-xnu-4k-baseline.sh']
    def run(cmd, bootstrap=False):
        print('Running', ' '.join(map(str, cmd)), 'bootstrap' if bootstrap else '')
        log = core.parent / 'current.log'
        with log.open('wb') as stream:
            proc = subprocess.Popen(cmd, cwd=core, stdout=stream, stderr=subprocess.STDOUT,
                                    env=dict(env, XNU_BOOTSTRAP='1' if bootstrap else '0'))
            while True:
                try:
                    rc = proc.wait(45)
                    break
                except subprocess.TimeoutExpired:
                    print('Progress:', sum(1 for f in obj.rglob('*') if f.suffix in ('.o', '.cpo')),
                          'kernel objects')
        if rc:
            report = log.read_text(errors='replace').splitlines()
            if bootstrap and (obj / 'iokit/DEVELOPMENT/IOPlatformExpert.cpo.json').is_file() and (
                    obj / 'osfmk/DEVELOPMENT/startup.o.json').is_file() and (
                    any('Undefined symbols' in line or 'undefined symbol:' in line for line in report)
                    and not any(' error: ' in line and 'linker command' not in line and
                                not line.startswith('ld:') for line in report)):
                print('Compile records ready. Linking after the source archives are built.')
                return
            for line in [s for s in report if 'error:' in s or 'fatal:' in s][:12] + [s for s in report if 'referenced from:' in s][:80] + report[-38:]:
                print(' |', line[:550])
            raise RuntimeError('Build step failed: ' + str(cmd[1]))
    run(baseline, bootstrap=True)
    for recipe in (['prepare-storage-headers.py'], ['build-corecrypto-14.py'],
                   ['build-corecrypto-14.py', '--namespace'], ['build-arm-driver.py', 'ArmDTPlatform'],
                   ['build-arm-driver.py', 'ArmCpu'], ['build-libpthread-kernel.py']):
        run([sys.executable, core / 'scripts' / recipe[0], *recipe[1:]])
    run([sys.executable, device / 'package/build-iceland-source-storage.py',
         '--tree', core, '--device', device])
    run([sys.executable, device / 'package/build-iceland-legacy-display.py',
         '--tree', core, '--device', device])
    run(baseline)
    return obj / 'mach.development.bcm2837.unstripped'


def verify(kernel):
    with kernel.open('rb') as f:
        magic, cpu, subtype, kind = struct.unpack('<4I', f.read(16))
    need((magic, cpu, subtype & 255, kind) == (0xfeedfacf, 0x100000c, 2, 2), 'Not an arm64e executable')
    symbols = set(capture('xcrun', 'nm', '-j', '-U', kernel).splitlines())
    required = {'_opd_panel_set', '_opd_panel_paint', '_native_ufs_part_read', '_bsd_init', '_opd_ufs_unixnu_init',
                '_native_legacy_display_probe', '_native_legacy_display_late_probe'}
    need(required <= symbols, 'Missing symbols ' + str(required - symbols))
    result = Path('result')
    result.mkdir()
    record = dict(sha256=sha(kernel), arch='arm64e', kind='MH_EXECUTE', upstream_reference=False, solo_readonly=True, panel_gop=True,
                  local_storage_driver=False, prelinked=False, boot_verified=False, flash_ready=False,
                  commit=os.environ['GITHUB_SHA'], xcode=capture('xcodebuild', '-version'),
                  sources=SOURCE, checked_symbols=sorted(required))
    shutil.copyfile(kernel, result / 'kernel.native')
    (result / 'verified.json').write_text(json.dumps(record, indent=2) + '\n')
    print('Native compile/link verified', record['sha256'])


if __name__ == '__main__':
    need(sys.platform == 'darwin' and os.environ.get('GITHUB_ACTIONS') == 'true', 'GitHub macOS only')
    base = Path(tempfile.mkdtemp(prefix='native-', dir=os.environ['RUNNER_TEMP'])).resolve()
    lock = get_sources(base)
    environment = configure(base / 'core', base / 'device', lock)
    prepare(base)
    verify(build(base / 'core', base / 'device', environment))
