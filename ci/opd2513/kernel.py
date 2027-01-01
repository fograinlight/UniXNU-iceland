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
    "GRAPH   WAIT", "PANEL   WAIT", "FRAME   WAIT", "TOUCH   WAIT"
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
            while (z > 1U && (32U + 224U * z > w || 32U + 208U * z > h)) {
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


# Only public, revision-locked components. Touch firmware is an empty data
# region until a separate offline packaging step on the owner's machine.
EXTRA = {
    'QcomGeniSpi':'eac47baefe6a5d2368a70351e6ad1b6361bedbe2',
    'ShengHidInput':'114061452959a547aaa08f9ca5aa54033394ca2f',
    'QcomDwc3':'d4e96f322ed9cbf32845d08db6da24e09bb77ca8',
    'QcaBluetooth':'a47409377c4f150fa8a92e5c6199a1c9bb376e2b',
    'QcomIris':'99942ebc94a8c3bfff8217fae3c12af66b0a4817',
    'Ath12kWifi':'61c3fac122ccfdc54c4adc70eae93c545918928c',
}
SOURCE['sheng']=('UniXNU/UniXNU-sheng','d08f67e108e3a123ad42b42c308fbc417da20951')
COMPONENTS['kits/ArmSmmu4K']='83969cd874503e65997ff7639f7dcf3d0a92cd17'
REFS += ('IOHIDFamily',)
GROUPS = ['touch', 'usb', 'audio', 'bluetooth', 'power', 'dp', 'camera', 'video']
SYMS = dict(touch='iceland_touch_probe',usb='iceland_usb_probe',audio='iceland_audio_probe',
            bluetooth='iceland_bluetooth_probe',power='iceland_power_probe',
            dp='iceland_dp_init',camera='iceland_camera_init',video='iceland_video_probe',
            wifi='iceland_wifi_probe')


def source_deps(base):
    core=base/'core'
    c=base/'checkouts'
    c.mkdir()
    (c/'UniXNU').symlink_to(core,target_is_directory=True)
    (c/'UniXNU-sheng').symlink_to(base/'sheng',target_is_directory=True)
    with concurrent.futures.ThreadPoolExecutor(4) as pool:
        items=[(base/('core' if name=='QcomGeniSpi' else 'sheng')/'drivers'/name,
                ('UniXNU/'+name,rev)) for name,rev in EXTRA.items()]
        list(pool.map(checkout,items))


def prepare_net(base,env):
    src=base/'sheng'
    recipe=src/'scripts/build-ath12k-wifi.py'
    cmd=once(recipe.read_text(),'from kernel_target import TRIPLE',
             "import os; TRIPLE = 'arm64e-apple-ios'+os.environ['UNIXNU_IOS_VERSION']")
    old=next(l for l in cmd.splitlines() if l.startswith("llvm = Path(subprocess.run(['brew'"))
    cmd=once(cmd,old,"import shutil\nllvm = Path(shutil.which('llvm-objcopy')).resolve().parent")
    recipe.write_text(cmd)
    # The upstream ref is a moving branch. Pre-stage the locked revision
    # and let the driver's own resolver verify the commit and source files.
    module=src/'drivers/Ath12kWifi'
    fb=json.loads((module/'tools/source-lock.json').read_text())['freebsd']
    need(fb['url']=='https://github.com/freebsd/freebsd-src.git' and
         re.fullmatch('[0-9a-f]{40}',fb['commit']),'unexpected FreeBSD input')
    dst=module/'deps/freebsd'
    dst.mkdir(parents=True)
    git=['git','-C',str(dst)]
    for args in [['init','-q'],['remote','add','origin',fb['url']],
                 ['config','remote.origin.promisor','true'],
                 ['config','remote.origin.partialclonefilter','blob:none'],
                 ['fetch','--quiet','--no-tags','--depth=1','--filter=blob:none','origin',fb['commit']],
                 ['sparse-checkout','init','--cone'],['checkout','-q','--detach','FETCH_HEAD']]:
        subprocess.run(git+args,check=True,timeout=140)
    need(capture(*git,'rev-parse','HEAD')==fb['commit'],'FreeBSD revision')
    path=base/'ath-obj'
    env['ICELAND_ATH12K_OBJS_DIR']=str(path)
    with (base/'ath.log').open('wb') as h:
        rc=subprocess.run([sys.executable,recipe,src/'drivers/Ath12kWifi',path],env=env,
                          cwd=src,stdout=h,stderr=subprocess.STDOUT,timeout=780).returncode
    if rc:
        print('WiFi prerequisite error:', (base/'ath.log').read_text(errors='replace')[-1300:])
    return rc==0 and bool(list(path.glob('*.o')))


def prepare_iris(base):
    import urllib.request
    q=base/'sheng/drivers/QcomIris'
    linux=json.loads((q/'tools/source-lock.json').read_text())['linux']
    rev=linux['commit']
    need(re.fullmatch('[a-f0-9]{40}',rev),'linux revision')
    for rel,expected in linux['files'].items():
        p=q/'deps/linux'/rel
        need(p.resolve().is_relative_to(q.resolve()) and p.suffix in ('.c','.h'),'iris input')
        p.parent.mkdir(exist_ok=True,parents=True)
        url='https://raw.githubusercontent.com/gregkh/linux/'+rev+'/'+rel
        for attempt in range(3):
            try:
                with urllib.request.urlopen(url,timeout=35) as f:
                    data=f.read(2000000)
                break
            except OSError:
                if attempt==2: raise
                time.sleep(2)
        need(hashlib.sha256(data).hexdigest()==expected,'iris source mismatch')
        p.write_bytes(data)
    return True


def extend_board(work,pkg):
    # Use the public board builders, excluding slot switching and persistent syscfg.
    recipe=pkg/'build-iceland-legacy-display.py'
    template=recipe.read_text()
    for group in GROUPS:
        path=pkg/group/('build_'+group+'.py')
        code=path.read_text().replace('ws_root = pkg.parents[2]', 'ws_root = pkg.parents[1]')
        if group=='touch':
            code=between(code,'    fw_path = ws_root /','    fw_s = touch_out /',
                "    fw_data = b'UNIXNU_LOCAL_NVT_DATA_V1' .ljust(327680,b'\\x00')\n"
                "    fw_bin = touch_out / 'empty-slot.bin'\n    fw_bin.write_bytes(fw_data)\n")
            code=once(code,"f'.long {len(fw_data)}\\n'","'.long 0\\n'")
        if group=='power':
            code=between(code,'    # IcelandBootBSwitch.c','    objs = [','')
            code='\n'.join(l for l in code.splitlines() if 'IcelandBootBSwitch' not in l and
                         'IcelandSysCfg' not in l and 'BootBSwitch+' not in l)+'\n'
            code=once(code,'sleep_o, bootb_o, syscfg_late,','sleep_o,')
        compile(code,str(path),'exec')
        path.write_text(code)
    plat=pkg/'power/IcelandPlatformPower.cpp'
    plat.write_text(once(once(plat.read_text(),'    iceland_bootb_probe();',''),
                         '    iceland_syscfg_probe();',''))
    # This GOP build does not supply the direct display or GPU hooks.
    # Keep the board's own "unavailable" branch for these optional calls.
    for name in ['IcelandBacklight','IcelandBatteryProbe','IcelandCpuFreqProbe','IcelandThermalLevel']:
        path=pkg/'power'/(name+'.cpp')
        src=path.read_text()
        src=re.sub(r'(?<![\w&])&?(iceland_(?:gpu_(?:input_boost|telemetry)|dpu_(?:dfps|ubwc)_\w+))\b(?!\s*\()',
                   r'static_cast<decltype(&\1)>(nullptr)',src)
        path.write_text(src)
    net=pkg/'wifi/IcelandWifiNet.cpp'
    # BootUiTraceProbe is not part of this build. Do not kick processors or
    # sample other threads from the optional Wi-Fi debug counter reporter.
    net_code=between(net.read_text(),"    // Where the interface's input thread",'\n  }\n  nw_buffer_stats','')
    net_code=between(net_code,'  if (stalled > 3) return;', '\n}', '  (void)stalled;')
    net.write_text(net_code)
    return template


def add_inputs(pkg):
    path=pkg/'touch/IcelandTouchProbe.cpp'
    s=once(path.read_text(),'extern "C" void iceland_touch_probe(void) {',
           '''extern "C" void iceland_touch_probe(void) {
    static unsigned began = 0;''')
    s=once(s,'    const unsigned stage = static_cast<unsigned>(reinterpret_cast<uintptr_t>(arg));',
           '    const unsigned stage = static_cast<unsigned>(reinterpret_cast<uintptr_t>(arg));\n    opd_panel_set(12,"TOUCH   WORKER");')
    s='extern "C" void opd_panel_set(unsigned, const char *);\n'+s
    for a,b in [('    if (stage < 2u)', '    opd_panel_set(12,"TOUCH   CLOCK CHECK");'),
                ('    if (stage < 3u)', '    opd_panel_set(12,"TOUCH   SPI CHECK");'),
                ('    if (stage < 4u)', '    opd_panel_set(12,rc ? "TOUCH   ID FAIL" : "TOUCH   ID OK");'),
                ('    rc = nvt_download_firmware_nt36536(&s->chip, &fw);','    opd_panel_set(12,"TOUCH   FW START");')]:
        if a in s:s=once(s,a,b+'\n'+a)
    s=once(s,'    if (stage < 3u || !clkOk || rc != 0)',
           '    opd_panel_set(12,(!clkOk || rc) ? "TOUCH   SPI FAIL" : "TOUCH   SPI OK");\n    if (stage < 3u || !clkOk || rc != 0)')
    s=once(s,'    if (stage < 4u || rc != 0)',
           '    opd_panel_set(12,rc ? "TOUCH   ID FAIL" : "TOUCH   ID OK");\n    if (stage < 4u || rc != 0)')
    anchor='    rc = nvt_download_firmware_nt36536(&s->chip, &fw);'
    s=once(s,anchor,anchor+'\n    if (rc != 0) { opd_panel_set(12,"TOUCH   FW FAIL"); }')
    anchor='    int infoRc = nvt_get_fw_info_nt36536(&s->chip, &info);'
    s=once(s,anchor,anchor+'\n    opd_panel_set(12,infoRc ? "TOUCH   INFO FAIL" : "TOUCH   FW INFO OK");')
    s=once(s,'    native_touch_count = count;',
           '    if (count) { opd_panel_set(12,"TOUCH   CONTACT"); }\n    native_touch_count = count;')
    anchor='    if (kernel_thread_start(touchWorker,'
    s=once(s,anchor,'''    if (!iceland_touch_fw_size || iceland_touch_fw_size > 327680U ||
        __atomic_exchange_n(&began,1U,__ATOMIC_ACQ_REL)) return;
    opd_panel_set(12,"TOUCH   SCHEDULED");
'''+anchor)
    path.write_text(s)
    path=pkg/'IcelandSourceStorage.cpp'
    s=once(path.read_text(),'static uint32_t opd_diag;', 'extern "C" void iceland_touch_probe(void);\nstatic uint32_t opd_diag;')
    s=once(s,'    uint32_t elapsed = g_hb_ticks;', '''    uint32_t elapsed = g_hb_ticks;
    if (elapsed == 1U && opd_diag == 1U) { iceland_touch_probe(); }''')
    path.write_text(s)



def early23(work):
    def read(p):return p.read_text()
    def put(rel,value): (work/rel[4:]).write_text(value)
    # Screen evidence from XNU itself, before NativeUfs starts. The early paint
    # uses the console's existing mapping only, on the boot CPU, before vcattach.
    v=read(work/'osfmk/console/video_console.c')
    v=once(v,'R22  XNU  |  STORAGE START','R23  XNU  |  CONSOLE')
    v=once(v,'void\nopd_panel_paint(void)\n{\n    if (!vm_initialized || !vc_progress) {',
        'static void\nopd_panel_render(boolean_t early)\n{\n    if (early ? vm_initialized : (!vm_initialized || !vc_progress)) {')
    i=v.index('static void\nopd_panel_render(')
    end=v.index('void vcattach(void);',i)
    body=v[i:end]
    for fn in ['simple_lock(&vc_progress_lock, LCK_GRP_NULL);','simple_unlock(&vc_progress_lock);']:
        need(body.count(fn)==(1 if fn.startswith('simple_lock(') else 2),'console lock drift')
        body=body.replace(fn,'if (!early) { '+fn+' }')
    v=v[:i]+body+'''void
opd_panel_paint(void)
{
    opd_panel_render(FALSE);
}

void opd_panel_boot_console(void);
void
opd_panel_boot_console(void)
{
    opd_panel_render(TRUE);
}

'''+v[end:]
    put('xnu/osfmk/console/video_console.c',v)
    a=read(work/'osfmk/arm/arm_init.c')
    a=once(a,'\tPE_create_console();','''	PE_create_console();
	{
		uint32_t diag_enabled = 0;
		if (PE_parse_boot_argn("opd-panel", &diag_enabled, sizeof(diag_enabled)) && diag_enabled == 1U) {
			extern void opd_panel_boot_console(void);
			opd_panel_boot_console();
		}
	}''')
    put('xnu/osfmk/arm/arm_init.c',a)
    pe=read(work/'pexpert/arm/pe_init.c')
    anchor='\tif (kdebug_enable && kdebug_debugid_enabled(IOKDBG_CODE(DBG_BOOTER, 0))) {'
    pe=once(pe,anchor,'''	{
		uint32_t diag_enabled = 0;
		if (PE_parse_boot_argn("opd-panel", &diag_enabled, sizeof(diag_enabled)) && diag_enabled == 1U) {
			extern void opd_panel_set(unsigned, const char *);
			extern void opd_panel_paint(void);
			opd_panel_set(0, "R23  XNU  |  IOKIT INIT");
			opd_panel_paint();
		}
	}
'''+anchor)
    put('xnu/pexpert/arm/pe_init.c',pe)
    pp=read(work/'pexpert/arm/pe_kprintf.c')
    pp=once(pp,'R22  XNU  |  IOKIT DONE','R23  XNU  |  IOKIT DONE')
    need(pp.replace('R23  XNU','R22  XNU')==read(work/'pexpert/arm/pe_kprintf.c'),'storage code changed')
    put('xnu/pexpert/arm/pe_kprintf.c',pp)


def restore_groups(pkg,template):
    recipe=pkg/'build-iceland-legacy-display.py'
    probe=pkg/'IcelandLegacyDisplayProbe.cpp'
    builder=recipe.read_text().replace("res.stdout[-5000:]","res.stdout[-100000:]")
    code=probe.read_text()
    order=['touch','usb','audio','wifi','bluetooth','power',None,'dp','video','camera']
    def emit():
        sections="""    iommu_dir=tree/'kits/ArmSmmu4K'
    iommu_objects=[]
    for part in ('','Audit','Context','Live','Mmio','Program','Streams','TableMemory'):
        name='ArmSmmu4K'+part
        obj=out/(name+'.o')
        compile_c(iommu_dir/(name+'.c'),obj,['-I',str(iommu_dir)])
        iommu_objects.append(obj)
"""
        objs='        *iommu_objects,\n'
        if 'dp' in GROUPS:
            direct=(pkg/'IcelandDpuDirect.cpp').read_text()
            width=next(l for l in direct.splitlines() if l.startswith('constexpr uint32_t kDpoMaxW '))
            i=direct.index('extern "C" uint32_t iceland_dpout_max_width(void) {')
            part=direct[i:direct.index('\n}',i)+2]
            need('2560u;' in width and 'return kDpoMaxW;' in part,'upstream mode limit changed')
            (pkg/'panel_limit.cpp').write_text('#include <stdint.h>\nextern "C" uint32_t iceland_dpout_max_width(void);\n'+width+'\n'+part+'\n')
            sections+="    compile_cpp(pkg/'panel_limit.cpp',out/'panel_limit.o')\n"
            objs+="        out/'panel_limit.o',\n"
        if 'wifi' not in GROUPS:
            for rel,guard in [('power/IcelandPlatformPower.cpp','iceland_wifi_pcie_quiesce'),
                              ('power/IcelandSleep.cpp','iceland_wifi_net_sleep'),
                              ('bluetooth/IcelandBluetoothProbe.cpp','&native_wifi_stats[0] != nullptr')]:
                p=pkg/rel
                s=p.read_text()
                if rel.startswith('power'):
                    s=s.replace('if ('+guard+') '+guard+'(', 'if (false) '+guard+'(')
                else:
                    s=s.replace(guard,'false')
                p.write_text(s)
        if 'wifi' in GROUPS:
            start=template.index('    # 6b. Compile ShengEthernet')
            end=template.index('    # 6b. NativeSoftGpu',start)
            sections += "    print('Building optional Ethernet',flush=True)\n"+template[start:end]
            objs += "        eth_late, eth_out / 'eth-bindings.o', eth_out / 'eth-addresses.o',\n"
        for i,name in enumerate(order):
            if name not in GROUPS: continue
            left='    # 6'+chr(99+i)+'.'
            right='    # 6'+chr(100+i)+'.' if i<9 else '    # 7. Archive'
            sections+=template[template.index(left):template.index(right)]
            objs+='        *'+('bt' if name=='bluetooth' else name)+'_objs,\n'
        s=once(builder,'    # 7. Archive',sections+'    # 7. Archive')
        s=once(s,'gop_late,\n    ]','gop_late,\n'+objs+'    ]')
        compile(s,str(recipe),'exec')
        recipe.write_text(s)
        calls='''    iceland_hid_probe();
    iceland_touch_probe();
    unsigned boardExtra = 0;
    (void)PE_parse_boot_argn("opd-extra",&boardExtra,sizeof(boardExtra));
'''
        if 'wifi' in GROUPS:
            calls+='    if (boardExtra & 4U) { sheng_ethernet_probe(); }\n'
        for i,name in enumerate(['usb','audio','wifi','bluetooth','power','dp','video','camera']):
            if name in GROUPS:
                calls+='    if (boardExtra & %dU) { %s(); }\n' % (1<<i,SYMS[name])
        anchor='    IOService *display = pendingLegacyDisplay;'
        probe.write_text(once(code,anchor,calls+anchor))
    emit()
    return emit



def boot24(work):
    # Match the working native 4 KiB configuration. Two roots and up to
    # sixteen L2 tables for each map. Keep both assembly capacity guards.
    path=work/'osfmk/arm/pmap/pmap.h'
    h=path.read_text()
    branch='#elif !defined(APPLE_ARM64_ARCH_FAMILY) && !__ARM_16K_PG__'
    old='#define BOOTSTRAP_TABLE_SIZE (ARM_PGBYTES * 16)'
    need(h.count(old)==1 and branch in h and
         '#endif' not in h[h.index(branch):h.index(old)] and h.index(branch)<h.index(old),
         'unexpected native bootstrap pool')
    h=once(h,old,'#define BOOTSTRAP_TABLE_SIZE (ARM_PGBYTES * 34)')
    h=h.replace('up to seven L2 pages per 6 GiB mapping','up to sixteen L2 pages per mapping')
    path.write_text(h)
    need('DECLARE("BOOTSTRAP_TABLE_BYTES", BOOTSTRAP_TABLE_SIZE)' in
         (work/'osfmk/arm64/genassym.c').read_text(),'missing pool declaration')
    # The entry stripe uses only the validated GOP surface from boot_args.
    # The diagnostic profile places the opt-in token at byte 227 in CommandLine.
    # Byte loads work before the MMU is on. A profile change disables the stripe.
    path=work/'osfmk/arm64/start.s'
    start=path.read_text()
    anchor='\t// Get the kernel memory parameters from the boot args\n\tldr\t\tx22, [x20, BA_VIRT_BASE]'
    pos=start.index(anchor,start.index('LEXT(start_first_cpu)'))
    check=''.join('\tldrb w9, [x20, #%d]\n\tcmp w9, #%d\n\tb.ne Lsolo_skip_stripe\n' %
                  (0x6c+226+i,c) for i,c in enumerate(b' opd-panel=1 '))
    stripe=check+'''	// Boot CPU only, after the exception vectors and before MMU enable.
	// No calls or stack. Use scratch registers x9-x17 only.
	mrs x9, SCTLR_EL1
	tbnz x9, #0, Lsolo_skip_stripe
	ldr x9, [x20, #0x28]
	cbz x9, Lsolo_skip_stripe
	tst x9, #3
	b.ne Lsolo_skip_stripe
	ldr x10, [x20, #0x30]
	cmp x10, #1
	b.ne Lsolo_skip_stripe
	ldr x10, [x20, #0x50]
	cmp x10, #32
	b.ne Lsolo_skip_stripe
	ldr x10, [x20, #0x38]
	tst x10, #3
	b.ne Lsolo_skip_stripe
	cmp x10, #32, lsl #12
	b.hi Lsolo_skip_stripe
	ldr x11, [x20, #0x40]
	ldr x12, [x20, #0x48]
	cmp x11, #320
	b.lo Lsolo_skip_stripe
	cmp x12, #256
	b.lo Lsolo_skip_stripe
	cmp x11, #4, lsl #12
	b.hi Lsolo_skip_stripe
	cmp x12, #4, lsl #12
	b.hi Lsolo_skip_stripe
	cmp x10, x11, lsl #2
	b.lo Lsolo_skip_stripe
	mul x13, x10, x12
	adds x13, x9, x13
	b.cs Lsolo_skip_stripe
	sub x11, x11, #304
	sub x12, x12, #60
	madd x13, x12, x10, x9
	add x13, x13, x11, lsl #2
	movz w14, #0xe000
	movk w14, #0xffff, lsl #16
	mov x15, #36
Lsolo_stripe_row:
	mov x16, #640
Lsolo_stripe_pixel:
	subs x16, x16, #4
	str w14, [x13, x16]
	b.ne Lsolo_stripe_pixel
	add x13, x13, x10
	subs x15, x15, #1
	b.ne Lsolo_stripe_row
	dsb sy
Lsolo_skip_stripe:
'''
    path.write_text(start[:pos]+stripe+start[pos:])
    # Preserve stock console ordering. Defer the board's first storage operation
    # until the existing console mapping can show its progress without a disk.
    path=work/'osfmk/arm/arm_init.c'
    a=path.read_text()
    a=once(a,'''		if (PE_parse_boot_argn("opd-panel", &diag_enabled, sizeof(diag_enabled)) && diag_enabled == 1U) {
			extern void opd_panel_boot_console(void);
			opd_panel_boot_console();
		}''','''		extern void opd_panel_boot_console(void);
		extern void opd2513_ufs_early_init(unsigned);
		if (PE_parse_boot_argn("opd-panel", &diag_enabled, sizeof(diag_enabled)) && diag_enabled == 1U) {
			opd_panel_boot_console();
		} else {
			diag_enabled = 0;
		}
		opd2513_ufs_early_init(diag_enabled);''')
    path.write_text(a)
    path=work/'osfmk/console/video_console.c'
    v=once(path.read_text(),'R23  XNU  |  CONSOLE','R25 XNU 01 BEFORE UFS')
    path.write_text(v)
    path=work/'pexpert/arm/pe_init.c'
    path.write_text(once(path.read_text(),'R23  XNU  |  IOKIT INIT','R25 XNU 08 IOKIT INIT'))
    path=work/'pexpert/arm/pe_kprintf.c'
    s=once(path.read_text(),'R23  XNU  |  IOKIT DONE','R25 XNU 09 IOKIT DONE')
    s=once(s,'STARTUP(KPRINTF, STARTUP_RANK_LAST, opd2513_ufs_early_init);','')
    s=once(s,'extern void opd_panel_set(unsigned, const char *);','''extern void opd_panel_set(unsigned, const char *);
extern void opd_panel_boot_console(void);
static bool solo_painting_boot;
static void
solo_boot_step(const char *title)
{
	if (solo_painting_boot) {
		opd_panel_set(0, title);
		opd_panel_boot_console();
	}
}''')
    s=once(s,'__startup_func\nstatic void\nopd2513_ufs_early_init(void)\n{','''void opd2513_ufs_early_init(unsigned diag);
__startup_func
void
opd2513_ufs_early_init(unsigned diag)
{''')
    s=once(s,'\topd_vm_ready = true;', '''	solo_painting_boot = diag == 1U;
	opd_vm_ready = true;''')
    s=once(s,'\topd_el1_pac_probe();','''	opd_el1_pac_probe();
	solo_boot_step("R25 XNU 02 UFS READY CHECK");''')
    s=once(s,'\tif (PE_parse_boot_argn("opd2513-early-reset",', '''	solo_boot_step("R25 XNU 07 UFS RETURN");
	solo_painting_boot = false;
	if (PE_parse_boot_argn("opd2513-early-reset",''')
    for mark,title in [
            ('opd_panel_set(1, "UFS     CAP FAIL");','03 READ CAPACITY'),
            ('opd_panel_set(1, "UFS     CAP OK");','04 CHECK BOTH GPT'),
            ('opd_panel_set(2, "GPT     BOTH OK");','05 READ ROOT'),
            ('opd_panel_set(4, "LOG     BODY PENDING");','06 WRITE LOG')]:
        flag='CAP FAIL' in mark
        msg='solo_boot_step("R25 XNU '+title+'");'
        s=once(s,mark,(msg+'\n\t'+mark) if flag else (mark+'\n\t'+msg))
    path.write_text(s)

def boot25(work, core):
    path = core / 'drivers/ArmCpu/ArmCpu.cpp'
    need(hashlib.sha256(path.read_bytes()).hexdigest() ==
         '8cc7acb1cbdc20017647cd62c265d209cc0dfa1793c0b1c060fbd1acd6d12030', 'ArmCpu source drift')
    src = path.read_text()
    anchor = 'IOService *ArmCpu::probe (IOService *provider, SInt32 *score)'
    src = once(src, anchor, '''// Boot CPU ownership begins before GIC setup. A reentrant start must never
// enter the kernel registration path twice, including inside initCPU.
static uint32_t bootOwner;
static uint32_t bootRepeat;
static bool bootProbeAllowed (void)
{
  if (__atomic_load_n (&bootOwner, __ATOMIC_ACQUIRE) == 0U) { return true; }
  __atomic_fetch_or (&bootRepeat, 1U, __ATOMIC_RELAXED);
  return false;
}
static bool tryBootOwner (void)
{
  uint32_t expected = 0U;
  if (__atomic_compare_exchange_n (&bootOwner, &expected, 1U, false,
                                   __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) { return true; }
  __atomic_fetch_or (&bootRepeat, 2U, __ATOMIC_RELAXED);
  return false;
}
static void abandonBootSetup (void)
{
  uint32_t expected = 1U;
  (void)__atomic_compare_exchange_n (&bootOwner, &expected, 0U, false,
                                      __ATOMIC_RELEASE, __ATOMIC_RELAXED);
}
static void completeBootOwner (void)
{
  __atomic_store_n (&bootOwner, 2U, __ATOMIC_RELEASE);
}
extern "C" const char *armcpu_boot_status (void);
extern "C" const char *armcpu_boot_status (void)
{
  const uint32_t owner = __atomic_load_n (&bootOwner, __ATOMIC_ACQUIRE);
  const uint32_t repeat = __atomic_load_n (&bootRepeat, __ATOMIC_RELAXED);
  if (owner == 0U) { return "CPU     WAIT"; }
  if (owner == 1U) { return "CPU     REGISTERING"; }
  if (repeat & 2U) { return "CPU     OK BLOCKED START"; }
  if (repeat & 1U) { return "CPU     OK REPROBE"; }
  return "CPU     REGISTERED";
}

''' + anchor)
    src = once(src, '  if (ml_get_cpu_number (id) != ml_get_boot_cpu_number ()) {',
        '''  if (ml_get_cpu_number (id) == ml_get_boot_cpu_number ()) {
    if (!bootProbeAllowed ()) { return nullptr; }
  } else {''')
    decl = '''  uint32_t physical;
  OSData *reg = OSDynamicCast (OSData, provider->getProperty ("reg"));
  memcpy (&physical, reg->getBytesNoCopy (), sizeof (physical));
  logicalId = static_cast<uint32_t> (ml_get_cpu_number (physical));
  secondary = logicalId != static_cast<uint32_t> (ml_get_boot_cpu_number ());
'''
    src = once(src, decl, '')
    new = once(decl, '  memcpy (&physical,', '''  if (!reg || reg->getLength () < sizeof (physical)) { return false; }
  memcpy (&physical,''')
    new = once(new, '  logicalId = static_cast<uint32_t> (ml_get_cpu_number (physical));',
        '''  const int id = ml_get_cpu_number (physical);
  if (id < 0 || id >= ARMCPU_SMP_SLOTS) { return false; }
  if (id == ml_get_boot_cpu_number () && !tryBootOwner ()) { return false; }
  logicalId = static_cast<uint32_t> (id);''')
    anchor = 'bool ArmCpu::start (IOService *provider)\n{\n'
    src = once(src, anchor, anchor + new)
    for anchor in ('if ((!skipGic && !prepareGic ()) || !IOCPU::start (provider)) { return false; }',
                   'cpuName = OSSymbol::withCStringNoCopy ("ARM architectural boot CPU");\n  if (cpuName == nullptr) { return false; }'):
        src = once(src, anchor, anchor.replace('return false;', 'abandonBootSetup (); return false;'))
    src = once(src, '  armcpu_registered = 1;', '  completeBootOwner ();\n  armcpu_registered = 1;')
    anchor = 'bool ArmCpu::finishSecondary (void)\n{\n'
    src = once(src, anchor, anchor + '''  if (logicalId >= ARMCPU_SMP_SLOTS ||
      logicalId == static_cast<uint32_t> (ml_get_boot_cpu_number ())) { return false; }
''')
    path.write_text(src)

    v = work/'osfmk/console/video_console.c'
    s = once(v.read_text(), '"TOUCH   WAIT"\n};','"TOUCH   WAIT", "CPU     WAIT"\n};')
    s = once(s,'32U + 208U * z','32U + 224U * z')
    k = '    for (unsigned r = 0; r < sizeof(opd_lines) / sizeof(opd_lines[0]); ++r) {'
    s = once(s, k, '''    extern const char *armcpu_boot_status(void);
    opd_panel_set(13, armcpu_boot_status());
''' + k)
    v.write_text(s)
    p = work/'pexpert/arm/pe_kprintf.c'
    k = 'void\nopd2513_bsd_checkpoint(void)'
    s = once(p.read_text(), k, r'''extern const char *armcpu_boot_status(void);
void opd25_stage(const char *step);
void
opd25_stage(const char *step)
{
	uint32_t diag = 0;
	if (PE_parse_boot_argn("opd-panel", &diag, sizeof(diag)) && diag == 1U) {
		extern void opd_panel_paint(void);
		opd_cp_append(step);
		opd_cp_append(" / ");
		opd_cp_append(armcpu_boot_status());
		opd_cp_append("\n");
		opd_panel_set(0, step);
		opd_panel_paint();
	}
}

''' + k)
    k = 'opd_cp_append("stage=EARLY_PANIC\\n");'
    s = once(s, k, k + '\n\topd_cp_append(armcpu_boot_status());\n\topd_cp_append("\\n");')
    p.write_text(s)
    b = work/'bsd/kern/bsd_init.c'
    s = once(b.read_text(), 'void\nbsd_init(void)', 'extern void opd25_stage(const char *);\n\nvoid\nbsd_init(void)')
    for k, mark in [('\t\topd2513_bsd_checkpoint();','10 BSD INIT'),
                    ('\tvfsinit();','11 VFS INIT'),
                    ('\tnative_apfs_load_probe();','12 APFS PROBE'),
                    ('\tnative_mobile_graphics_load_probe();','13 GRAPH PROBE'),
                    ('\t\tboot_progress_stage("vfs_mountroot enter");','15 MOUNT START'),
                    ('\t\t\tboot_progress_stage("vfs_mountroot mounted; authentication pending");','16 PRE AUTH')]:
        indent=k[:len(k)-len(k.lstrip())]
        s=once(s,k,indent+'opd25_stage("R25 XNU '+mark+'");\n'+k)
    s=once(s,'\tbsd_init_kprintf("calling knote_init\\n");','\topd25_stage("R25 XNU 14 BSD CONTINUE");\n\tbsd_init_kprintf("calling knote_init\\n");')
    b.write_text(s)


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
    template = extend_board(work, device / 'package')
    panel(device / 'package')
    instrument(work, device / 'package')
    early23(work)
    boot24(work)
    boot25(work,core)
    add_inputs(device / 'package')
    emit = restore_groups(device / 'package',template)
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


    return emit


def build(core, device, env, emit):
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
    env['ICELAND_MACOS_SDK']=capture('xcrun','--sdk','macosx','--show-sdk-path')
    env['ICELAND_ATH12K_OBJS_DIR']=str(core.parent/'ath-obj')
    with concurrent.futures.ThreadPoolExecutor(2) as pool:
        jobs={'video':pool.submit(prepare_iris,core.parent)}
        run(baseline, bootstrap=True)
        for group,fut in jobs.items():
            try: ok=fut.result()
            except Exception as exc:
                print(group,'prerequisite failed',exc)
                ok=False
            if not ok: GROUPS.remove(group)
    for recipe in (['prepare-storage-headers.py'], ['build-corecrypto-14.py'],
                   ['build-corecrypto-14.py', '--namespace'], ['build-arm-driver.py', 'ArmDTPlatform'],
                   ['build-arm-driver.py', 'ArmCpu'], ['build-libpthread-kernel.py']):
        run([sys.executable, core / 'scripts' / recipe[0], *recipe[1:]])
    run([sys.executable, device / 'package/build-iceland-source-storage.py',
         '--tree', core, '--device', device])
    while True:
        emit()
        print('Building board groups:', GROUPS)
        try:
            run([sys.executable, device / 'package/build-iceland-legacy-display.py',
                 '--tree', core, '--device', device])
            run(baseline)
            break
        except RuntimeError:
            txt=(core.parent/'current.log').read_text(errors='replace')
            if 'wifi' in GROUPS:
                print('Retrying without optional network objects')
                GROUPS.remove('wifi')
                continue
            bad=[n for n in GROUPS if '/'+n+'/build_'+n+'.py' in txt]
            if len(bad)!=1 or bad[0] in ('touch','usb','power'): raise
            print('Optional group unavailable',bad[0])
            GROUPS.remove(bad[0])
    return obj / 'mach.development.bcm2837.unstripped'


def verify(kernel):
    with kernel.open('rb') as f:
        magic, cpu, subtype, kind = struct.unpack('<4I', f.read(16))
    need((magic, cpu, subtype & 255, kind) == (0xfeedfacf, 0x100000c, 2, 2), 'Not an arm64e executable')
    symbols = set(capture('xcrun', 'nm', '-j', '-U', kernel).splitlines())
    required = {'_opd_panel_set', '_opd_panel_paint', '_native_ufs_part_read', '_bsd_init', '_opd_ufs_unixnu_init',
                '_native_legacy_display_probe', '_native_legacy_display_late_probe'}
    if 'wifi' in GROUPS: required.add('_sheng_ethernet_probe')
    required.update({'_'+SYMS[name] for name in GROUPS})
    required.update({'_opd2513_ufs_early_init','_opd_panel_boot_console','_iceland_touch_fw','_iceland_touch_fw_size','_iceland_hid_probe'})
    need(not {'_iceland_bootb_probe','_iceland_syscfg_probe'} & symbols, 'unexpected persistent control')
    required.update({'_armcpu_boot_status', '_opd25_stage'})
    need(required <= symbols, 'Missing symbols ' + str(required - symbols))
    result = Path('result')
    result.mkdir()
    record = dict(sha256=sha(kernel), arch='arm64e', kind='MH_EXECUTE', upstream_reference=False, solo_readonly=True, panel_gop=True,
                  local_storage_driver=False, prelinked=False, boot_verified=False, flash_ready=False,
                  commit=os.environ['GITHUB_SHA'], xcode=capture('xcodebuild', '-version'),
                  groups=GROUPS,empty_slot=True,components=EXTRA,
                  sources=SOURCE, checked_symbols=sorted(required))
    shutil.copyfile(kernel, result / 'kernel.native')
    (result / 'verified.json').write_text(json.dumps(record, indent=2) + '\n')
    print('Native compile/link verified', record['sha256'])


if __name__ == '__main__':
    need(sys.platform == 'darwin' and os.environ.get('GITHUB_ACTIONS') == 'true', 'GitHub macOS only')
    base = Path(tempfile.mkdtemp(prefix='native-', dir=os.environ['RUNNER_TEMP'])).resolve()
    lock = get_sources(base)
    source_deps(base)
    environment = configure(base / 'core', base / 'device', lock)
    emit=prepare(base)
    verify(build(base / 'core', base / 'device', environment, emit))
