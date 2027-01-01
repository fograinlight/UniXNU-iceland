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
    # Native-only link. The desktop driver pack needs private firmware and a
    # matching kernel collection. Do not supply fake drivers or bindings.
    options.update(XNU_NATIVE_LEGACY_DISPLAY='0', XNU_NATIVE_ADRENO='0')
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
            for line in [s for s in report if 'error:' in s or 'fatal:' in s][:12] + report[-38:]:
                print(' |', line[:550])
            raise RuntimeError('Build step failed: ' + str(cmd[1]))
    run(baseline, bootstrap=True)
    for recipe in (['prepare-storage-headers.py'], ['build-corecrypto-14.py'],
                   ['build-corecrypto-14.py', '--namespace'], ['build-arm-driver.py', 'ArmDTPlatform'],
                   ['build-arm-driver.py', 'ArmCpu'], ['build-libpthread-kernel.py']):
        run([sys.executable, core / 'scripts' / recipe[0], *recipe[1:]])
    run([sys.executable, device / 'package/build-iceland-source-storage.py',
         '--tree', core, '--device', device])
    run(baseline)
    return obj / 'mach.development.bcm2837.unstripped'


def verify(kernel):
    with kernel.open('rb') as f:
        magic, cpu, subtype, kind = struct.unpack('<4I', f.read(16))
    need((magic, cpu, subtype & 255, kind) == (0xfeedfacf, 0x100000c, 2, 2), 'Not an arm64e executable')
    symbols = set(capture('xcrun', 'nm', '-j', '-U', kernel).splitlines())
    required = {'_native_ufs_part_read', '_bsd_init'}
    need(required <= symbols, 'Missing symbols ' + str(required - symbols))
    result = Path('result')
    result.mkdir()
    record = dict(sha256=sha(kernel), arch='arm64e', kind='MH_EXECUTE', upstream_reference=True,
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
