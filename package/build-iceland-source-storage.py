#!/usr/bin/env python3
"""Build the arm64e macOS 27.3 IcelandSourceStorage archive (IOBlockStorageDevice + IcelandUfs + NativeRamBlock + IcelandSourceStorage).

Produces build/iceland-source-storage/libIcelandSourceStorage.a and copies it to
build/sheng-ufs/libShengUfs.a so build-xnu-4k-baseline.sh links it when XNU_NATIVE_UFS=1.
"""
import argparse
import hashlib
import importlib.util
import json
import os
import shutil
import struct
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def globalize_macho_symbol(obj_path: Path, sym_name: str):
    """Set N_EXT on a Mach-O 64-bit relocatable object symbol and update LC_DYSYMTAB + relocs if present."""
    data = bytearray(obj_path.read_bytes())
    magic, _, _, _, ncmds, _, _, _ = struct.unpack_from('<8I', data, 0)
    assert magic == 0xfeedfacf, f'Not 64-bit Mach-O: {obj_path}'
    off = 32
    symtab_off = dysymtab_off = None
    sections = []
    for _ in range(ncmds):
        cmd, cmdsize = struct.unpack_from('<II', data, off)
        if cmd == 0x19:  # LC_SEGMENT_64
            nsects = struct.unpack_from('<I', data, off + 64)[0]
            sect_off = off + 72
            for _ in range(nsects):
                reloff, nreloc = struct.unpack_from('<II', data, sect_off + 56)
                sections.append((reloff, nreloc))
                sect_off += 80
        elif cmd == 0x02:  # LC_SYMTAB
            symtab_off = off
        elif cmd == 0x0b:  # LC_DYSYMTAB
            dysymtab_off = off
        off += cmdsize
    assert symtab_off is not None, f'No LC_SYMTAB in {obj_path}'
    symoff, nsyms, stroff, strsize = struct.unpack_from('<4I', data, symtab_off + 8)
    target_idx = None
    for i in range(nsyms):
        n_strx, n_type, n_sect, n_desc, n_value = struct.unpack_from('<IBBHQ', data, symoff + i * 16)
        end = data.find(b'\0', stroff + n_strx, stroff + strsize)
        name = data[stroff + n_strx:end].decode('ascii', 'replace')
        if name == sym_name:
            target_idx = i
            data[symoff + i * 16 + 4] = n_type | 0x01  # N_EXT
            break
    if target_idx is None:
        raise SystemExit(f'Symbol {sym_name} not found in {obj_path}')
    if dysymtab_off is not None:
        ilocalsym, nlocalsym, iextdefsym, nextdefsym = struct.unpack_from('<4I', data, dysymtab_off + 8)
        if ilocalsym <= target_idx < ilocalsym + nlocalsym and iextdefsym == ilocalsym + nlocalsym:
            swap_idx = ilocalsym + nlocalsym - 1
            if target_idx != swap_idx:
                a_off = symoff + target_idx * 16
                b_off = symoff + swap_idx * 16
                tmp = bytes(data[a_off:a_off + 16])
                data[a_off:a_off + 16] = data[b_off:b_off + 16]
                data[b_off:b_off + 16] = tmp
                for reloff, nreloc in sections:
                    for r in range(nreloc):
                        ro = reloff + r * 8
                        _, info = struct.unpack_from('<II', data, ro)
                        if (info >> 27) & 1:  # r_extern
                            snum = info & 0xffffff
                            if snum == target_idx:
                                struct.pack_into('<I', data, ro + 4, (info & ~0xffffff) | swap_idx)
                            elif snum == swap_idx:
                                struct.pack_into('<I', data, ro + 4, (info & ~0xffffff) | target_idx)
            struct.pack_into('<4I', data, dysymtab_off + 8, ilocalsym, nlocalsym - 1, iextdefsym - 1, nextdefsym + 1)
    obj_path.write_bytes(data)


def helper(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--tree', type=Path, default=Path.cwd())
    parser.add_argument('--device', type=Path, default=Path(os.environ.get('UNIXNU_DEVICE', str(ROOT))))
    args = parser.parse_args()

    tree = args.tree.resolve()
    device = args.device.resolve()
    storage = (tree / 'refer/IOStorageFamily').resolve()
    unixnu = (device.parent / 'UniXNU').resolve()
    unixnu_scripts = tree / 'scripts'
    if not (unixnu_scripts / 'build-sheng-source-drivers.py').is_file():
        unixnu_scripts = unixnu / 'scripts'

    build = helper('source_compile', unixnu_scripts / 'build-sheng-source-drivers.py')
    target = helper('source_target', unixnu_scripts / 'kernel_target.py')

    out = tree / 'build/iceland-source-storage'
    out.mkdir(parents=True, exist_ok=True)

    # Prepare IOStorageFamily public headers + Linux TargetConditionals.h
    headers_inc = out / 'headers/include'
    storage_hdrs = headers_inc / 'IOKit/storage'
    storage_hdrs.mkdir(parents=True, exist_ok=True)
    for h in sorted(storage.glob('*.h')):
        shutil.copyfile(h, storage_hdrs / h.name)
    tc_src = tree / '.cache/fakeroot/usr/include/TargetConditionals.h'
    if not tc_src.is_file():
        tc_src = unixnu_scripts / 'linux/TargetConditionals.h'
    shutil.copyfile(tc_src, headers_inc / 'TargetConditionals.h')

    # Generate macOS TARGET_OS_OSX=1 wrapper header (critical for arm64e IOBlockStorageDevice vtable!)
    osx_hdr = out / 'macos-target.h'
    osx_hdr.write_text(
        '/* Generated: macOS IOStorageFamily ABI on the iOS-triple arm64e kernel. */\n'
        '#include <TargetConditionals.h>\n'
        '#undef TARGET_OS_OSX\n'
        '#define TARGET_OS_OSX 1\n'
    )

    # Patch IOBlockStorageDevice.cpp to register late as "UniXNUBlockStorageDevice" under Apple's IOBlockStorageDevice
    base_cpp = out / 'IOBlockStorageDevice.cpp'
    original = (storage / 'IOBlockStorageDevice.cpp').read_text()
    macro = 'OSDefineMetaClassAndAbstractStructors(IOBlockStorageDevice,IOService)'
    if original.count(macro) != 1:
        raise SystemExit('IOBlockStorageDevice.cpp registration macro mismatch')
    base_cpp.write_text(original.replace(macro, '''
extern "C" const OSMetaClass *native_source_storage_parent(void);
extern "C" const uint32_t iceland_expected_ioblockstoragedevice_size = sizeof(IOBlockStorageDevice);
OSDefineMetaClassWithInit(IOBlockStorageDevice, IOService, )
IOBlockStorageDevice::MetaClass::MetaClass()
    : OSMetaClass("UniXNUBlockStorageDevice", native_source_storage_parent(), sizeof(IOBlockStorageDevice)) {}
OSDefineAbstractStructors(IOBlockStorageDevice, IOService)
OSDefineOperatorMethods(IOBlockStorageDevice)
'''))

    obj = tree / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837'
    cpp_rec = json.loads((obj / 'iokit/DEVELOPMENT/IOPlatformExpert.cpo.json').read_text().strip().rstrip(','))

    pkg = device / 'package'
    ramblock_cpp = tree / 'drivers/RamBlock/NativeRamBlock.cpp'
    if not ramblock_cpp.is_file():
        ramblock_cpp = unixnu / 'drivers/RamBlock/NativeRamBlock.cpp'

    includes = [
        '-I', str(headers_inc),
        '-I', str(pkg),
        '-I', str(ramblock_cpp.parent),
        '-I', str(tree / '.cache/xnu-work/osfmk'),
    ]
    flags = ['-include', str(osx_hdr), '-Wno-missing-designated-field-initializers', '-Wno-unused-but-set-global']
    for env_key, def_name in (
        ('UNIXNU_ROOT_OS_UUID', 'ICELAND_OS_VOLUME_UUID'),
        ('UNIXNU_ROOT_OS_SHA256', 'ICELAND_OS_IMAGE_SHA256'),
        ('UNIXNU_ROOT_SYSTEMOS_UUID', 'ICELAND_SYSTEMOS_VOLUME_UUID'),
        ('UNIXNU_ROOT_SYSTEMOS_SHA256', 'ICELAND_SYSTEMOS_IMAGE_SHA256'),
        ('UNIXNU_ROOT_APP_UUID', 'ICELAND_APP_VOLUME_UUID'),
        ('UNIXNU_ROOT_APP_SHA256', 'ICELAND_APP_IMAGE_SHA256'),
    ):
        val = os.environ.get(env_key)
        if val:
            flags.append(f'-D{def_name}="{val}"')

    # Opt-in only. Recompute the index from the actual file under the active
    # profile pins. Never include unverified, caller-supplied generated code.
    usb_root = os.environ.get('ICELAND_USB_ROOT')
    if usb_root:
        usb = helper('iceland_usb_root', pkg / 'iceland_usb_root.py')
        if os.environ.get('UNIXNU_IPSW_BUILD') != '26C5035r':
            raise SystemExit('External root requires the 26C5035r profile')
        pins = {n: os.environ['UNIXNU_ROOT_' + n.upper() + '_SHA256'] for n in usb.NAMES}
        usb.emit_index(Path(usb_root), out / 'IcelandUsbIndex.h', pins)
        flags += ['-DICELAND_USB_ROOT=1', '-I', str(out)]

    sources = [
        (base_cpp, True, True),                        # (path, is_late, allow_warnings)
        (pkg / 'IcelandUfs.cpp', True, False),
        (ramblock_cpp, True, False),
        (pkg / 'IcelandSourceStorage.cpp', False, False),
    ]

    objcopy = shutil.which('llvm-objcopy') or '/opt/unixnu-linux/llvm/bin/llvm-objcopy'
    objects = []
    for src, is_late, allow_warn in sources:
        out_o = out / (src.stem + '.o')
        cmd = build.compile_command(cpp_rec, src, out_o, includes, flags)
        if allow_warn:
            cmd.append('-Wno-error')
        res = subprocess.run(cmd, cwd=cpp_rec['directory'], text=True,
                             stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        (out / (src.stem + '.log')).write_text(res.stdout)
        if res.returncode != 0:
            raise SystemExit(f'Compile failed for {src.name}:\n{res.stdout[-6000:]}')
        target.check_object(out_o.read_bytes(), src.name)
        if is_late:
            late_o = out_o.with_suffix('.late.o')
            subprocess.run([
                objcopy,
                '--remove-section=__DATA,__mod_init_func',
                str(out_o), str(late_o),
            ], check=True)
            globalize_macho_symbol(late_o, f'__GLOBAL__sub_I_{src.name}')
            out_o = late_o
        objects.append(out_o)

    archive = out / 'libIcelandSourceStorage.a'
    archive.unlink(missing_ok=True)
    subprocess.run(['xcrun', 'ar', 'rcs', str(archive), *map(str, objects)], check=True)

    # Copy to the standard XNU_NATIVE_UFS archive path consumed by build-xnu-4k-baseline.sh
    sheng_out = tree / 'build/sheng-ufs/libShengUfs.a'
    sheng_out.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(archive, sheng_out)
    print(f'SUCCESS IcelandSourceStorage: {archive} ({archive.stat().st_size} B) -> {sheng_out}')


if __name__ == '__main__':
    main()
