#!/usr/bin/env python3
"""Build arm64e macOS 27.3 (26C5035r) NativeLegacyDisplay + AppleKeyStoreState + SoftwareAES archive on Linux.

Produces build/native-legacy-display/libNativeLegacyDisplay.late.a and build-report.json
consumed by build-xnu-4k-baseline.sh when CONFIG_XNU_NATIVE_LEGACY_DISPLAY=y.
"""
import argparse
import hashlib
import importlib.util
import json
import os
import shutil
import struct
import subprocess
import sys
from pathlib import Path

DEVICE_DEFAULT = Path(__file__).resolve().parents[1]


def require(cond, msg):
    if not cond:
        raise SystemExit(f'FATAL: {msg}')


def sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def run(cmd, **kw):
    res = subprocess.run([str(x) for x in cmd], text=True,
                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT, **kw)
    if res.returncode != 0:
        raise SystemExit(f'Command failed ({res.returncode}): {cmd}\n{res.stdout[-5000:]}')
    return res.stdout


def globalize_macho_symbol(obj_path: Path, sym_name: str):
    """Set N_EXT on a Mach-O 64-bit relocatable object symbol and update LC_DYSYMTAB + relocs."""
    data = bytearray(obj_path.read_bytes())
    magic, _, _, _, ncmds, _, _, _ = struct.unpack_from('<8I', data, 0)
    require(magic == 0xfeedfacf, f'Not 64-bit Mach-O: {obj_path}')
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
        elif cmd == 0x02:
            symtab_off = off
        elif cmd == 0x0b:
            dysymtab_off = off
        off += cmdsize
    require(symtab_off is not None, f'No LC_SYMTAB in {obj_path}')
    symoff, nsyms, stroff, strsize = struct.unpack_from('<4I', data, symtab_off + 8)
    target_idx = None
    for i in range(nsyms):
        n_strx, n_type, _, _, _ = struct.unpack_from('<IBBHQ', data, symoff + i * 16)
        end = data.find(b'\0', stroff + n_strx, stroff + strsize)
        name = data[stroff + n_strx:end].decode('ascii', 'replace')
        if name == sym_name:
            target_idx = i
            data[symoff + i * 16 + 4] = n_type | 0x01
            break
    require(target_idx is not None, f'Symbol {sym_name} not found in {obj_path}')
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
                        if (info >> 27) & 1:
                            snum = info & 0xffffff
                            if snum == target_idx:
                                struct.pack_into('<I', data, ro + 4, (info & ~0xffffff) | swap_idx)
                            elif snum == swap_idx:
                                struct.pack_into('<I', data, ro + 4, (info & ~0xffffff) | target_idx)
            struct.pack_into('<4I', data, dysymtab_off + 8, ilocalsym, nlocalsym - 1, iextdefsym - 1, nextdefsym + 1)
    obj_path.write_bytes(data)


def make_late(objcopy: str, src_o: Path, late_o: Path, src_filename: str):
    run([objcopy, '--remove-section=__DATA,__mod_init_func', str(src_o), str(late_o)])
    globalize_macho_symbol(late_o, f'__GLOBAL__sub_I_{src_filename}')


def discriminator(name: str) -> int:
    """clang ptrauth_string_discriminator: SipHash-2-4 with Apple fixed key, mod 0xffff + 1."""
    mask = (1 << 64) - 1
    rotl = lambda x, b: ((x << b) | (x >> (64 - b))) & mask  # noqa: E731
    key = bytes([0xb5, 0xd4, 0xc9, 0xeb, 0x79, 0x10, 0x4a, 0x79, 0x6f, 0xec, 0x8b, 0x1b, 0x42, 0x87, 0x81, 0xd4])
    k0, k1 = struct.unpack('<2Q', key)
    v = [0x736f6d6570736575 ^ k0, 0x646f72616e646f6d ^ k1, 0x6c7967656e657261 ^ k0, 0x7465646279746573 ^ k1]

    def rounds(n):
        for _ in range(n):
            v[0] = (v[0] + v[1]) & mask; v[1] = rotl(v[1], 13) ^ v[0]; v[0] = rotl(v[0], 32)
            v[2] = (v[2] + v[3]) & mask; v[3] = rotl(v[3], 16) ^ v[2]
            v[0] = (v[0] + v[3]) & mask; v[3] = rotl(v[3], 21) ^ v[0]
            v[2] = (v[2] + v[1]) & mask; v[1] = rotl(v[1], 17) ^ v[2]; v[2] = rotl(v[2], 32)

    data = name.encode()
    full = len(data) & ~7
    for i in range(0, full, 8):
        m = struct.unpack_from('<Q', data, i)[0]
        v[3] ^= m; rounds(2); v[0] ^= m
    b = (len(data) << 56) & mask
    for i, c in enumerate(data[full:]):
        b |= c << (8 * i)
    v[3] ^= b; rounds(2); v[0] ^= b; v[2] ^= 0xff; rounds(4)
    return (v[0] ^ v[1] ^ v[2] ^ v[3]) % 0xffff + 1


def macho(data: bytes):
    magic, cpu, _, _, count = struct.unpack_from('<5I', data)
    require(magic == 0xfeedfacf and cpu == 0x100000c, 'arm64 Mach-O object expected')
    commands, segments, offset = [], [], 32
    for _ in range(count):
        command, size = struct.unpack_from('<2I', data, offset)
        commands.append((command, offset, size))
        if command == 0x19:
            nsects = struct.unpack_from('<I', data, offset + 64)[0]
            sections = []
            for i in range(nsects):
                at = offset + 72 + 80 * i
                va, length, fileoff = struct.unpack_from('<QQI', data, at + 32)
                sections.append({'name': data[at:at + 16].rstrip(b'\0').decode(),
                                 'va': va, 'size': length, 'fileoff': fileoff, 'command_offset': at})
            segments.append({'sections': sections})
        offset += size
    return {'commands': commands, 'segments': segments}


def object_symbols(data: bytes):
    st = next(p for c, p, _ in macho(data)['commands'] if c == 2)
    sy, count, strings, _ = struct.unpack_from('<4I', data, st + 8)
    found = []
    for i in range(count):
        ix, kind, _, _, va = struct.unpack_from('<IBBHQ', data, sy + i * 16)
        found.append((data[strings + ix:data.index(b'\0', strings + ix)].decode(), va, kind))
    return found


def object_vtable(data: bytes, found, name: str, count: int):
    va = next(v for n, v, _ in found if n == name)
    entries = {}
    for segment in macho(data)['segments']:
        for sec in segment['sections']:
            if sec['va'] <= va < sec['va'] + sec['size']:
                ro, rc = struct.unpack_from('<2I', data, sec['command_offset'] + 56)
                for i in range(rc):
                    offset, bits = struct.unpack_from('<2I', data, ro + i * 8)
                    if (bits >> 27) & 1 and ((bits >> 25) & 3) == 3 and (bits >> 28) == 11:
                        entries[sec['va'] + offset] = (found[bits & 0xffffff][0],
                                                       struct.unpack_from('<Q', data, sec['fileoff'] + offset)[0])
    return [entries.get(va + 16 + i * 8) for i in range(count)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--tree', type=Path, default=Path.cwd())
    parser.add_argument('--device', type=Path, default=Path(os.environ.get('UNIXNU_DEVICE', str(DEVICE_DEFAULT))))
    args = parser.parse_args()

    tree = args.tree.resolve()
    device = args.device.resolve()
    pkg = device / 'package'
    out = tree / 'build/native-legacy-display'
    out.mkdir(parents=True, exist_ok=True)

    objcopy = shutil.which('llvm-objcopy') or '/opt/unixnu-linux/llvm/bin/llvm-objcopy'
    recipe_path = tree / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/iokit/DEVELOPMENT/IOPlatformExpert.cpo.json'
    c_recipe_path = tree / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/osfmk/DEVELOPMENT/startup.o.json'
    rec = json.loads(recipe_path.read_text().strip().rstrip(','))
    c_rec = json.loads(c_recipe_path.read_text().strip().rstrip(','))

    # Extract compiler, target triple, and sysroot directly from the XNU kernel recipe (works on Linux!)
    clang_bin = rec['arguments'][0]
    sdk = ''
    triple = ''
    asm_base = [clang_bin]
    for idx, tok in enumerate(rec['arguments']):
        if tok in ('-target', '-isysroot', '-arch') and idx + 1 < len(rec['arguments']):
            asm_base += [tok, rec['arguments'][idx + 1]]
            if tok == '-isysroot':
                sdk = rec['arguments'][idx + 1]
            elif tok == '-target':
                triple = rec['arguments'][idx + 1]
        elif tok.startswith('--target='):
            asm_base.append(tok)
            triple = tok.split('=', 1)[1]

    def compile_c(src: Path, dst: Path, extra=()):
        cmd, argv, i = [], c_rec['arguments'], 0
        while i < len(argv):
            val = argv[i]
            if val == c_rec['file']:
                cmd.append(str(src))
            elif val == '-o':
                cmd += ['-o', str(dst)]
                i += 1
            elif val in ('-MF', '-MT', '-MQ', '-MJ'):
                i += 1
            elif val in ('-MD', '-MMD', '-MP'):
                pass
            elif val == '-Xclang' and argv[i + 1].startswith('-W'):
                i += 1
            elif not val.startswith('-W'):
                cmd.append(val)
            i += 1
        cmd += ['-Oz', '-Wall', '-Wextra', '-Werror', '-Wno-unused-parameter',
                '-Wno-missing-designated-field-initializers', '-Wno-unused-but-set-global',
                '-I', str(tree / '.cache/xnu-work/osfmk'), *extra]
        run(cmd, cwd=c_rec['directory'])

    def compile_cpp(src: Path, dst: Path, extra=()):
        cmd, argv, i = [], rec['arguments'], 0
        while i < len(argv):
            val = argv[i]
            if val == rec['file']:
                cmd.append(str(src))
            elif val == '-o':
                cmd += ['-o', str(dst)]
                i += 1
            elif val in ('-MF', '-MT', '-MQ', '-MJ'):
                i += 1
            elif val in ('-MD', '-MMD', '-MP'):
                pass
            elif val == '-Xclang' and argv[i + 1].startswith('-W'):
                i += 1
            elif not val.startswith('-W'):
                cmd.append(val)
            i += 1
        cmd += ['-Oz', '-Wall', '-Wextra', '-Werror', '-Wno-unused-parameter', '-Wno-unnecessary-virtual-specifier',
                '-Wno-c99-designator', '-Wno-reorder-init-list', '-Wno-deprecated-enum-enum-conversion',
                '-Wno-missing-designated-field-initializers', '-Wno-unused-but-set-global',
                '-I', str(tree / '.cache/xnu-work/osfmk'), *extra]
        run(cmd, cwd=rec['directory'])

    def assemble(src_s: Path, dst_o: Path):
        run([*asm_base, '-c', str(src_s), '-o', str(dst_o)])

    # 1. Generate OriginalLegacyFramebufferABI.h for macOS 27.3 (26C5035r)
    abi_path = pkg / 'legacy-display-26C5035r.json'
    abi = json.loads(abi_path.read_text())
    BASE = abi.get('base_slots', 168)
    slide = int(abi['collection_slide'], 16)
    slots = [(int(t, 16), int(d, 16)) for t, d in abi['slots']]
    D, R, N = abi['display'], abi['request'], abi.get('notify', {})
    PROTOTYPES = abi['prototypes']
    by_slot = {slot: name for name, slot in abi['methods'].items()}
    PURE_TARGET = int(abi['pure_target'], 16)
    pure = {i for i, (t, _) in enumerate(slots) if t == PURE_TARGET}

    renames = []
    for base, (name, suffix) in abi['names'].items():
        mangled = f'_ZN25IOMobileFramebufferLegacy{len(name)}{name}{suffix}'
        slot = abi['methods'].get(base) or int(base[len('opaque'):])
        require(discriminator(mangled) == slots[slot][1], f'Name {name} diversity mismatch at slot {slot}')
        renames.append(f'#define {base} {name}\n')

    leaves = ' '.join(f'LEAF({i})' for i in abi['leaves'])
    macos_constants = (
        '#define NATIVE_LEGACY_MACOS 1\n'
        f"static constexpr unsigned kLegacyCurrentSwap={D['current']};\n"
        f"static constexpr unsigned kRequestDropReasons={R.get('drop_reasons', 0)},kRequestSwapInfoA={R.get('swap_info_a', 0)},kRequestSwapInfoB={R.get('swap_info_b', 0)};\n"
        f"static constexpr unsigned kLegacySwapInfoTime={D.get('swap_info_time', 0)},kLegacySwapInfoHeld={D.get('swap_info_held', 0)};\n"
        f"static constexpr unsigned kNotifyAsyncReference={N.get('async_reference', 0)},kNotifyMask={N.get('mask', 0)},kNotifyLastTime={N.get('last_time', 0)};\n"
    )
    header = f'''// SPDX-License-Identifier: BSD-2-Clause-Patent
// Generated for arm64e macOS 27.3 (26C5035r) from {abi_path.name}.
#pragma once
#include <IOKit/IOService.h>
#include <libkern/libkern.h>
extern "C" OSObject *native_legacy_default_surface_create(OSObject *,uint32_t,uint32_t);
struct OriginalLegacySwapRequest;
struct OriginalLegacyStateRequest {{uint32_t skipRequested,requested,skipPowered,powered;uint8_t changed;uint8_t pad[11];}};
static constexpr unsigned kLegacyVsyncClients={D['vsync_clients']};
static constexpr unsigned kRequestRect0={R['rect0']},kRequestRect1={R['rect1']},kRequestMasks={R['masks']},kRequestOptions={R['options']},kRequestDims={R['dims']},kRequestSurfaces={R['surfaces']},kRequestNext={R['next']};
#define NATIVE_LEGACY_LEAVES(LEAF) {leaves}
#define NATIVE_LEGACY_DEFAULT_SURFACE 1
#define NATIVE_LEGACY_CANCEL_SWAPS 1
{macos_constants}static constexpr unsigned kLegacyDefaultSurface={D['default_surface']};
{''.join(renames)}class IOMobileFramebufferLegacy : public IOService {{
 OSDeclareAbstractStructors(IOMobileFramebufferLegacy)
 unsigned char originalPrivate[{abi['instance_size']}-sizeof(IOService)];
public:
 bool installDefaultSurface(uint32_t width,uint32_t height) {{
  auto self=reinterpret_cast<unsigned char *>(this);
  OSObject *root=nullptr,*surface=nullptr;
  memcpy(&surface,self+kLegacyDefaultSurface,sizeof(surface));
  if(surface)return true;
  memcpy(&root,self+{D['surface_root']},sizeof(root));
  if(!root)return false;
  surface=native_legacy_default_surface_create(root,width,height);
  if(!surface)return false;
  memcpy(self+kLegacyDefaultSurface,&surface,sizeof(surface));
  return true;
 }}
 void installBootDimensions(uint32_t width,uint32_t height) {{
  memcpy(reinterpret_cast<unsigned char *>(this)+{D['width']},&width,4);memcpy(reinterpret_cast<unsigned char *>(this)+{D['height']},&height,4);
 }}
 const OriginalLegacySwapRequest *pendingSwapRequest() const {{
  const OriginalLegacySwapRequest *request=nullptr;
  memcpy(&request,reinterpret_cast<const unsigned char *>(this)+{D['head']},sizeof(request));return request;
 }}
 const OriginalLegacySwapRequest *queuedAfter(const OriginalLegacySwapRequest *request) const {{
  if(!request)return nullptr;
  const OriginalLegacySwapRequest *next=nullptr;
  memcpy(&next,reinterpret_cast<const unsigned char *>(request)+kRequestNext,sizeof(next));return next;
 }}
 bool activateOnlyPendingSwap(const OriginalLegacySwapRequest *request) {{
  auto self=reinterpret_cast<unsigned char *>(this);
  auto bytes=reinterpret_cast<const unsigned char *>(request);
  const void *current=nullptr,*head=nullptr,*tail=nullptr,*next=nullptr,*previous=nullptr;
  memcpy(&current,self+{D['current']},8);memcpy(&head,self+{D['head']},8);memcpy(&tail,self+{D['tail']},8);
  if(!request || current || head!=request)return false;
  memcpy(&next,bytes+{R['next']},8);memcpy(&previous,bytes+{R['prev']},8);
  if(previous!=self+{D['head']})return false;
  if(next) {{
   const void *link=self+{D['head']};
   memcpy(const_cast<unsigned char *>(reinterpret_cast<const unsigned char *>(next))+{R['prev']},&link,8);
  }} else if(tail!=bytes+{R['next']})return false;
  memcpy(self+{D['current']},&request,8);
  if(next) {{memcpy(self+{D['head']},&next,8);}}
  else {{const void *empty=nullptr,*emptyTail=self+{D['head']};memcpy(self+{D['head']},&empty,8);memcpy(self+{D['tail']},&emptyTail,8);}}
  return true;
 }}
 void free() override;
 bool init(OSDictionary *properties=nullptr) override;
 IOReturn setProperties(OSObject *) override;
 void systemWillShutdown(IOOptionBits) override;
 IOService *probe(IOService *,SInt32 *) override;
 bool start(IOService *) override;
 void stop(IOService *) override;
 IOWorkLoop *getWorkLoop() const override;
 IOReturn newUserClient(task_t,void *,UInt32,IOUserClient **) override;
 IOReturn setPowerState(unsigned long,IOService *) override;
'''
    for i in range(BASE, len(slots)):
        if i in by_slot:
            header += f' virtual {PROTOTYPES[by_slot[i]]};\n'
        elif i in pure:
            header += f' virtual __attribute__((noreturn)) void opaque{i}()=0;\n'
        else:
            header += f' virtual __attribute__((deprecated("Unclassified ABI"))) void opaque{i}();\n'
    header += f'}};\nstatic_assert(sizeof(IOMobileFramebufferLegacy)=={abi["instance_size"]},"Actual original instance extent");\n'
    (out / 'OriginalLegacyFramebufferABI.h').write_text(header)

    # 2. Compile NativeLegacyDisplay.cpp and verify all vtable slots + arm64e PAC diversities
    gop_dir = tree / 'drivers/GopFramebuffer'
    dp_dir = pkg / 'dp'
    disp_orig = dp_dir / 'NativeLegacyDisplay.cpp'
    disp_src = out / 'NativeLegacyDisplay.cpp'
    disp_text = disp_orig.read_text()
    # macOS 27.3 IOMobileFramebufferLegacy::swap_submit drops swaps silently with kIOReturnSuccess
    # unless the requested power word (+8656) is set alongside the powered word (+8660).
    old_pwr = '        OriginalLegacyStateRequest request={1,0,0,1,1,{}};'
    new_pwr = ('#if defined(NATIVE_LEGACY_MACOS) && NATIVE_LEGACY_MACOS\n'
               '        OriginalLegacyStateRequest request={0,1,0,1,1,{}};\n'
               '#else\n'
               '        OriginalLegacyStateRequest request={1,0,0,1,1,{}};\n'
               '#endif')
    require(old_pwr in disp_text, 'announcePoweredByFirmware state request not found in NativeLegacyDisplay.cpp')
    disp_src.write_text(disp_text.replace(old_pwr, new_pwr, 1))
    disp_obj = out / 'NativeLegacyDisplay.o'
    compile_cpp(disp_src, disp_obj, ('-I', str(out), '-I', str(gop_dir), '-I', str(dp_dir)))

    raw = disp_obj.read_bytes()
    syms = object_symbols(raw)
    compiled = object_vtable(raw, syms, '__ZTV19NativeLegacyDisplay', len(slots) + 1)
    require(all(compiled[:len(slots)]) and not compiled[len(slots)], f'Exact {len(slots)}-entry NativeLegacyDisplay vtable')
    compiled = compiled[:len(slots)]
    for i, (name, word) in enumerate(compiled):
        require((word >> 63) and ((word >> 48) & 1) and ((word >> 49) & 3) == 0 and ((word >> 32) & 0xffff) == slots[i][1],
                f'Slot {i} ({name}) diversity mismatch (expected {slots[i][1]:#x})')

    family = range(*(int(x, 16) for x in abi['family_text']))
    bindings = {name: int(va, 16) + slide for name, va in abi['bindings'].items()}
    owned, native = [], []
    for i, (name, _) in enumerate(compiled):
        if name.startswith(('__ZN19NativeLegacyDisplay', '__ZNK19NativeLegacyDisplay')):
            owned.append(i)
        elif '25IOMobileFramebufferLegacy' in name:
            require(i not in pure, f'Unresolved pure slot {i}')
            require(bindings.get(name, slots[i][0] + slide) == slots[i][0] + slide, f'Address conflict for {name}')
            bindings[name] = slots[i][0] + slide
        else:
            require(i < BASE and slots[i][0] not in family, f'Slot {i} ({name}) unexpected')
            native.append(i)
    require(pure <= set(owned), 'All pure virtual slots implemented')
    undefined = {n for n, _, k in syms if k == 1 and 'IOMobileFramebufferLegacy' in n}
    require(undefined <= set(bindings), f'Unbound Legacy imports: {sorted(undefined - set(bindings))}')

    DATA = {'__ZN25IOMobileFramebufferLegacy10gMetaClassE', '__ZTV25IOMobileFramebufferLegacy'}
    asm_text, asm_addrs = '.text\n.p2align 2\n', ''
    for name, va in sorted(bindings.items()):
        if name in DATA:
            asm_addrs += f'.globl {name}\n.set {name}, {va:#x}\n'
        else:
            asm_addrs += f'.globl {name}.original\n.set {name}.original, {va:#x}\n'
            asm_text += f'.globl {name}\n{name}:\n bti c\n b {name}.original\n'
    (out / 'original-bindings.S').write_text(asm_text)
    (out / 'original-addresses.S').write_text(asm_addrs)
    assemble(out / 'original-bindings.S', out / 'original-bindings.o')
    assemble(out / 'original-addresses.S', out / 'original-addresses.o')

    disp_late = out / 'NativeLegacyDisplay.late.o'
    make_late(objcopy, disp_obj, disp_late, 'NativeLegacyDisplay.cpp')

    # 3. Compile NativeGOPPresenter.cpp
    gop_obj = out / 'NativeGOPPresenter.o'
    gop_late = out / 'NativeGOPPresenter.late.o'
    compile_cpp(gop_dir / 'NativeGOPPresenter.cpp', gop_obj, ('-I', str(gop_dir)))
    make_late(objcopy, gop_obj, gop_late, 'NativeGOPPresenter.cpp')

    # 4. Compile IcelandLegacyDisplayProbe.cpp, IcelandDpuDirect.cpp & LegacyDisplaySupport27.cpp
    probe_src = pkg / 'IcelandLegacyDisplayProbe.cpp'
    compile_cpp(probe_src, out / 'IcelandLegacyDisplayProbe.o')
    dpu_src = pkg / 'IcelandDpuDirect.cpp'
    compile_cpp(dpu_src, out / 'IcelandDpuDirect.o', ('-Oz', '-I', str(pkg)))

    support_src = out / 'LegacyDisplaySupport27.cpp'
    support_src.write_text('''// SPDX-License-Identifier: BSD-2-Clause-Patent
#include <IOKit/IOMemoryDescriptor.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
extern "C" IOMemoryDescriptor *native_legacy_surface_descriptor(OSObject *);
extern "C" OSObject *native_legacy_surface_create(OSObject *,void *,OSDictionary *);
extern "C" IOReturn native_legacy_surface_allocate(OSObject *);
extern "C" uint64_t native_legacy_surface_width(OSObject *),native_legacy_surface_height(OSObject *);
extern "C" uint64_t native_legacy_surface_stride(OSObject *);
extern "C" uint32_t native_legacy_surface_format(OSObject *),native_legacy_surface_planes(OSObject *);
extern "C" OSObject *native_legacy_default_surface_create(OSObject *root,uint32_t width,uint32_t height) {
    if(!root || !width || !height || width>16384 || height>16384)return nullptr;
    const uint64_t stride=(uint64_t(width)*4+127)&~uint64_t(127);
    const uint64_t bytes=(stride*height+4095)&~uint64_t(4095);
    OSDictionary *properties=OSDictionary::withCapacity(6);
    if(!properties)return nullptr;
    const char *keys[]={"IOSurfaceWidth","IOSurfaceHeight","IOSurfaceBytesPerRow",
                        "IOSurfaceBytesPerElement","IOSurfacePixelFormat","IOSurfaceAllocSize"};
    const uint64_t values[]={width,height,stride,4,0x42475241,bytes};
    bool valid=true;
    for(unsigned i=0;i<6 && valid;++i) {
        OSNumber *number=OSNumber::withNumber(values[i],64);
        valid=number && properties->setObject(keys[i],number);
        if(number)number->release();
    }
    OSObject *surface=valid?native_legacy_surface_create(root,nullptr,properties):nullptr;
    properties->release();
    if(!surface){printf("iceland-fb: default surface factory failed\\n");return nullptr;}
    IOReturn status=native_legacy_surface_allocate(surface);
    IOMemoryDescriptor *memory=native_legacy_surface_descriptor(surface);
    valid=status==kIOReturnSuccess && memory && memory->getLength()>=bytes &&
          native_legacy_surface_width(surface)==width && native_legacy_surface_height(surface)==height &&
          native_legacy_surface_stride(surface)==stride && native_legacy_surface_format(surface)==0x42475241 &&
          native_legacy_surface_planes(surface)==0;
    printf("iceland-fb: default surface %p status 0x%x valid %u %ux%u stride %llu bytes %llu\\n",
           surface,status,valid,width,height,(unsigned long long)stride,(unsigned long long)bytes);
    if(!valid){surface->release();return nullptr;}
    return surface;
}
extern "C" uint64_t native_legacy_surface_allocation(OSObject *surface) {
    IOMemoryDescriptor *memory=native_legacy_surface_descriptor(surface);return memory?memory->getLength():0;
}
extern "C" {char boot_progress_ext[8][48];}
extern "C" int boot_progress_prepare_scanout(void) {return 1;}
extern "C" void boot_progress_cancel_scanout(void) {}
extern "C" void boot_progress_stage(const char *) {}
extern "C" int boot_progress_pulse_anchor(uintptr_t,uint64_t,unsigned,unsigned,unsigned) {return 0;}
/* Non-weak DPU/peripheral fallback stubs (Mach-O XnuPrelink rejects weak-def chained imports).
 * Remove each iceland_*_probe stub as its real driver archive is added. */
extern "C" uint32_t native_ufs_dpu_map(unsigned,const uint64_t *,unsigned) {return 0;}
extern "C" volatile uint32_t native_ufs_dpu_state = 0;
''')
    compile_cpp(support_src, out / 'LegacyDisplaySupport27.o')

    # 5. Compile AppleKeyStoreState (NativeKeyStoreEvents + KeyStoreProbe)
    aks_src = tree / 'drivers/AppleKeyStoreState/NativeKeyStoreEvents.cpp'
    aks_obj = out / 'NativeKeyStoreEvents.o'
    aks_late = out / 'NativeKeyStoreEvents.late.o'
    compile_cpp(aks_src, aks_obj)
    make_late(objcopy, aks_obj, aks_late, 'NativeKeyStoreEvents.cpp')
    compile_cpp(pkg / 'KeyStoreProbe.cpp', out / 'KeyStoreProbe.o')

    # 6. Compile SoftwareAES (NativeAES + SoftwareAesProbe + 26C5035r IOAESAccelerator ABI bindings)
    aes_abi_path = pkg / 'software-aes-26C5035r.json'
    aes_abi = json.loads(aes_abi_path.read_text())
    require(aes_abi['kernelcache_sha256'] == abi['kernelcache_sha256'], 'AES fixture kernelcache mismatch')
    aes_dir = tree / 'drivers/SoftwareAES'
    aes_src = aes_dir / 'NativeAES.cpp'
    aes_obj = out / 'NativeAES.o'
    compile_cpp(aes_src, aes_obj, ('-DNATIVE_AES_DARWIN26=1', '-I', str(aes_dir)))
    aes_raw = aes_obj.read_bytes()
    aes_found = object_symbols(aes_raw)
    aes_slots = [(int(t, 16), int(d, 16)) for t, d in aes_abi['slots']]
    aes_pure = int(aes_abi['pure_target'], 16)
    aes_bindings = {n: int(v, 16) + slide for n, v in aes_abi['bindings'].items()}
    aes_family = ('19IOCryptoAccelerator', '16IOAESAccelerator')
    aes_entries = object_vtable(aes_raw, aes_found, '__ZTV9NativeAES', len(aes_slots) + 1)
    require(all(aes_entries[:len(aes_slots)]) and not aes_entries[len(aes_slots)], f'Exact {len(aes_slots)}-entry NativeAES vtable')
    aes_own = ('__ZN9NativeAES', '__ZNK9NativeAES')
    for i, (name, word) in enumerate(aes_entries[:len(aes_slots)]):
        require((word >> 63) and ((word >> 48) & 1) and ((word >> 49) & 3) == 0 and ((word >> 32) & 0xffff) == aes_slots[i][1],
                f'NativeAES slot {i} ({name}) diversity mismatch')
        if name.startswith(aes_own):
            continue
        if any(c in name for c in aes_family):
            require(aes_slots[i][0] != aes_pure, f'NativeAES pure slot {i}')
            require(aes_bindings.setdefault(name, aes_slots[i][0] + slide) == aes_slots[i][0] + slide, f'AES conflict {name}')
        else:
            require(i < BASE, f'NativeAES slot {i} ({name}) unexpected')
    aes_used = {n for n, _, k in aes_found if k == 1 and any(c in n for c in aes_family)}
    require(not (aes_used - set(aes_bindings)), f'Unbound AES imports: {sorted(aes_used - set(aes_bindings))}')
    aes_used |= {e[0] for e in aes_entries[:len(aes_slots)] if not e[0].startswith(aes_own) and any(c in e[0] for c in aes_family)}
    aes_text, aes_addrs = '.text\n.p2align 2\n', ''
    for name in sorted(aes_used):
        va = aes_bindings[name]
        if name.endswith('10gMetaClassE') or name.startswith('__ZTV'):
            aes_addrs += f'.globl {name}\n.set {name}, {va:#x}\n'
        else:
            aes_addrs += f'.globl {name}.original\n.set {name}.original, {va:#x}\n'
            aes_text += f'.globl {name}\n{name}:\n bti c\n b {name}.original\n'
    (out / 'aes-bindings.S').write_text(aes_text)
    (out / 'aes-addresses.S').write_text(aes_addrs)
    assemble(out / 'aes-bindings.S', out / 'aes-bindings.o')
    assemble(out / 'aes-addresses.S', out / 'aes-addresses.o')
    aes_late = out / 'NativeAES.late.o'
    make_late(objcopy, aes_obj, aes_late, 'NativeAES.cpp')
    compile_cpp(pkg / 'SoftwareAesProbe.cpp', out / 'SoftwareAesProbe.o')

    # 6b. Compile ShengEthernet (en0 IOEthernetInterface for IOTimeSyncFamily/clocksyncd -> unblocks WindowServer)
    eth_out = out / 'ethernet'
    eth_out.mkdir(parents=True, exist_ok=True)
    eth_abi_path = pkg / 'net-ether-26C5035r.json'
    eth_abi = json.loads(eth_abi_path.read_text())
    require(eth_abi['kernelcache_sha256'] == abi['kernelcache_sha256'], 'Ethernet fixture kernelcache mismatch')
    ionet = tree / '.cache/IONetworkingFamily-188'
    if not (ionet / 'IONetworkController.h').is_file():
        run(['git', 'clone', '-q', '--depth', '1', '--branch', 'IONetworkingFamily-188',
             'https://github.com/apple-oss-distributions/IONetworkingFamily.git', str(ionet)])
    ionet_include = eth_out / 'include/IOKit'
    ionet_include.mkdir(parents=True, exist_ok=True)
    if not (ionet_include / 'network').exists():
        (ionet_include / 'network').symlink_to(ionet)
    eth_src = pkg / 'ShengEthernet.cpp'
    eth_obj = eth_out / 'ShengEthernet.o'
    compile_cpp(eth_src, eth_obj, (
        '-I', str(eth_out / 'include'),
        f'-DSHENG_ETHERNET_CONTROLLER_SIZE={eth_abi["instance_size"]}',
        f'-DSHENG_ETHERNET_INTERFACE_SIZE={eth_abi["interface_instance_size"]}',
    ))
    eth_raw = eth_obj.read_bytes()
    eth_found = object_symbols(eth_raw)
    eth_pure = int(eth_abi['pure_target'], 16)
    eth_bindings = {n: int(v, 16) + slide for n, v in eth_abi['bindings'].items()}
    eth_family = tuple(f'{len(c)}{c}' for c in (
        'IONetworkController', 'IOEthernetController', 'IONetworkMedium',
        'IONetworkInterface', 'IOEthernetInterface', 'IOOutputQueue'))
    eth_used = {n for n, _, k in eth_found if k == 1 and any(c in n for c in eth_family)}

    def eth_vtable(cls, base, vt_slots):
        vt = f'__ZTV{len(cls)}{cls}'
        own = (f'__ZN{len(cls)}{cls}', f'__ZNK{len(cls)}{cls}')
        entries = object_vtable(eth_raw, eth_found, vt, len(vt_slots) + 1)
        require(all(entries[:len(vt_slots)]) and not entries[len(vt_slots)], f'{vt}: exact {len(vt_slots)} {base} entries')
        override_slot = {}
        for i, (name, word) in enumerate(entries[:len(vt_slots)]):
            require((word >> 63) and ((word >> 48) & 1) and ((word >> 49) & 3) == 0 and ((word >> 32) & 0xffff) == vt_slots[i][1],
                    f'{vt} slot {i} ({name}) diversity mismatch')
            if name.startswith(own):
                override_slot[name[len(own[0]) if name.startswith(own[0]) else len(own[1]):]] = i
            elif any(c in name for c in eth_family):
                require(vt_slots[i][0] != eth_pure, f'{vt} slot {i}: abstract slot unimplemented')
                require(eth_bindings.setdefault(name, vt_slots[i][0] + slide) == vt_slots[i][0] + slide, f'{vt} conflict {name}')
            else:
                require(i < BASE, f'{vt} slot {i} ({name}) unexpected')
        for name in sorted(eth_used - set(eth_bindings)):
            tail = next((name[len(q):] for q in (f'__ZN{len(base)}{base}', f'__ZNK{len(base)}{base}') if name.startswith(q)), None)
            if tail in override_slot:
                eth_bindings[name] = vt_slots[override_slot[tail]][0] + slide
        eth_used.update(e[0] for e in entries[:len(vt_slots)] if not e[0].startswith(own) and any(c in e[0] for c in eth_family))

    eth_slots = [(int(t, 16), int(d, 16)) for t, d in eth_abi['slots']]
    iface_slots = [(int(t, 16), int(d, 16)) for t, d in eth_abi['interface_slots']]
    eth_vtable('ShengEthernet', 'IOEthernetController', eth_slots)
    eth_vtable('ShengWifiInterface', 'IOEthernetInterface', iface_slots)
    require(not (eth_used - set(eth_bindings)), f'Unbound Ethernet imports: {sorted(eth_used - set(eth_bindings))}')
    eth_text, eth_addrs = '.text\n.p2align 2\n', ''
    for name in sorted(eth_used):
        va = eth_bindings[name]
        if name.endswith('10gMetaClassE') or name.startswith('__ZTV'):
            eth_addrs += f'.globl {name}\n.set {name}, {va:#x}\n'
        else:
            eth_addrs += f'.globl {name}.original\n.set {name}.original, {va:#x}\n'
            eth_text += f'.globl {name}\n{name}:\n bti c\n b {name}.original\n'
    (eth_out / 'eth-bindings.S').write_text(eth_text)
    (eth_out / 'eth-addresses.S').write_text(eth_addrs)
    assemble(eth_out / 'eth-bindings.S', eth_out / 'eth-bindings.o')
    assemble(eth_out / 'eth-addresses.S', eth_out / 'eth-addresses.o')
    eth_late = eth_out / 'ShengEthernet.late.o'
    make_late(objcopy, eth_obj, eth_late, 'ShengEthernet.cpp')

    # 6b. NativeSoftGpu (optional software IOAccelerator stub activated by boot-arg soft-gpu=1)
    soft_gpu_src = pkg / 'NativeSoftGpu.cpp'
    soft_gpu_obj = out / 'NativeSoftGpu.o'
    compile_cpp(soft_gpu_src, soft_gpu_obj)

    # 6c. OPD2513 NT36536 SPI Touch + IOHIDDevice (26C5035r)
    sys.path.insert(0, str(pkg / 'touch'))
    from build_touch import build_touch_objects
    touch_objs = build_touch_objects(
        tree=tree, pkg=pkg, out=out, slide=slide, abi_sha=abi['kernelcache_sha256'],
        pure_target=PURE_TARGET, sdk=sdk, triple=triple, objcopy=objcopy,
        compile_c=compile_c, compile_cpp=compile_cpp, assemble=assemble, make_late=make_late,
        object_symbols=object_symbols, object_vtable=object_vtable, discriminator=discriminator,
        require=require, run=run,
    )

    # 6d. OPD2513 SM8850P DWC3 USB-C Direct (AppleUSBXDCI + AppleUSBXHCI, 26C5035r)
    sys.path.insert(0, str(pkg / 'usb'))
    from build_usb import build_usb_objects
    usb_objs = build_usb_objects(
        pkg=pkg, out=out, slide=slide, abi_sha=abi['kernelcache_sha256'],
        pure_target=PURE_TARGET, objcopy=objcopy,
        compile_cpp=compile_cpp, assemble=assemble, make_late=make_late,
        object_symbols=object_symbols, object_vtable=object_vtable, discriminator=discriminator,
        require=require,
    )

    # 6e. OPD2513 SM8850P Audio (ADSP + GLINK + 6x TFA98xx-v6 + AudioReach + ShengAudioService)
    sys.path.insert(0, str(pkg / 'audio'))
    from build_audio import build_audio_objects
    audio_objs = build_audio_objects(
        tree=tree, pkg=pkg, out=out, objcopy=objcopy,
        compile_c=compile_c, compile_cpp=compile_cpp, make_late=make_late, require=require, run=run,
    )

    # 6f. OPD2513 SM8850P Wi-Fi (PCIe0 + Peach WCN786x 17cb:110e)
    sys.path.insert(0, str(pkg / 'wifi'))
    from build_wifi import build_wifi_objects
    wifi_objs = build_wifi_objects(pkg=pkg, out=out, compile_c=compile_c, compile_cpp=compile_cpp)

    # 6g. OPD2513 SM8850P Bluetooth (QUP3 SE5 HS-UART + QcaBluetooth /dev/cu.BLTH)
    sys.path.insert(0, str(pkg / 'bluetooth'))
    from build_bluetooth import build_bluetooth_objects
    bt_objs = build_bluetooth_objects(
        tree=tree, pkg=pkg, out=out, compile_cpp=compile_cpp, require=require, run=run,
    )

    # 6h. OPD2513 SM8850P Power Subsystem (PSCI + SCMI CpuFreq + SOCCP Battery + SPMI Buttons)
    sys.path.insert(0, str(pkg / 'power'))
    from build_power import build_power_objects
    power_objs = build_power_objects(
        tree=tree, pkg=pkg, out=out, objcopy=objcopy,
        compile_c=compile_c, compile_cpp=compile_cpp, make_late=make_late, require=require, run=run,
    )

    # 6i. MinimalAppleACM (software AppleCredentialManager for ARM64 without SEP, gated by acm=1|2|3)
    sys.path.insert(0, str(pkg / 'acm'))
    from build_acm import build_acm_objects
    acm_objs = build_acm_objects(
        pkg=pkg, out=out, objcopy=objcopy,
        compile_c=compile_c, compile_cpp=compile_cpp, make_late=make_late,
    )

    # 6j. OPD2513 SM8850P DisplayPort Alt Mode link/EDID/training driver (gated by icedp/icedp_s3/icedp_out)
    sys.path.insert(0, str(pkg / 'dp'))
    from build_dp import build_dp_objects
    dp_objs = build_dp_objects(tree=tree, pkg=pkg, out=out, require=require, run=run)

    # 6k. OPD2513 SM8850P Iris VPU 4.0 + VideoToolbox Paravirtualization Driver (gated by icevideo=1)
    sys.path.insert(0, str(pkg / 'video'))
    from build_video import build_video_objects
    video_objs = build_video_objects(
        tree=tree, pkg=pkg, out=out, objcopy=objcopy,
        compile_c=compile_c, compile_cpp=compile_cpp, make_late=make_late, require=require,
    )

    # 6l. OPD2513 SM8850P Camera (SC820CS/SC1320CS + CAMSS + IcelandCamera IOKit Service)
    sys.path.insert(0, str(pkg / 'camera'))
    from build_camera import build_camera_objects
    camera_objs = build_camera_objects(
        tree=tree, pkg=pkg, out=out, objcopy=objcopy,
        compile_cpp=compile_cpp, make_late=make_late, require=require, run=run,
    )

    # 7. Archive into libNativeLegacyDisplay.late.a + emit build-report.json
    archive = out / 'libNativeLegacyDisplay.late.a'
    archive.unlink(missing_ok=True)
    archive_objs = [
        disp_late, out / 'original-bindings.o', out / 'original-addresses.o',
        out / 'IcelandLegacyDisplayProbe.o', out / 'IcelandDpuDirect.o', out / 'LegacyDisplaySupport27.o', gop_late,
        out / 'KeyStoreProbe.o', aks_late,
        aes_late, out / 'aes-bindings.o', out / 'aes-addresses.o', out / 'SoftwareAesProbe.o',
        eth_late, eth_out / 'eth-bindings.o', eth_out / 'eth-addresses.o',
        soft_gpu_obj,
        *touch_objs,
        *usb_objs,
        *audio_objs,
        *wifi_objs,
        *bt_objs,
        *power_objs,
        *acm_objs,
        *dp_objs,
        *video_objs,
        *camera_objs,
    ]
    run(['xcrun', 'ar', 'rcs', str(archive), *map(str, archive_objs)])

    sources = [
        disp_src, gop_dir / 'NativeLegacyRequest.h', gop_dir / 'NativeGOPPresenter.cpp',
        gop_dir / 'NativeGOPWire.h', gop_dir / 'NativeHalfCodes.h', gop_dir / 'NativeLatchSchedule.h',
        gop_dir / 'NativeScanReturn.h', gop_dir / 'NativeSnapshotPin.h', gop_dir / 'NativeTimedPresent.h',
        probe_src, abi_path, pkg / 'KeyStoreProbe.cpp', aks_src,
        aes_src, aes_dir / 'OriginalAESABI.h', pkg / 'SoftwareAesProbe.cpp', aes_abi_path,
        eth_src, eth_abi_path, soft_gpu_src,
    ]

    def rel(p: Path) -> str:
        try:
            return str(p.relative_to(tree))
        except ValueError:
            return str(p)

    (out / 'build-report.json').write_text(json.dumps(dict(
        source_sha256={rel(p): sha(p) for p in sources},
        generated_abi_sha256=sha(out / 'OriginalLegacyFramebufferABI.h'),
        kernelcache_sha256=abi['kernelcache_sha256'],
        compiled_object_sha256=sha(disp_obj),
        late_object_sha256=sha(disp_late),
        archive_sha256=sha(archive),
        bindings={n: hex(v) for n, v in bindings.items()},
        virtual_entries=len(slots),
        owned_entries=owned,
        inherited_native_entries=native,
        original_bindings='fixed-collection-addresses',
        original_instructions_modified=False,
    ), indent=2) + '\n')
    print(f'SUCCESS NativeLegacyDisplay+AKS+AES (26C5035r): {len(owned)} owned, {len(native)} native, '
          f'{len(bindings)} Legacy + {len(aes_used)} AES bindings -> {archive} ({archive.stat().st_size} B)')


if __name__ == '__main__':
    main()
