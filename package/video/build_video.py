# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Build helper for OnePlus Pad 3 Pro (OPD2513) SM8850P Iris VPU 4.0 + VideoToolbox Paravirt."""
import struct
from pathlib import Path


def _move_text_const_to_data_const(obj_path: Path):
    """Move plain S_REGULAR __TEXT,__const into read-only __DATA_CONST,__const to preserve __PRELINK_TEXT budget."""
    data = bytearray(obj_path.read_bytes())
    if len(data) < 32 or struct.unpack_from('<I', data, 0)[0] != 0xfeedfacf:
        return
    ncmds = struct.unpack_from('<I', data, 16)[0]
    off = 32
    text_const_offs = []
    has_data_const = False
    for _ in range(ncmds):
        cmd, sz = struct.unpack_from('<II', data, off)
        if cmd == 0x19:  # LC_SEGMENT_64
            nsects = struct.unpack_from('<I', data, off + 64)[0]
            so = off + 72
            for _ in range(nsects):
                sn = data[so:so + 16].rstrip(b'\0')
                sg = data[so + 16:so + 32].rstrip(b'\0')
                flags = struct.unpack_from('<I', data, so + 64)[0]
                if sg == b'__DATA_CONST' and sn == b'__const':
                    has_data_const = True
                elif sg == b'__TEXT' and sn == b'__const' and flags == 0:
                    text_const_offs.append(so)
                so += 80
        off += sz
    if not has_data_const and text_const_offs:
        for so in text_const_offs:
            data[so + 16:so + 32] = b'__DATA_CONST\x00\x00\x00\x00'
        obj_path.write_bytes(data)


def build_video_objects(
    *,
    tree: Path,
    pkg: Path,
    out: Path,
    objcopy: str,
    compile_c,
    compile_cpp,
    make_late,
    require,
):
    video_dir = pkg / 'video'
    video_out = out / 'video'
    video_out.mkdir(parents=True, exist_ok=True)

    ws_root = pkg.parents[2]
    sheng_pkg = ws_root / 'checkouts/UniXNU-sheng/package'
    iris_dir = ws_root / 'checkouts/UniXNU-sheng/drivers/QcomIris'
    iris_src = iris_dir / 'src'
    iris_inc = iris_dir / 'include'
    iris_kern = iris_dir / 'kernel'
    iris_linux = iris_dir / 'deps/linux/drivers/media/platform/qcom/iris'
    iris_shim = iris_dir / 'shim'
    smmu_dir = tree / 'kits/ArmSmmu4K'

    require((iris_linux / 'iris_vpu_buffer.c').is_file(), f'Missing {iris_linux / "iris_vpu_buffer.c"}')
    require((iris_kern / 'VtParavirt.cpp').is_file(), f'Missing {iris_kern / "VtParavirt.cpp"}')
    require((smmu_dir / 'ArmSmmu4KLive.h').is_file(), f'Missing {smmu_dir / "ArmSmmu4KLive.h"}')

    c_flags = (
        '-I', str(video_dir),
        '-I', str(iris_inc),
        '-I', str(iris_kern),
        '-I', str(iris_shim),
        '-I', str(iris_linux),
        '-I', str(smmu_dir),
        '-I', str(sheng_pkg),
        '-Wno-sign-compare',
        '-Wno-unused-function',
        '-Wno-unused-const-variable',
    )

    # Core QcomIris C sources (IrisVpu.c & IrisBuffers.c replaced by SM8850P VPU 4.0 KaanapaliIris*.c)
    c_sources = [
        (video_dir / 'KaanapaliIrisBuffers.c', 'KaanapaliIrisBuffers.o'),
        (iris_src / 'IrisCore.c', 'IrisCore.o'),
        (iris_src / 'IrisHfi.c', 'IrisHfi.o'),
        (iris_src / 'IrisIova.c', 'IrisIova.o'),
        (iris_src / 'IrisMmu.c', 'IrisMmu.o'),
        (iris_src / 'IrisSession.c', 'IrisSession.o'),
        (iris_src / 'IrisSystem.c', 'IrisSystem.o'),
        (iris_linux / 'iris_vpu_buffer.c', 'iris_vpu_buffer.o'),
        (video_dir / 'KaanapaliVideoCc.c', 'KaanapaliVideoCc.o'),
        (video_dir / 'KaanapaliIrisVpu.c', 'KaanapaliIrisVpu.o'),
    ]

    objs = []
    for src, dst_name in c_sources:
        dst = video_out / dst_name
        compile_c(src, dst, c_flags)
        _move_text_const_to_data_const(dst)
        objs.append(dst)

    cpp_flags = (
        '-I', str(video_dir),
        '-I', str(iris_inc),
        '-I', str(iris_kern),
        '-I', str(iris_shim),
        '-I', str(iris_linux),
        '-I', str(smmu_dir),
        '-I', str(sheng_pkg),
        '-Wno-sign-compare',
        '-Wno-unused-function',
        '-Wno-unused-const-variable',
        '-Wno-unused-variable',
    )

    media_o = video_out / 'IrisMedia.o'
    vthost_o = video_out / 'VtHost.o'
    vtpv_o = video_out / 'VtParavirt.o'
    vtpv_late = video_out / 'VtParavirt.late.o'
    probe_o = video_out / 'IcelandVideoProbe.o'

    # Heap-allocate IrisMedia's 149 KiB static gTable[8] + gRing[256] so __DATA fits inside the prelink budget.
    media_src = (iris_kern / 'IrisMedia.cpp').read_text()
    media_src = media_src.replace(
        'Media gTable[MaxSessions];\nuint32_t gNextId = 1;\nNote gRing[RingSize];',
        'Media *gTable = nullptr;\nuint32_t gNextId = 1;\nNote *gRing = nullptr;\n'
        'static bool ensureMediaHeap() {\n'
        '    if (!gTable) gTable = static_cast<Media *>(IOMallocZeroData(sizeof(Media) * MaxSessions));\n'
        '    if (!gRing) gRing = static_cast<Note *>(IOMallocZeroData(sizeof(Note) * RingSize));\n'
        '    return gTable && gRing;\n'
        '}',
        1,
    )
    media_src = media_src.replace(
        '    for (Media &m : gTable) if (m.used && m.id == id) return &m;',
        '    if (!gTable) return nullptr;\n    for (unsigned i = 0; i < MaxSessions; ++i) if (gTable[i].used && gTable[i].id == id) return &gTable[i];',
        1,
    )
    media_src = media_src.replace(
        '    for (Media &candidate : gTable) if (!candidate.used) { m = &candidate; break; }',
        '    if (ensureMediaHeap()) for (unsigned i = 0; i < MaxSessions; ++i) if (!gTable[i].used) { m = &gTable[i]; break; }',
        1,
    )
    media_heap_cpp = video_out / 'IrisMediaHeap.cpp'
    media_heap_cpp.write_text(media_src)

    compile_cpp(media_heap_cpp, media_o, cpp_flags)
    compile_cpp(iris_kern / 'VtHost.cpp', vthost_o, cpp_flags)
    compile_cpp(iris_kern / 'VtParavirt.cpp', vtpv_o, cpp_flags)
    make_late(objcopy, vtpv_o, vtpv_late, 'VtParavirt.cpp')
    compile_cpp(video_dir / 'IcelandVideoProbe.cpp', probe_o, cpp_flags)
    for o in (media_o, vthost_o, vtpv_late, probe_o):
        _move_text_const_to_data_const(o)

    objs += [media_o, vthost_o, vtpv_late, probe_o]
    print(f'SUCCESS IcelandVideo SM8850P Iris VPU 4.0 + VtParavirt (26C5035r): {len(objs)} objects')
    return objs
