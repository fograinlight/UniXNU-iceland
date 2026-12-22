# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Build helper for OnePlus Pad 3 Pro (OPD2513) SM8850P Camera (SC820CS/SC1320CS + CAMSS + IcelandCamera IOKit)."""
import json
from pathlib import Path


def build_camera_objects(
    *,
    tree: Path,
    pkg: Path,
    out: Path,
    objcopy: str,
    compile_cpp,
    make_late,
    require,
    run,
):
    cam_dir = pkg / 'camera'
    cam_out = out / 'camera'
    cam_out.mkdir(parents=True, exist_ok=True)
    require((cam_dir / 'IcelandCameraHw.c').is_file(), f'Missing {cam_dir / "IcelandCameraHw.c"}')
    require((cam_dir / 'IcelandCamera.cpp').is_file(), f'Missing {cam_dir / "IcelandCamera.cpp"}')

    # Compile IcelandCameraHw.c with XNU's BSD C recipe (uses kern/locks.h, vm/vm_kern.h, sys/proc.h)
    hw_src = cam_dir / 'IcelandCameraHw.c'
    hw_o = cam_out / 'IcelandCameraHw.o'
    bsd_recipe = tree / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/bsd/DEVELOPMENT/kern_exec.o.json'
    bsd_rec = json.loads(bsd_recipe.read_text().strip().rstrip(','))
    cmd, argv, i = [], bsd_rec['arguments'], 0
    while i < len(argv):
        val = argv[i]
        if val == bsd_rec['file']:
            cmd.append(str(hw_src))
        elif val == '-o':
            cmd += ['-o', str(hw_o)]
            i += 1
        elif val in ('-MF', '-MT', '-MQ', '-MJ'):
            i += 1
        elif val in ('-MD', '-MMD', '-MP'):
            pass
        elif val == '-Xclang' and argv[i + 1].startswith('-W'):
            i += 1
        elif val in ('-O0', '-O1', '-O2', '-O3', '-Os'):
            cmd.append('-Oz')
        elif not val.startswith('-W'):
            cmd.append(val)
        i += 1
    cmd += [
        '-Oz', '-Wall', '-Wextra', '-Wno-unused-parameter', '-Wno-sign-compare',
        '-Wno-unused-function', '-Wno-unused-variable',
        '-I', str(cam_dir),
    ]
    run(cmd, cwd=bsd_rec['directory'])

    # Compile IcelandCamera.cpp (IOService + IOUserClient) with make_late for OSMetaClass registration
    svc_o = cam_out / 'IcelandCamera.o'
    svc_late = cam_out / 'IcelandCamera.late.o'
    compile_cpp(cam_dir / 'IcelandCamera.cpp', svc_o, ('-I', str(cam_dir), '-DXNU_TARGET_OS_OSX=1'))
    make_late(objcopy, svc_o, svc_late, 'IcelandCamera.cpp')

    print('SUCCESS IcelandCamera (SC820CS/SC1320CS + CAMSS + IOKit): 2 objects')
    return [hw_o, svc_late]
