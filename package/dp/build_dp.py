# SPDX-License-Identifier: BSD-2-Clause-Patent
# Build OPD2513 SM8850P DisplayPort Alt Mode link/EDID/training driver (IcelandDp.c).
import json
from pathlib import Path


def build_dp_objects(*, tree: Path, pkg: Path, out: Path, require, run):
    dp_dir = pkg / 'dp'
    dp_out = out / 'dp'
    dp_out.mkdir(parents=True, exist_ok=True)
    dp_obj = dp_out / 'IcelandDp.o'

    bsd_recipe = tree / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/bsd/DEVELOPMENT/kern_exec.o.json'
    require(bsd_recipe.is_file(), f'Missing {bsd_recipe}')
    bsd_rec = json.loads(bsd_recipe.read_text().strip().rstrip(','))
    dp_src = dp_dir / 'IcelandDp.c'
    cmd, argv, i = [], bsd_rec['arguments'], 0
    while i < len(argv):
        val = argv[i]
        if val == bsd_rec['file']:
            cmd.append(str(dp_src))
        elif val == '-o':
            cmd += ['-o', str(dp_obj)]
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
    cmd += [
        '-Oz',
        '-Wall', '-Wextra', '-Werror',
        '-Wno-unused-parameter',
        '-Wno-unused-variable',
        '-Wno-unused-function',
        '-Wno-unused-const-variable',
        '-Wno-unused-but-set-variable',
        '-Wno-sign-compare',
        '-Wno-implicit-fallthrough',
        '-Wno-missing-designated-field-initializers',
        '-I', str(dp_dir),
    ]
    run(cmd, cwd=bsd_rec['directory'])
    return [dp_obj]
