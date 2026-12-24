#!/usr/bin/env python3
"""Offline 12+256 board checks. Does not talk to a device or authorize installation."""
import argparse
import ast
import re
import struct
import sys
import tempfile
import tomllib
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]


def require(ok, why):
    if not ok:
        raise SystemExit('STOP: ' + why)


def check_report(path, dts, span):
    data = path.read_text(encoding='utf-8-sig')
    for expected in ('model=OPD2513 device=OP6547L1', 'reader_uid=0', 'RESULT=CORE_FIELDS_READ'):
        require(expected in data.splitlines(), 'missing ' + expected)
    # Compare every nonempty fixed reservation. Do not turn size-only CMA pools into addresses.
    def prop(name):
        match = re.search(r'^/sys/firmware/devicetree/base/' + re.escape(name)
                          + r'\n((?: [0-9a-fA-F ]+\n)+)', data, re.M)
        require(match, 'DT property ' + name)
        return bytes.fromhex(match[1])

    for prefix in ('', 'reserved-memory/'):
        for prop_name in ('#address-cells', '#size-cells'):
            require(prop(prefix + prop_name) == struct.pack('>I', 2), 'expected two-cell DT')
    mem = sorted(struct.iter_unpack('>QQ', prop('memory/reg')))
    cursor = span[0]
    for start, size in mem:
        if start <= cursor < start + size:
            cursor = start + size
    require(cursor >= span[1], 'hole in primary DT range')
    iomem = [(int(a, 16), int(b, 16)+1, kind) for a, b, kind in
             re.findall(r'^\s*([a-f0-9]+)-([a-f0-9]+) : (System RAM|reserved)$', data, re.M)]
    require(any(a <= span[0] and b >= span[1] and k == 'System RAM' for a, b, k in iomem),
            'Linux did not report this span as RAM')
    require(not any(k == 'reserved' and a < span[1] and span[0] < b for a, b, k in iomem),
            'primary span intersects an iomem reservation')
    names = re.findall(r'reserved-memory/([^/\n]+)/reg\n', data)
    fixed = sorted((a, n) for name in names for a, n in
                   struct.iter_unpack('>QQ', prop('reserved-memory/' + name + '/reg')) if n)
    cells = re.findall(r'reg\s*=\s*<([^>]+)>', dts.split('reserved-memory {', 1)[1])
    compiled = [struct.unpack('>QQ', struct.pack('>IIII', *(int(x, 0) for x in row.split())))
                for row in cells]
    require(fixed and fixed == sorted(compiled), 'fixed DT reservation mismatch')
    require(all(a+n <= span[0] or a >= span[1] for a, n in fixed), 'DT reservation in span')
    print('Fixed reservations matched:', len(fixed))
    storage = re.search(r'^/sys/block/sda size512=(\d+) logical_bytes=(\d+)\n'
                        r'vendor=(.+)\nmodel=(.+)', data, re.M)
    require(storage and storage[3].strip() == 'SAMSUNG' and storage[4].strip() == 'KLUEG4RHKF-F0H1',
            'unexpected UFS model')
    blocks, lbs = map(int, storage.group(1, 2))
    require(lbs == 4096 and blocks == 61853696 * 8, 'unexpected sda geometry')
    entries = re.findall(r'^/sys/block/sda/(sda\d+) start512=(\d+) size512=(\d+) PARTNAME=(\S+)$',
                         data, re.M)
    ranges = {}
    for dev, start, size, label in entries:
        a, n = int(start), int(size)
        require(a % 8 == n % 8 == 0 and n and a+n <= blocks, 'invalid 512-unit range')
        require(label not in ranges, 'duplicate label')
        ranges[label] = (a//8, (a+n)//8, dev)
    intervals = sorted(ranges.values())
    require(len(intervals) == 15 and len({x[2] for x in intervals}) == 15, 'unexpected sda entries')
    require(all(p[1] == q[0] for p, q in zip(intervals, intervals[1:])), 'overlap or layout change')
    require('unixnu' not in ranges and ranges.get('userdata') == (4444908, 61853691, 'sda15'),
            'stock storage changed; review a new map')
    first, end, _ = ranges['userdata']
    # Half-open comparison only. The third-party layout is not an install destination.
    collision = max(0, min(end, 61853691) - max(first, 39833595)) * lbs
    print('Reference layout overlaps Android userdata by', collision // 2**30, 'GiB')
    require(collision == 84 * 2**30, 'unexpected overlap')
    tree = ast.parse((ROOT / 'package/build-iceland-adreno840.py').read_text())
    pins = next(ast.literal_eval(n.value) for n in tree.body if isinstance(n, ast.Assign)
                and getattr(n.targets[0], 'id', None) == 'EXPECTED_FIRMWARE')
    live = {name: digest for digest, name in re.findall(
        r'^([a-f0-9]{64})  /vendor/firmware/(gen80200_\S+)$', data, re.M)}
    require(len(live) == 4 and live == dict(pins.values()), 'GPU firmware set differs')
    print('Matched four GPU hashes. Firmware binaries and compatibility not verified.')


def check_core(core, soc, board):
    # Use a local core and local SoC checkout; do not fetch or access an IPSW.
    sys.path.insert(0, str(core / 'scripts'))
    from unixnu import profiles, devicetree, userdata, util
    with tempfile.TemporaryDirectory() as tmp:
        args = SimpleNamespace(local_module=['soc:sm8850=' + str(soc)], local=None)
        ctx = SimpleNamespace(root=core, device=ROOT, schema_version=2, raw_board=board,
                              board={}, work=Path(tmp), logs=Path(tmp), args=args)
        ctx.board = profiles.load(ctx)
        require('userdata' not in ctx.board, 'merged profile exposes userdata')
        try:
            userdata.build(ctx)
        except util.Error as exc:
            require('has no [userdata]' in str(exc), str(exc))
        else:
            raise SystemExit('Unexpected userdata target')
        dtb = devicetree.compile_hardware(ctx)
        # Synthetic test identity. Never package or publish this output.
        adt = devicetree.generate(dtb, ctx.board, unique_chip_id='1', data=True)
        for name, value in [('dram-base', 0x8c0000000), ('dram-size', 0x220000000),
                            ('darwinboot-memory-size', 0x180000000),
                            ('darwinboot-memory-floor', 0x8d0000000), ('ephemeral-storage', 1)]:
            width = 4 if name == 'ephemeral-storage' else 8
            key = name.encode().ljust(32, b'\0') + struct.pack('<I', width)
            require(adt.count(key) == 1 and key+value.to_bytes(width, 'little') in adt, name)
        require(b'darwinboot-memory-outside' not in adt, 'outside memory import enabled')
        print('Generated DTB and ADT. Android userdata image target refused.')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--inventory', type=Path, help='private v2 text, never commit')
    p.add_argument('--core', type=Path, help='local UniXNU checkout, requires dtc and --soc')
    p.add_argument('--soc', type=Path, help='local sm8850 SoC checkout')
    args = p.parse_args()
    if bool(args.core) != bool(args.soc):
        p.error('provide --core and --soc together')
    board = tomllib.loads((ROOT/'board.toml').read_text())
    dts = (ROOT/'dts/iceland.dts').read_text()
    conf = board['payload']
    require('userdata' not in board and 'userdata' in
            board['os_overrides'][board['board']['os_profile']]['remove'], 'unsafe userdata target')
    require(not conf['adt']['persistent_data'] and not conf['adt'].get('owned_memory_outside_ranges'),
            'unexpected persistence or memory import')
    require(int(conf['dram_size'], 0) == 0x220000000 and
            'reg = <0x08 0xc0000000 0x02 0x20000000>;' in dts, 'wrong handoff span')
    series = (ROOT/'patches/xnu-12377/series').read_text().splitlines()
    require('iceland-bootb-switch.patch' not in series and
            series.index('iceland-12gb-stock-guard.patch') > series.index('iceland-dynamic-unixnu-gpt.patch'),
            'invalid guard order')
    require('IcelandBootBSwitch' not in (ROOT/'package/power/build_power.py').read_text(),
            'slot switching enabled')
    if args.inventory:
        check_report(args.inventory, dts, (0x8c0000000, 0xae0000000))
    if args.core:
        check_core(args.core.resolve(), args.soc.resolve(), board)
    print('Offline checks passed. NO installation target. No GPT or bootloader verification.')


if __name__ == '__main__':
    main()
