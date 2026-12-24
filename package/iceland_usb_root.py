#!/usr/bin/env python3
"""Build or check a regular, external SHNGROOT file. No device I/O."""
import argparse
import hashlib
import os
from pathlib import Path
import stat
import struct
import tomllib

MIB = 1 << 20
LIMIT = 64 << 30
NAMES = ('OS', 'SystemOS', 'App')
ROW = struct.Struct('<32sQQII32s40s')
PROFILE = 'macos-27.3-26C5035r'


def require(ok, why):
    if not ok:
        raise ValueError(why)


def checked_file(path):
    path = Path(path)
    require(path.is_file() and not path.is_symlink(), f'{path}: expected a regular input file')
    return path


def alignment(n):
    return (n + MIB - 1) // MIB * MIB


def layout(sizes):
    require(len(sizes) == 3, 'need OS, SystemOS, App in order')
    pos, result = MIB, []
    for n in sizes:
        require(n > 0 and n % 512 == 0 and pos + n <= LIMIT, 'bad raw disk size')
        result.append((pos, n))
        pos += alignment(n)
    return pos, result


def header(sizes, pins):
    total, rows = layout(sizes)
    data = bytearray(4096)
    struct.pack_into('<8sIIQ', data, 0, b'SHNGROOT', 1, len(rows), total)
    for i, (name, (offset, size)) in enumerate(zip(NAMES, rows)):
        pin = bytes.fromhex(pins[name])
        require(len(pin) == 32, f'{name}: invalid profile digest')
        ROW.pack_into(data, 24 + i * ROW.size, name.encode(), offset, size, 512, 1, pin, bytes(40))
    data[4064:] = hashlib.sha256(data[:4064]).digest()
    return bytes(data)


def stream(handle, size, name, pin, target=None, chunks=None):
    # Data pins cover only the raw disk. Each I/O pin includes zero padding
    # through the end of the last MiB so runtime reads never cross the container.
    digest = hashlib.sha256()
    while size:
        n = min(size, MIB)
        data = handle.read(n if target is not None else MIB)
        require(len(data) == (n if target is not None else MIB), f'{name}: short read')
        digest.update(data[:n])
        if target is not None:
            target.write(data.ljust(MIB, b'\0'))
        else:
            require(not any(data[n:]), f'{name}: nonzero padding')
            chunks.append(hashlib.sha256(data).digest())
        size -= n
    require(digest.hexdigest() == pin, f'{name}: raw disk does not match the OS profile')


def pack(paths, output, pins):
    inputs = [checked_file(p) for p in paths]
    sizes = [p.stat().st_size for p in inputs]
    first = header(sizes, pins)
    output = Path(output)
    require(output.suffix == '.shngroot', 'output must end in .shngroot')
    require(not output.exists() and not output.is_symlink(), 'refusing to overwrite a path')
    handle = output.open('xb')
    try:
        with handle:
            require(stat.S_ISREG(os.fstat(handle.fileno()).st_mode), 'regular output required')
            handle.write(first.ljust(MIB, b'\0'))
            for path, name, size in zip(inputs, NAMES, sizes):
                with path.open('rb') as src:
                    stream(src, size, name, pins[name], target=handle)
                    require(not src.read(1), f'{name}: source size changed')
    except BaseException:
        output.unlink(missing_ok=True)
        raise


def verify(path, pins):
    # Reconstruct the entire canonical manifest, including all unused bytes.
    # The media cannot supply its own trusted digest, offset or volume ID.
    with checked_file(path).open('rb') as src:
        data = src.read(MIB)
        require(len(data) == MIB, 'short header')
        sizes = [ROW.unpack_from(data, 24 + i * ROW.size)[2] for i in range(3)]
        total, rows = layout(sizes)
        require(os.fstat(src.fileno()).st_size == total, 'wrong file length')
        require(data == header(sizes, pins).ljust(MIB, b'\0'), 'noncanonical external header')
        chunks = [hashlib.sha256(data).digest()]
        for name, size in zip(NAMES, sizes):
            stream(src, size, name, pins[name], chunks=chunks)
        require(not src.read(1) and len(chunks) == total // MIB, 'trailing bytes')
    return rows, chunks


def emit_index(image, output, pins):
    rows, chunks = verify(image, pins)
    with Path(output).open('w', encoding='ascii') as f:
        f.write('// Private build output. Never commit.\n')
        f.write('static const IcelandUsb::Window kUsbWindows[3] = {\n')
        for off, size in rows:
            f.write('    {%dULL, %dULL},\n' % (off, size))
        f.write('};\nstatic const uint8_t kUsbHashes[][32] = {\n')
        for digest in chunks:
            f.write('    {' + ','.join(str(x) for x in digest) + '},\n')
        f.write('};\n')


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--core', type=Path, required=True, help='local UniXNU source')
    sub = cli.add_subparsers(dest='action', required=True)
    create = sub.add_parser('pack')
    create.add_argument('raw', nargs=3, type=Path, help='OS, SystemOS and App raw disks, in order')
    create.add_argument('output', type=Path)
    sub.add_parser('check').add_argument('image', type=Path)
    args = cli.parse_args()
    try:
        spec = tomllib.loads((args.core / 'profiles/os' / PROFILE / 'profile.toml').read_text())
        require(spec['os']['name'] == PROFILE, 'unexpected OS profile')
        pins = {n: spec['root'][n.lower() + '_image_sha256'] for n in NAMES}
        if args.action == 'pack':
            pack(args.raw, args.output, pins)
            print('Created local external-root file. No device written.')
        else:
            _, hashes = verify(args.image, pins)
            print(f'Checked all three volumes and {len(hashes)} MiB of external media.')
    except (OSError, ValueError, KeyError) as exc:
        cli.error(str(exc))


if __name__ == '__main__':
    main()
