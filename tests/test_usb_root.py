"""No vendor images, physical drives or mobile devices required."""
import hashlib
import os
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest

PACKAGE = Path(__file__).resolve().parents[1] / 'package'
sys.path.insert(0, str(PACKAGE))
import iceland_usb_root as usb


class ExternalRoot(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.work = Path(tmp.name)
        self.inputs, self.pins = [], {}
        for name, data in zip(usb.NAMES, [b'a' * usb.MIB + b'b' * 512, b'c' * 4096, b'd' * 512]):
            p = self.work / name
            p.write_bytes(data)
            self.inputs.append(p)
            self.pins[name] = hashlib.sha256(data).hexdigest()
        self.image = self.work / 'fixture.shngroot'
        usb.pack(self.inputs, self.image, self.pins)

    def test_kernel_reader(self):
        usb.emit_index(self.image, self.work / 'IcelandUsbIndex.h', self.pins)
        exe = self.work / 'test-reader'
        subprocess.run([os.getenv('CXX', 'c++'), '-std=c++17', '-Wall', '-Wextra', '-Werror',
                        '-I', PACKAGE, '-I', self.work, Path(__file__).with_name('usb_reader.cpp'),
                        '-lcrypto', '-o', exe], check=True)
        subprocess.run([exe, self.image], check=True)

    def test_format(self):
        data = self.image.read_bytes()
        self.assertEqual(struct.unpack_from('<8sIIQ', data), (b'SHNGROOT', 1, 3, len(data)))
        self.assertEqual(hashlib.sha256(data[:4064]).digest(), data[4064:4096])
        self.assertEqual(len(data), 5 * usb.MIB)
        for i, name in enumerate(usb.NAMES):
            row = struct.unpack_from('<32sQQII32s40s', data, 24 + i * 128)
            self.assertEqual(row[0].rstrip(b'\0').decode(), name)
            self.assertEqual(row[1], (1, 3, 4)[i] * usb.MIB)
            self.assertEqual(row[2], self.inputs[i].stat().st_size)
            self.assertEqual(row[3:5], (512, 1))
            self.assertEqual(row[5].hex(), self.pins[name])

    def test_reject_damage_in_every_region(self):
        data = self.image.read_bytes()
        for pos in (0, 8, 12, 16, 24, 64, 76, 80, 4064, 4097, usb.MIB, 2*usb.MIB+515,
                    3*usb.MIB, 4*usb.MIB, len(data)-1):
            with self.subTest(pos=pos):
                broken = bytearray(data)
                broken[pos] ^= 1
                self.image.write_bytes(broken)
                with self.assertRaises(ValueError):
                    usb.verify(self.image, self.pins)
        for variant in (data[:-1], data+b'X', data[:4096]):
            self.image.write_bytes(variant)
            with self.assertRaises(ValueError):
                usb.verify(self.image, self.pins)

    def test_wrong_profile_and_overlap(self):
        wrong = dict(self.pins, OS='00'*32)
        with self.assertRaises(ValueError):
            usb.verify(self.image, wrong)
        for pos, val in [(24+128+32, usb.MIB), (24+32, 2**64-1), (24+40, 2**64-1)]:
            data = bytearray(self.image.read_bytes())
            struct.pack_into('<Q', data, pos, val)
            data[4064:4096] = hashlib.sha256(data[:4064]).digest()
            self.image.write_bytes(data)
            with self.assertRaises(ValueError):
                usb.verify(self.image, self.pins)

    def test_do_not_overwrite(self):
        old = self.image.read_bytes()
        with self.assertRaises(ValueError):
            usb.pack(self.inputs, self.image, self.pins)
        self.assertEqual(self.image.read_bytes(), old)
        for output in (self.work / 'userdata.img', self.work / 'absent.shngroot'):
            with self.assertRaises(ValueError):
                usb.pack(self.inputs, output, dict(self.pins, App='ff'*32))
            self.assertFalse(output.exists())
        link = self.work / 'symlink.shngroot'
        link.symlink_to(self.image)
        with self.assertRaises(ValueError):
            usb.verify(link, self.pins)

    def test_no_internal_transport(self):
        sources = '\n'.join((PACKAGE / p).read_text() for p in
                            ('IcelandUfs.cpp', 'IcelandSourceStorage.cpp'))
        for item in ('opd_ufs_', 'opd2513_ufs_', 'kIOStorageAccessReaderWriter',
                     'kIOStorageAccessWriter', 'media->write(', 'spec_.writable'):
            self.assertNotIn(item, sources)
        for item in ('kIOStorageAccessReader', 'iceland-usb-root', 'IOUSBHostDevice',
                     'reader.load(0)', 'reader.copy(', 'getDirection() != kIODirectionIn'):
            self.assertIn(item, sources)


if __name__ == '__main__':
    unittest.main()
