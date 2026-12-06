# SPDX-License-Identifier: GPL-2.0-only
"""aurora-sep-policy-change arms its allowance where SELinux isn't installed."""
from pathlib import Path
import importlib.machinery
import importlib.util
import os
import tempfile
import unittest
from unittest.mock import patch

SCRIPT = Path(__file__).resolve().parents[1] / 'aurora-sep-policy-change'
LOADER = importlib.machinery.SourceFileLoader('policy_change', str(SCRIPT))
M = importlib.util.module_from_spec(importlib.util.spec_from_loader('policy_change', LOADER))
LOADER.exec_module(M)


class ArmTest(unittest.TestCase):
    def test_arm_without_restorecon(self):
        with tempfile.TemporaryDirectory() as d:
            allow = os.path.join(d, 'allow-once.bin')
            # PATH holds only the empty temporary directory, as on a system without SELinux
            with patch.object(M, 'ALLOW', allow), patch.dict(os.environ, {'PATH': d}):
                M.arm(b'record')
            self.assertEqual(Path(allow).read_bytes(), b'record')
            self.assertFalse(os.path.exists(allow + '.tmp'))


def _make_sysfs_part(root, name, rel_device_path, platform_rel, driver_name,
                     partname='iBootSystemContainer', devtype='partition',
                     major=259, minor=1):
    sys_bus = root / 'sys/bus/platform'
    (sys_bus / 'drivers').mkdir(parents=True, exist_ok=True)
    dev_dir = root / 'sys/devices' / rel_device_path
    dev_dir.mkdir(parents=True, exist_ok=True)
    if platform_rel is not None:
        plat = root / 'sys/devices' / platform_rel
        plat.mkdir(parents=True, exist_ok=True)
        if not (plat / 'subsystem').exists():
            (plat / 'subsystem').symlink_to(sys_bus)
        if driver_name is not None:
            drv = sys_bus / 'drivers' / driver_name
            drv.mkdir(parents=True, exist_ok=True)
            if not (plat / 'driver').exists():
                (plat / 'driver').symlink_to(drv)
    lines = [f'DEVNAME={name}', f'DEVTYPE={devtype}', f'MAJOR={major}', f'MINOR={minor}']
    if partname is not None:
        lines.append(f'PARTNAME={partname}')
    (dev_dir / 'uevent').write_text('\n'.join(lines) + '\n')
    sys_block = root / 'sys/class/block'
    sys_block.mkdir(parents=True, exist_ok=True)
    (sys_block / name).symlink_to(dev_dir)
    dev_root = root / 'dev'
    dev_root.mkdir(parents=True, exist_ok=True)
    dev_node = dev_root / name
    dev_node.write_bytes(b'')
    return dev_node


class InternalIscDiscoveryTest(unittest.TestCase):
    def test_selects_ans_partition_despite_usb_and_pcie_decoys_and_partlabel(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            # USB decoy sorts earlier ('aaa1') and owns by-partlabel.
            usb = _make_sysfs_part(
                root, 'aaa1',
                'platform/soc/382280000.usb/xhci-hcd.0.auto/usb1/block/aaa/aaa1',
                'platform/soc/382280000.usb/xhci-hcd.0.auto', 'xhci-hcd',
                major=8, minor=1,
            )
            # PCIe NVMe decoy.
            _make_sysfs_part(
                root, 'nvme1n1p1',
                'platform/soc/690000000.pcie/pci0000:00/nvme/nvme1/nvme1n1/nvme1n1p1',
                'platform/soc/690000000.pcie', 'pcie-apple',
                major=259, minor=9,
            )
            # Internal ANS NVMe partition.
            ans = _make_sysfs_part(
                root, 'nvme0n1p1',
                'platform/soc/27bcc0000.nvme/nvme/nvme0/nvme0n1/nvme0n1p1',
                'platform/soc/27bcc0000.nvme', 'nvme-apple',
                major=259, minor=1,
            )
            partlabel_dir = root / 'dev/disk/by-partlabel'
            partlabel_dir.mkdir(parents=True)
            (partlabel_dir / 'iBootSystemContainer').symlink_to(usb)

            device, rdev = M.find_internal_isc(root / 'sys/class/block', root / 'dev')
            self.assertEqual(device, ans)
            self.assertEqual(rdev, (259, 1))

    def test_refuses_usb_decoy_nested_under_ans_ancestor(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            # Nearest platform ancestor is xhci-hcd, even if a higher ancestor is nvme-apple.
            _make_sysfs_part(
                root, 'sda1',
                'platform/fake-ans/xhci-hcd.0.auto/block/sda/sda1',
                'platform/fake-ans/xhci-hcd.0.auto', 'xhci-hcd',
                major=8, minor=1,
            )
            ans_top = root / 'sys/devices/platform/fake-ans'
            (ans_top / 'subsystem').symlink_to(root / 'sys/bus/platform')
            drv = root / 'sys/bus/platform/drivers/nvme-apple'
            drv.mkdir(parents=True, exist_ok=True)
            (ans_top / 'driver').symlink_to(drv)

            with self.assertRaises(ValueError):
                M.find_internal_isc(root / 'sys/class/block', root / 'dev')

    def test_refuses_loop_whole_disk_and_rdev_mismatch(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            _make_sysfs_part(
                root, 'loop0p1', 'virtual/block/loop0/loop0p1', None, None,
                major=259, minor=3,
            )
            _make_sysfs_part(
                root, 'nvme0n1',
                'platform/soc/27bcc0000.nvme/nvme/nvme0/nvme0n1',
                'platform/soc/27bcc0000.nvme', 'nvme-apple',
                devtype='disk', major=259, minor=0,
            )
            with self.assertRaises(ValueError):
                M.find_internal_isc(root / 'sys/class/block', root / 'dev')

            _make_sysfs_part(
                root, 'nvme0n1p1',
                'platform/soc/27bcc0000.nvme/nvme/nvme0/nvme0n1/nvme0n1p1',
                'platform/soc/27bcc0000.nvme', 'nvme-apple',
                major=259, minor=1,
            )
            fake_stat = type('S', (), {'st_mode': 0o060600, 'st_rdev': os.makedev(8, 1)})()
            with patch.object(M.os, 'fstat', return_value=fake_stat):
                with self.assertRaisesRegex(ValueError, 'changed device number'):
                    M.open_internal_isc(root / 'sys/class/block', root / 'dev')


if __name__ == '__main__':
    unittest.main()
