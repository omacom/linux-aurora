import importlib.machinery
import importlib.util
from pathlib import Path
import errno
import os
import struct
import tempfile
import unittest
from unittest.mock import patch


SOURCE = Path(__file__).resolve().parents[1] / 'sensor-present'
loader = importlib.machinery.SourceFileLoader('sensor_present', str(SOURCE))
spec = importlib.util.spec_from_loader(loader.name, loader)
sensor_present = importlib.util.module_from_spec(spec)
loader.exec_module(sensor_present)


class SensorPresenceTests(unittest.TestCase):
    def probe(self, version, attached):
        def ioctl(fd, request, buffer, mutate):
            self.assertEqual(fd, 9)
            self.assertEqual(request, sensor_present.GET_INFO)
            self.assertTrue(mutate)
            struct.pack_into('=II', buffer, 0, version, attached)

        with patch.object(sensor_present.os, 'open', return_value=9), \
             patch.object(sensor_present.os, 'close') as close, \
             patch.object(sensor_present.fcntl, 'ioctl', side_effect=ioctl):
            result = sensor_present.present('/dev/test-reader', sysfs='/nonexistent', wait=0)
        close.assert_called_once_with(9)
        return result

    def test_supported_interfaces_require_a_physical_reader(self):
        for version in (4, 5):
            with self.subTest(version=version):
                self.assertTrue(self.probe(version, 1))
                for sensor in (0, 2):
                    self.assertFalse(self.probe(version, sensor))
        for version in (0, 3, 6, 0xffffffff):
            self.assertFalse(self.probe(version, 1))

    def test_ioctl_failure_closes_the_device(self):
        with patch.object(sensor_present.os, 'open', return_value=9), \
             patch.object(sensor_present.os, 'close') as close, \
             patch.object(sensor_present.fcntl, 'ioctl', side_effect=OSError):
            with self.assertRaises(OSError):
                sensor_present.present('/dev/test-reader', sysfs='/nonexistent', wait=0)
        close.assert_called_once_with(9)

    def test_missing_device_is_not_advertised(self):
        with patch.object(sensor_present.os, 'open', side_effect=FileNotFoundError):
            with self.assertRaises(FileNotFoundError):
                sensor_present.present('/dev/missing', sysfs='/nonexistent', wait=0)


class BringupRaceTests(unittest.TestCase):
    """GET_INFO reads 0 until the reader's driver binds; diag/sensor_attach
    says whether the driver has decided."""

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.diag = os.path.join(self.tmp.name, '2a0000000.sep', 'diag')
        os.makedirs(self.diag)
        self.now = 0.0

    def attach(self, state):
        with open(os.path.join(self.diag, 'sensor_attach'), 'w') as f:
            f.write(state + '\n')

    def run_probe(self, steps, wait=15):
        """steps: (sensor, sensor_attach) per GET_INFO read; the last repeats."""
        reads = []

        def ioctl(fd, request, buffer, mutate):
            i = min(len(reads), len(steps) - 1)
            sensor, state = steps[i]
            if state is not None:
                self.attach(state)
            reads.append(i)
            struct.pack_into('=II', buffer, 0, 5, sensor)

        def sleep(s):
            self.now += s

        with patch.object(sensor_present.os, 'open', return_value=9), \
             patch.object(sensor_present.os, 'close'), \
             patch.object(sensor_present.fcntl, 'ioctl', side_effect=ioctl):
            result = sensor_present.present('/dev/test-reader', sysfs=self.tmp.name,
                                            wait=wait, clock=lambda: self.now,
                                            sleep=sleep)
        return result, len(reads)

    def test_reader_binding_during_the_check_is_present(self):
        # The skipped J613 boots: 0 while the bring-up runs, then the reader binds.
        result, n = self.run_probe([(0, 'unknown'), (0, 'unknown'), (1, 'attached')])
        self.assertTrue(result)
        self.assertEqual(n, 3)

    def test_late_attach_that_binds_is_present(self):
        result, n = self.run_probe([(0, 'unknown'), (0, 'retrying'),
                                    (0, 'retrying'), (1, 'attached')])
        self.assertTrue(result)
        self.assertEqual(n, 4)

    def test_retrying_is_not_a_verdict(self):
        # A sensorless J700 on a kernel that still retried: "retrying" for a
        # while, then "not-ready". The check must wait for that and skip.
        result, n = self.run_probe([(0, 'unknown'), (0, 'retrying'),
                                    (0, 'retrying'), (0, 'not-ready')])
        self.assertFalse(result)
        self.assertEqual(n, 4)

    def test_retrying_without_a_verdict_ends_at_the_bound(self):
        with patch('sys.stderr'):
            result, _ = self.run_probe([(0, 'retrying')], wait=2)
        self.assertFalse(result)
        self.assertGreaterEqual(self.now, 2)

    def test_driver_verdict_without_a_reader_is_final(self):
        result, n = self.run_probe([(0, 'not-ready')])
        self.assertFalse(result)
        self.assertEqual(n, 1)

    def test_bringup_that_never_finishes_ends_at_the_bound(self):
        with patch('sys.stderr'):
            result, n = self.run_probe([(0, 'unknown')], wait=2)
        self.assertFalse(result)
        self.assertGreaterEqual(self.now, 2)
        self.assertLess(n, 40)

    def busy_probe(self, opens, states, wait=15):
        """opens: per pass, True for EBUSY or a sensor value; states: sensor_attach per pass."""
        passes = []

        def fake_open(path, flags):
            i = min(len(passes), len(opens) - 1)
            passes.append(i)
            state = states[min(i, len(states) - 1)]
            if state is not None:
                self.attach(state)
            if opens[i] is True:
                raise OSError(errno.EBUSY, 'Device or resource busy')
            self.sensor = opens[i]
            return 9

        def ioctl(fd, request, buffer, mutate):
            struct.pack_into('=II', buffer, 0, 5, self.sensor)

        def sleep(s):
            self.now += s

        with patch.object(sensor_present.os, 'open', side_effect=fake_open), \
             patch.object(sensor_present.os, 'close') as close, \
             patch.object(sensor_present.fcntl, 'ioctl', side_effect=ioctl):
            result = sensor_present.present('/dev/test-reader', sysfs=self.tmp.name,
                                            wait=wait, clock=lambda: self.now,
                                            sleep=sleep)
        return result, len(passes), close.call_count

    def test_busy_node_at_boot_waits_for_the_reader(self):
        # The skipped J613 boots: EBUSY while Touch ID's restore holds the node.
        result, n, closes = self.busy_probe([True, True, 1], ['unknown'])
        self.assertTrue(result)
        self.assertEqual(n, 3)
        self.assertEqual(closes, 1)

    def test_busy_node_with_an_attached_reader_is_present(self):
        result, n, _ = self.busy_probe([True], ['attached'])
        self.assertTrue(result)
        self.assertEqual(n, 1)

    def test_busy_node_without_a_reader_is_absent(self):
        result, _, _ = self.busy_probe([True], ['not-ready'])
        self.assertFalse(result)

    def test_busy_node_on_a_kernel_without_the_attribute_ends_at_the_bound(self):
        with patch('sys.stderr'):
            result, n, _ = self.busy_probe([True], [None], wait=2)
        self.assertFalse(result)
        self.assertGreater(n, 1)
        self.assertGreaterEqual(self.now, 2)

    def test_node_is_not_held_while_waiting(self):
        _, n, closes = self.busy_probe([0, 0, 1], ['unknown'])
        self.assertEqual(closes, n)

    def test_kernel_without_the_attribute_reads_once(self):
        result, n = self.run_probe([(0, None)])
        self.assertFalse(result)
        self.assertEqual(n, 1)

    def test_bound_reader_needs_no_attribute(self):
        result, n = self.run_probe([(1, None)])
        self.assertTrue(result)
        self.assertEqual(n, 1)


if __name__ == '__main__':
    unittest.main()
