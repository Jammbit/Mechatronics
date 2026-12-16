"""Run with python3 -B sim/pi_sensors_test.py, without any I²C devices."""
from pathlib import Path
from unittest import TestCase, main
from unittest.mock import Mock, patch
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'car' / 'monitor'))
import pi


class PiSensors(TestCase):
    def test_encoder(self):
        encoder = pi.AS5600()
        bus = Mock()
        bus.open.return_value = 7
        control = Mock()
        with patch.object(pi, 'os', bus), patch.dict(sys.modules, fcntl=control):
            def read(now, angle, status=0x20):
                bus.read.return_value = bytes([status, angle >> 8, angle & 255])
                return encoder.sample(now)

            self.assertEqual(read(0, 4092), 0)
            control.ioctl.assert_called_once_with(7, 0x0703, 0x36)
            bus.write.assert_called_once_with(7, bytes([0x0b]))
            bus.read.assert_called_once_with(7, 3)
            self.assertEqual(read(.01, 4), 2)
            self.assertEqual(read(.02, 4092), 0)
            for i in range(1, 9):
                self.assertEqual(read(.02 + i / 100, (4092 + i * 512) % 4096), 128 * i)
            # Missing, weak and strong magnets must relinquish travel.
            for i, status in enumerate((0, 0x30, 0x28)):
                self.assertIsNone(read(1 + i, 2000, status))
                self.assertEqual(read(1.5 + i, 1000, 0x20), 1024)
            bus.read.side_effect = OSError()
            self.assertIsNone(encoder.sample(4))
            bus.close.assert_called_once_with(7)
            bus.read.side_effect = None
            self.assertIsNone(read(4.1, 8))
            self.assertEqual(read(5.1, 8), 1024)

    def test_gyro(self):
        root, channel = Mock(), Mock()
        root.glob.return_value = [channel]
        channel.parent.name = 'iio:device0'
        channel.read_text.return_value = '-50'
        values = {'in_anglvel_scale': '0.01', 'in_anglvel_z_offset': '10'}
        channel.with_name.side_effect = lambda name: Mock(
            exists=lambda: name in values, read_text=lambda: values[name])
        gyro = pi.Gyro(root)
        self.assertEqual(gyro.sample(0), -.4)
        channel.read_text.return_value = 'nan'
        self.assertIsNone(gyro.sample(.1))
        channel.read_text.return_value = '-10'
        self.assertEqual(gyro.sample(1.2), 0)
        channel.read_text.side_effect = OSError()
        self.assertIsNone(gyro.sample(2))

    def test_timeout(self):
        inputs = pi.Inputs()
        inputs.latest = time.monotonic() - 1, dict(ticks=42, gyroZ=2)
        self.assertIsNone(inputs.snapshot()['ticks'])
        self.assertIsNone(inputs.snapshot()['gyroZ'])


if __name__ == '__main__':
    main()
