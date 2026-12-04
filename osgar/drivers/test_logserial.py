import unittest
from datetime import timedelta
from threading import Event
from unittest.mock import patch, MagicMock

from osgar.drivers.logserial import LogSerial
from osgar.bus import Bus
from osgar.lib.serialize import serialize


class LogSerialTest(unittest.TestCase):

    @patch('osgar.drivers.logserial.serial.Serial')
    def test_fresh_reads_after_initial_command(self, serial_port):
        logger = MagicMock()
        logger.register.side_effect = [1, 2]
        clock = timedelta()
        logger.write.side_effect = lambda stream_id, data: clock
        bus = Bus(logger)
        device = LogSerial({'port': 'COM13:', 'speed': 4800}, bus.handle('serial'))
        sender = bus.handle('lidar')
        sender.register('raw')
        bus.connect('lidar.raw', 'serial.raw')
        sender.publish('raw', b'start scan')

        command_written = Event()
        serial_port.return_value.write.side_effect = lambda data: command_written.set()

        def reads():
            nonlocal clock
            for second in range(1, 5):
                clock = timedelta(seconds=second)
                yield bytes([second])
            device.request_stop()
            yield b''

        serial_port.return_value.read.side_effect = reads()
        device.output_thread.start()
        try:
            self.assertTrue(command_written.wait(1))
            device.run_input()
        finally:
            device.request_stop()
            device.output_thread.join(1)

        self.assertFalse(device.output_thread.is_alive())
        serial_port.return_value.write.assert_called_once_with(b'start scan')
        self.assertEqual([call.args for call in logger.write.call_args_list],
                         [(2, serialize(b'start scan'))] +
                         [(1, serialize(bytes([second]))) for second in range(1, 5)])
        self.assertEqual(list(bus.delays()), [])

    def test_twoway_communication(self):
        with patch('osgar.drivers.logserial.serial.Serial') as mock:
            instance = mock.return_value

            logger = MagicMock()
            bus = Bus(logger)
            config = {'port':'COM13:', 'speed':4800}
            device = LogSerial(config=config, bus=bus.handle('serial'))
            tester = bus.handle('tester')
            tester.register('raw')
            bus.connect('tester.raw', 'serial.raw')
            tester.publish('raw', b'bin data')
            device.start()
            device.request_stop()
            device.join()
            instance.write.assert_called_once_with(b'bin data')

    def test_timeout_config(self):
        with patch('osgar.drivers.logserial.serial.Serial', autospec=True) as mock:
            instance = mock.return_value
            bus = MagicMock()
            config = {'port':'COM13:', 'speed':4800, 'timeout':2.0}
            device = LogSerial(config=config, bus=bus)
            mock.assert_called_once_with('COM13:', 4800)
            self.assertAlmostEqual(instance.timeout, 2.0)

    def test_config_reset(self):
        with patch('osgar.drivers.logserial.serial.Serial', autospec=True) as mock:
            instance = mock.return_value
            bus = MagicMock()
            config = {'port':'COM10:', 'speed':9600, 'rtscts':True, 'reset':True}
            device = LogSerial(config=config, bus=bus)
            mock.assert_called_once_with('COM10:', 9600, rtscts=True)
            instance.setRTS.assert_called_once_with()
            instance.setDTR.assert_called_once_with(0)

# vim: expandtab sw=4 ts=4
