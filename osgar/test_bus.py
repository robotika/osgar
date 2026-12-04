import unittest
import threading
import time

from ast import literal_eval
from unittest.mock import MagicMock
from datetime import timedelta

from osgar.bus import (Bus, BusShutdownException,
                       LogBusHandler, LogBusHandlerInputsOnly,
                       almost_equal)

from osgar.lib.serialize import serialize


class BusHandlerTest(unittest.TestCase):

    def test_close_rejects_late_publications(self):
        logger = MagicMock()
        bus = Bus(logger)
        handle = bus.handle('late')
        handle.register('raw')
        bus.close()
        with self.assertRaises(BusShutdownException):
            handle.publish('raw', b'late data')
        handle.report_error(message='late error')
        logger.write.assert_not_called()

    def test_shutdown_drains_queued_messages(self):
        bus = Bus(MagicMock())
        sender = bus.handle('sender')
        receiver = bus.handle('receiver')
        sender.register('raw')
        bus.connect('sender.raw', 'receiver.raw')
        sender.publish('raw', b'STOP')
        receiver.shutdown()
        self.assertEqual(receiver.listen()[2], b'STOP')
        with self.assertRaises(BusShutdownException):
            receiver.listen()

    def test_global_stop_request_keeps_handles_alive(self):
        bus = Bus(MagicMock())
        sender = bus.handle('sender')
        receiver = bus.handle('receiver')
        sender.shutdown()
        self.assertFalse(bus.stop_requested.is_set())
        receiver.request_stop()
        receiver.request_stop()  # repeated requests are harmless
        self.assertTrue(bus.stop_requested.is_set())
        self.assertTrue(receiver.is_alive())

    def test_replay_stop_request(self):
        for handler in (LogBusHandler(iter([]), {}, {}), LogBusHandlerInputsOnly(iter([]), {})):
            handler.request_stop()
            with self.assertRaises(SystemExit):
                handler.shutdown()

    def test_publish(self):
        logger = MagicMock()
        bus = Bus(logger)
        handle = bus.handle('test')
        with self.assertRaises(KeyError):
            handle.publish('raw', b'some binary data')

        logger = MagicMock()
        logger.register = MagicMock(return_value=1)
        bus = Bus(logger)
        handle = bus.handle('test')
        handle.register('raw')
        handle.publish('raw', b'some binary data 2nd try')
        logger.write.assert_called_once_with(1, b'\xc4\x18some binary data 2nd try')

    def test_publish_serialization(self):
        logger = MagicMock()
        logger.register = MagicMock(return_value=1)
        bus = Bus(logger)
        handle = bus.handle('test')
        handle.register('position')
        handle.publish('position', (-123, 456))
        logger.write.assert_called_once_with(1, b'\x92\xd0\x85\xcd\x01\xc8')

    def test_listen(self):
        logger = MagicMock()
        bus = Bus(logger)
        handler = bus.handle('test')
        handler.queue.put((1, 2, b"bin data"))
        self.assertEqual(handler.listen(), (1, 2, b"bin data"))

    def test_processing_delay_reports_are_bounded(self):
        logger = MagicMock()
        logger.register.side_effect = [1, 2]
        clock = timedelta()
        logger.write.side_effect = lambda stream_id, data: clock
        bus = Bus(logger)
        sender = bus.handle('sensor')
        sender.register('raw')
        processor = bus.handle('processor')
        processor.register('result')
        bus.connect('sensor.raw', 'processor.raw')

        for ms in (0, 10, 20, 30, 40):
            clock = timedelta(milliseconds=ms)
            sender.publish('raw', ms)
        for ms in (100, 200, 300, 1200, 1250):
            clock = timedelta(milliseconds=ms)
            _, _, data = processor.listen()
            processor.publish('result', data)

        warnings = [literal_eval(call.args[1].decode('ascii'))
                    for call in logger.write.call_args_list if call.args[0] == 0]
        self.assertEqual(warnings, [
            dict(name='processor', channel='result', delay=.19, count=1,
                 caller='test_processing_delay_reports_are_bounded'),
            dict(name='processor', channel='result', delay=1.17, count=2,
                 caller='test_processing_delay_reports_are_bounded'),
        ])
        self.assertEqual(list(bus.delays()), [
            ('processor', timedelta(seconds=1.21), timedelta(seconds=1.25)),
        ])

    def test_two_modules(self):
        logger = MagicMock()
        bus = Bus(logger)
        handler2 = bus.handle('2')
        handler1 = bus.handle('1')
        handler1.register('raw')
        bus.connect('1.raw', '2.42')

        logger.write = MagicMock(return_value=123)
        handler1.publish('raw', b"Hello!")

        self.assertEqual(handler2.listen(), (123, '42', b"Hello!"))

    def test_shutdown(self):
        logger = MagicMock()
        bus = Bus(logger)
        handler = bus.handle('test')
        handler.shutdown()
        with self.assertRaises(BusShutdownException):
            handler.listen()

    def test_named_publish(self):
        logger = MagicMock()
        logger.register = MagicMock(return_value=1)
        bus = Bus(logger)
        handle = bus.handle('gps_serial')
        handle.register('raw')
        handle.publish('raw', b'bin data')
        logger.write.assert_called_once_with(1, b'\xc4\x08bin data')

    def test_alive(self):
        logger = MagicMock()
        bus = Bus(logger)
        handle = bus.handle('test')
        self.assertTrue(handle.is_alive())
        handle.shutdown()
        self.assertFalse(handle.is_alive())

    def test_log_bus_handler(self):
        log_data = [
            (timedelta(microseconds=10), 1, serialize(b'(1,2)')),
            (timedelta(microseconds=11), 1, serialize(b'(3,4,5)')),
            (timedelta(microseconds=30), 2, serialize([8, 9])),
        ]
        log = iter(log_data)
        inputs = {1:'raw'}
        outputs = {2:'can'}
        bus = LogBusHandler(log, inputs, outputs)
        bus.listen()
        with self.assertRaises(AssertionError) as e:
            bus.publish('can', b'parsed data')
        self.assertEqual(e.exception.args[0], (b'parsed data', [8, 9], timedelta(0, 0, 30)))

    def test_replay_independent_publication_preserves_input_order(self):
        command = (timedelta(milliseconds=1950), 1, serialize(b'start scan'))
        reading = (timedelta(seconds=2), 2, serialize(b'fresh bytes'))
        bus = LogBusHandler(iter([command, reading]), {1: 'command'}, {2: 'raw'})

        self.assertEqual(bus.publish('raw', b'fresh bytes', input_derived=False), reading[0])
        self.assertEqual(bus.listen(), (command[0], 'command', b'start scan'))

    def test_wrong_publish_channel(self):
        log_data = [
            (timedelta(microseconds=10), 1, serialize(b'(1,2)')),
            (timedelta(microseconds=30), 2, serialize(b'[8,9]')),
            (timedelta(microseconds=35), 3, serialize(b'[8,9]')),
        ]
        log = iter(log_data)
        inputs = {1:'raw'}
        outputs = {2:'can', 3:'can2'}
        bus = LogBusHandler(log, inputs, outputs)
        bus.listen()
        with self.assertRaises(AssertionError) as e:
            bus.publish('can2', [8, 9])
        self.assertEqual(e.exception.args[0], ('can2', 'can', timedelta(0, 0, 30)))

        with self.assertRaises(AssertionError) as e:
            bus.publish('can3', [1, 2])
        self.assertEqual(e.exception.args[0], ('can3', ('can', 'can2')))

    def test_log_bus_handler_inputs_onlye(self):
        log_data = [
            (timedelta(microseconds=10), 1, serialize([1, 2])),
            (timedelta(microseconds=11), 1, serialize([3, 4, 5])),
            (timedelta(microseconds=30), 2, serialize([8, 9])),
        ]
        log = iter(log_data)
        inputs = {1:'raw'}
        bus = LogBusHandlerInputsOnly(log, inputs)
        self.assertEqual(bus.listen(), (timedelta(microseconds=10), 'raw', [1, 2]))
        bus.publish('new_channel', b'some data')
        self.assertEqual(bus.listen(), (timedelta(microseconds=11), 'raw', [3, 4, 5]))
        with self.assertRaises(SystemExit):
            bus.shutdown()

    def test_report_error(self):
        log = MagicMock()
        bus = Bus(log)
        handle = bus.handle('test')
        handle.report_error(error=KeyError(123))
        expected = bytes(str(dict(name='test', error=KeyError(123))), 'ascii')
        log.write.assert_called_once_with(0, expected)

    def test_publish_time(self):
        logger = MagicMock()
        logger.register = MagicMock(return_value=1)
        logger.write = MagicMock(return_value=timedelta(123))
        bus = Bus(logger)
        handle = bus.handle('test')
        handle.register('stdout')
        self.assertEqual(handle.publish('stdout', 'hello world!'), timedelta(123))

    def test_bus_sleep(self):
        logger = MagicMock()
        bus = Bus(logger)
        handle = bus.handle('test')
        handle.sleep(0.1)

        bus = LogBusHandler(logger, inputs={}, outputs={})
        bus.sleep(0.1)

        bus = LogBusHandlerInputsOnly(logger, inputs={})
        bus.sleep(0.1)

    def test_almost_equal(self):
        self.assertTrue(almost_equal(-0.27335569599868276, -0.2733556959986828))
        self.assertFalse(almost_equal(-0.27, 0.42))
        self.assertTrue(almost_equal(
            [[-0.27335569599868276, 2.625292235055242, -0.14962045778119396], [0.7263869464850868, 0.0064504746910471825, -0.007071867505754647, 0.6873936102882865]], 
            [[-0.2733556959986828,  2.625292235055242, -0.14962045778119396], [0.7263869464850868, 0.0064504746910471825, -0.007071867505754647, 0.6873936102882865]]
            ))
        self.assertFalse(almost_equal([1.23], []))
        self.assertFalse(almost_equal([-0.27], [0.42]))

    def test_almost_equal_inf(self):
        # bug detected in Moon project
        inf = float('inf')
        self.assertTrue(almost_equal(inf, inf))
        self.assertTrue(almost_equal([inf, 0, 10], [inf, 0, 10]))
        self.assertFalse(almost_equal(-inf, inf))
        self.assertFalse(almost_equal(inf, 42))

    def test_sleep(self):
        bus = Bus(MagicMock())
        handle = bus.handle('test')
        interval = 0.5
        def sleep():
            handle.sleep(interval)
        t = threading.Thread(target=sleep, daemon=True)
        start = time.monotonic()
        t.start()
        t.join(10)
        end = time.monotonic()
        # add extra epsilon time to avoid rounding error:
        # AssertionError: 255.85899999999998 not greater than or equal to 255.859
        eps = 0.000001  # 1us
        self.assertFalse(t.is_alive())
        self.assertGreaterEqual(end-interval+eps, start)

    def test_interruptible_sleep(self):
        bus = Bus(MagicMock())
        handle = bus.handle('test')
        def sleep():
            handle.sleep(10)
        t = threading.Thread(target=sleep, daemon=True)
        t.start()
        handle.shutdown()
        t.join(0.01)
        self.assertFalse(t.is_alive())

    def test_config_overrides(self):
        logger = MagicMock()
        logger.register = MagicMock(side_effect=[10, 11, 12, 13])
        bus = Bus(logger)
        handle = bus.handle('test')
        handle.config_out = ["raw:gz", "status:null", "preserved", "depth:"]
        
        handle.register("raw", "status", "preserved:gz", "depth:gz")
        
        self.assertIn("raw", handle.stream_id)
        self.assertIn("status", handle.stream_id)
        self.assertIn("preserved", handle.stream_id)
        self.assertIn("depth", handle.stream_id)
        
        raw_idx = handle.stream_id["raw"]
        status_idx = handle.stream_id["status"]
        preserved_idx = handle.stream_id["preserved"]
        depth_idx = handle.stream_id["depth"]
        
        self.assertIn(raw_idx, handle.compressed_output)
        self.assertNotIn(raw_idx, handle.no_output)
        
        self.assertIn(status_idx, handle.no_output)
        self.assertNotIn(status_idx, handle.compressed_output)
        
        self.assertIn(preserved_idx, handle.compressed_output)
        self.assertNotIn(preserved_idx, handle.no_output)
        
        self.assertNotIn(depth_idx, handle.compressed_output)
        self.assertNotIn(depth_idx, handle.no_output)

# vim: expandtab sw=4 ts=4
