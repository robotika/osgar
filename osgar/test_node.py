import unittest
from unittest.mock import MagicMock
from datetime import timedelta

from osgar.bus import Bus, BusShutdownException
from osgar.node import Node


class NodeTest(unittest.TestCase):

    def test_shutdown_message_closes_node(self):
        bus = Bus(MagicMock(write=MagicMock(return_value=timedelta())))
        class Controller(Node):
            def on_shutdown(self, data):
                self.request_stop()

        node = Controller({}, bus.handle('controller'))
        bus.enable_shutdown('controller')
        bus.send_shutdown('controller', {'reason': 'requested'})
        self.assertEqual(node.update(), 'shutdown')
        self.assertFalse(node.bus.is_alive())
        with self.assertRaises(BusShutdownException):
            node.update()

    def test_usage(self):
        empty_config = {}
        bus = Bus(logger=MagicMock())
        node = Node(config=empty_config, bus=bus.handle('mynode'))
        node.start()
        node.request_stop()
        node.join()

    def test_update(self):
        empty_config = {}
        bus = Bus(logger=MagicMock())
        node = Node(config=empty_config, bus=bus.handle('mynode'))
        tester = bus.handle('tester')
        tester.register('vel')
        bus.connect('tester.vel', 'mynode.vel')
        dt = tester.publish('vel', 3)
        with self.assertRaises(AssertionError):
            node.update()

    def test_update2(self):
        class VelNode(Node):
            def on_vel(self, data):
                self.vel = data
        empty_config = {}
        bus = Bus(logger=MagicMock())
        node = VelNode(config=empty_config, bus=bus.handle('mynode'))
        tester = bus.handle('tester')
        tester.register('vel')
        bus.connect('tester.vel', 'mynode.vel')
        dt = tester.publish('vel', 3)
        node.update()
        self.assertEqual(node.time, dt)
        self.assertEqual(node.vel, 3)

        node2 = Node(config=empty_config, bus=bus.handle('mynode2'))
        self.assertNotIn('vel', dir(node2))

# vim: expandtab sw=4 ts=4
