"""Record Linux joystick events from /dev/input/js*."""

import errno
import logging
import os
from pathlib import Path
from select import select
from struct import Struct

from osgar.node import Node


JS_EVENT = Struct('=IhBB')
JS_EVENT_INIT = 0x80
EVENT_CHANNELS = {0x01: 'button', 0x02: 'axis'}
logger = logging.getLogger(__name__)


def joystick_device(vendor, product):
    """Resolve USB IDs to a Linux joystick device."""
    devices = []
    for path in Path('/sys/class/input').glob('js[0-9]*'):
        ids = path / 'device' / 'id'
        try:
            device_vendor = (ids / 'vendor').read_text().strip()
            device_product = (ids / 'product').read_text().strip()
        except FileNotFoundError:
            continue
        if (device_vendor, device_product) == (vendor, product):
            devices.append(path.name)
    if not devices:
        raise FileNotFoundError(f'No Linux joystick found for USB ID {vendor}:{product}')
    if len(devices) > 1:
        raise ValueError(f'Multiple joysticks match USB ID {vendor}:{product}; configure a device path')
    return f'/dev/input/{devices[0]}'


class Joystick(Node):
    """Publish [index, value, initial] on the axis and button channels."""

    def __init__(self, config, bus):
        super().__init__(config, bus)
        self.bus.register('axis', 'button')
        self.config = config
        self.fd = None

    def start(self):
        self.device = self.config.get('device')
        if self.device is None:
            self.device = joystick_device(self.config['vendor'], self.config['product'])
        self.fd = os.open(self.device, os.O_RDONLY | os.O_NONBLOCK)
        try:
            super().start()
        except BaseException:
            os.close(self.fd)
            raise

    def run(self):
        try:
            while self.is_bus_alive():
                readable, _, _ = select([self.fd], [], [], 0.1)
                if not readable:
                    continue
                try:
                    data = os.read(self.fd, 64 * JS_EVENT.size)
                except BlockingIOError:
                    continue
                except OSError as error:
                    if error.errno != errno.ENODEV:
                        raise
                    data = b''
                if not data:
                    logger.warning('Joystick disconnected: %s', self.device)
                    return
                for _, value, event_type, index in JS_EVENT.iter_unpack(data):
                    channel = EVENT_CHANNELS.get(event_type & ~JS_EVENT_INIT)
                    if channel is not None:
                        self.publish(channel, [index, value, bool(event_type & JS_EVENT_INIT)])
        finally:
            os.close(self.fd)
