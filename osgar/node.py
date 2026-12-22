"""
  Node - processing unit
"""
from threading import Thread

from osgar.bus import BusShutdownException


class Node(Thread):
    """
       Base class for processing nodes.

       Defining on_shutdown(self, data) opts the node into one queued shutdown
       message from the recorder. Custom run loops must dispatch that message
       through update() or equivalent code. Call request_stop() when cleanup
       is complete. Without the callback, the recorder calls request_stop()
       directly.
    """
    def __init__(self, config, bus):
        super().__init__()
        self.setDaemon(True)
        self.bus = bus
        self.time = None
        self._run_error = None
        self.verbose = False  # set externally via "osgar.replay --verbose ..."

    def publish(self, channel, data):
        return self.bus.publish(channel, data)

    def publish_bundle(self, name, data, *, input_derived=True):
        return self.bus.publish_bundle(name, data, input_derived=input_derived)

    def listen(self):
        return self.bus.listen()

    def sleep(self, secs):
        self.bus.sleep(secs)

    def is_bus_alive(self):
        return self.bus.is_alive()

    def update(self):
        timestamp, channel, data = self.bus.listen()
        self.time = timestamp
        handler = getattr(self, "on_" + channel, None)
        if handler is not None:
            handler(data)
        else:
            assert False, channel  # unknown
        return channel

    def run(self):
        try:
            while True:
                self.update()
        except BusShutdownException:
            pass
        except Exception as error:
            self._run_error = error
            raise

    def request_stop(self):
        self.bus.shutdown()

# vim: expandtab sw=4 ts=4
