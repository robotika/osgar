"""
  Recorder for given nodes configuration
"""

import argparse
import sys
import os
import signal
import threading
import logging
import time
from datetime import datetime, timezone
from graphlib import CycleError, TopologicalSorter

from osgar.logger import LogWriter
from osgar.lib.config import config_load, get_class_by_name
from osgar.bus import Bus

g_logger = logging.getLogger(__name__)

SHUTDOWN_TIMEOUT = 5.0


class Recorder:
    def __init__(self, config, logger):
        self.stop_requested = threading.Event()
        self.sigint_received = False
        self.modules = {}
        self.app_waiter = None
        self.state = 'RUNNING'
        self.shutdown_reason = 'requested'
        self.shutdown_after = {}
        for name, module_config in config['modules'].items():
            if name == '_system':
                raise ValueError('_system is reserved for lifecycle messages')
            if 'shutdown_group' in module_config:
                raise ValueError(f'{name}: replace shutdown_group with shutdown_after')
            dependencies = module_config.get('shutdown_after', [])
            if not isinstance(dependencies, list) or any(not isinstance(dep, str) for dep in dependencies):
                raise ValueError(f'{name}.shutdown_after must be a list of module names')
            for dependency in dependencies:
                if dependency not in config['modules']:
                    raise ValueError(f'{name}.shutdown_after references unknown module {dependency!r}')
            self.shutdown_after[name] = tuple(dependencies)
        try:
            TopologicalSorter(self.shutdown_after).prepare()
        except CycleError as error:
            raise ValueError('shutdown_after cycle: ' + ' -> '.join(error.args[1])) from error

        self.bus = Bus(logger)
        env = config.get('env')
        for module_name, module_config in config['modules'].items():
            klass = get_class_by_name(module_config['driver'])
            module_config_init = module_config.get('init', {})
            if env is not None:
                assert 'env' not in module_config_init, module_config_init
                module_config_init['env'] = env.copy()
            bus_handle = self.bus.handle(module_name)
            if 'out' in module_config:
                bus_handle.config_out = module_config['out']
            self.modules[module_name] = klass(module_config_init, bus=bus_handle)

        self.shutdown_callbacks = {
            name for name, module in self.modules.items()
            if callable(getattr(module, 'on_shutdown', None))
        }
        for sender, receiver in config['links']:
            name, channel = receiver.split('.')
            if channel == 'shutdown' and name in self.shutdown_callbacks:
                raise ValueError('shutdown is a reserved system input')
            self.bus.connect(sender, receiver, self.modules)

        for name in self.modules:
            if name in self.shutdown_callbacks:
                self.bus.enable_shutdown(name)

        signal.signal(signal.SIGINT, self.request_stop)
        g_logger.info("SIGINT handler installed")

    def __enter__(self):
        for module in self.modules.values():
            module.start()
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        if exc_type is not None:
            self.shutdown_reason = 'exception'
        self.request_stop()
        self._stop_modules()
        for name, max_delay, timestamp in self.bus.delays():
            g_logger.error(f"{name:>12}: maximum delay of {max_delay} at {timestamp}")
        for t in threading.enumerate():
            if t != threading.current_thread():
                g_logger.error(f'thread {repr(t.name)} still running!')
                g_logger.error(f'    class: {t.__class__.__module__}.{t.__class__.__name__}')
                g_logger.error(f'    target: {getattr(t, "_target", None)}')
        self.bus.close()  # seal handles before closing the log, including after a timeout
        self.bus.logger.close()  # save not flushed data
        self.state = 'CLOSED'
        if self.sigint_received:
            g_logger.info("committing suicide by SIGINT")
            signal.signal(signal.SIGINT, signal.SIG_DFL)
            os.kill(os.getpid(), signal.SIGINT)

    def request_stop(self, signum=None, frame=None): # pylint: disable=unused-argument
        """Wake the recorder; teardown runs outside the signal handler."""
        if signum == signal.SIGINT:
            self.sigint_received = True
            self.shutdown_reason = 'sigint'
        self.stop_requested.set()
        self.bus.stop_requested.set()

    def _stop_modules(self):
        self.state = 'STOPPING'
        g_logger.info('Shutdown phase: %s', self.state)
        finished = {name: threading.Event() for name in self.modules}

        def stop_after_dependencies(name, module):
            try:
                for dependency in self.shutdown_after.get(name, ()):
                    finished[dependency].wait()
                self._stop_module(name, module)
            finally:
                finished[name].set()

        workers = [
            threading.Thread(target=stop_after_dependencies, args=(name, module),
                             name=f'shutdown-{name}', daemon=True)
            for name, module in self.modules.items()
        ]
        for worker in workers:
            worker.start()
        for worker in workers:
            worker.join()

    def _stop_module(self, name, module):
        deadline = time.monotonic() + SHUTDOWN_TIMEOUT
        error = None

        def stop_and_join():
            nonlocal error
            try:
                if name in self.shutdown_callbacks:
                    remaining = max(0, deadline - time.monotonic())
                    log_deadline = (datetime.now(timezone.utc) - self.bus.logger.start_time).total_seconds() + remaining
                    self.bus.send_shutdown(name, {'reason': self.shutdown_reason,
                                                  'timeout': remaining, 'deadline': log_deadline})
                else:
                    module.request_stop()
                module.join()
                run_error = getattr(module, '_run_error', None)
                if isinstance(run_error, Exception):
                    raise run_error
                if name == 'app' and self.app_waiter is not None:
                    self.app_waiter.join()
            except Exception as exc:
                error = exc

        worker = threading.Thread(target=stop_and_join, name=f'stop-{name}', daemon=True)
        worker.start()
        worker.join(max(0, deadline - time.monotonic()))
        if worker.is_alive():
            g_logger.error('Shutdown timeout in %s: %s', self.state, name)
        elif error is not None:
            g_logger.error('Shutdown failed in %s: %s: %s', self.state, name, error)
        else:
            return

        self.bus.handle(name).shutdown()
        force = getattr(module, '_force_stop', None)
        if callable(force):
            def force_and_join():
                try:
                    force()
                    module.join()
                except Exception:
                    g_logger.exception('Forced shutdown failed: %s', name)

            worker = threading.Thread(target=force_and_join, name=f'force-stop-{name}', daemon=True)
            worker.start()
            worker.join(1.0)
            if worker.is_alive():
                g_logger.error('Forced shutdown timeout: %s', name)


def record(config, log_prefix, log_filename=None, duration_sec=None):
    with LogWriter(prefix=log_prefix, filename=log_filename, note=str(sys.argv)) as log:
        # fill system variables
        if 'env' in config['robot']:
            for k in list(config['robot']['env'].keys()):
                config['robot']['env'][k] = os.getenv(k)
        log.write(0, bytes(str(config), 'ascii'))
        g_logger.info(log.filename)
        with Recorder(config=config['robot'], logger=log) as recorder:
            if 'app' in recorder.modules:
                app = recorder.modules['app']
                def wait_for_app():
                    app.join()
                    recorder.bus.stop_requested.set()
                app_waiter = threading.Thread(target=wait_for_app, name='app-waiter', daemon=True)
                recorder.app_waiter = app_waiter
                app_waiter.start()
            if not recorder.bus.stop_requested.wait(duration_sec):
                recorder.shutdown_reason = 'duration'


def main(record=record):
    import logging
    logging.basicConfig(
        level=logging.DEBUG,
        format='%(asctime)s %(name)-16s %(levelname)-8s %(message)s',
    )
    parser = argparse.ArgumentParser(description='Record run on real HW with given configuration')
    parser.add_argument('config', nargs='+', help='configuration file')
    parser.add_argument('--note', help='add description')
    parser.add_argument('--duration', help='seconds before graceful shutdown begins, default infinite', type=float)
    parser.add_argument('--log', help='force record log filename')
    parser.add_argument('--application', help='import string to application', default=None)
    parser.add_argument('--params', nargs='+',
                        help='optional list of configuration parameters like app.max_speed=0.1 app.dist=-2.0. '
                             'For string parameters use double quotes e.g.: app.logfile=\'"name.log"\'')
    parser.add_argument('--without', nargs='+',
                        help='list of modules which should not be loaded/initialized/started')
    args = parser.parse_args()


    prefix = os.path.basename(args.config[0]).split('.')[0] + '-'
    cfg = config_load(*args.config, application=args.application, params=args.params, without=args.without)
    record(cfg, log_prefix=prefix, duration_sec=args.duration, log_filename=args.log)


if __name__ == "__main__":
    main()

# vim: expandtab sw=4 ts=4
