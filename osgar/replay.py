"""
  Replay driver modules from log file
"""

import argparse
import sys
import logging
import inspect
from ast import literal_eval
from datetime import timedelta

from osgar import logger
from osgar.logger import LogReader, LogWriter
from osgar.lib.config import config_load, get_class_by_name
from osgar.bus import LogBusHandler, LogBusHandlerInputsOnly, LogBusHandlerInputsReaderOutputsWriter

g_logger = logging.getLogger(__name__)


def replay(args, application=None):
    with LogReader(args.logfile, only_stream_id=0) as log:
        print("original args:", next(log)[-1])  # old arguments
        config_str = next(log)[-1]
        config = literal_eval(config_str.decode('ascii'))
    if args.config is not None:
        config = config_load(*args.config, application=application)

    if getattr(args, 'params', None) is not None:
        for param in args.params:
            assert '=' in param, param
            key_path, str_value = param.split('=')
            key = key_path.split('.')
            assert len(key) == 2, key
            config['robot']['modules'][key[0]].setdefault('init', {})[key[1]] = literal_eval(str_value)

    names = logger.lookup_stream_names(args.logfile)
    if args.debug:
        print("streams:")
        for i, name in enumerate(names):
            print(f" {i+1:2d} {name}")
    
    module = args.module
    assert module in config['robot']['modules'], (module, list(config['robot']['modules'].keys()))
    module_config = config['robot']['modules'][module]

    inputs = {}
    for edge_from, edge_to in config['robot']['links']:
        if edge_to.split('.')[0] == module:
            if edge_from not in names:
                g_logger.warning('Missing name: %s' % edge_from)
                names.append(edge_from)
            # Older logs embed destination names from synchronous callback links.
            inputs[1 + names.index(edge_from)] = edge_to.split('.')[1].removeprefix('slot_')

    outputs = {i + 1: out.split('.')[1] for i, out in enumerate(names) if out.startswith(f"{module}.")}
    lifecycle_stream = '_system.shutdown_' + module
    if lifecycle_stream in names:
        inputs[1 + names.index(lifecycle_stream)] = 'shutdown'
    if args.debug:
        print("inputs:")
        for i, name in sorted(inputs.items()):
            print(f" {i:2d} {name}")
        print("outputs:")
        for i, name in sorted(outputs.items()):
            print(f" {i:2d} {name}")

    if args.ignore is not None:
        for name in args.ignore:
            assert name in outputs.values(), (name, outputs)

    duration = args.duration
    if args.force:
        reader = LogReader(args.logfile, only_stream_id=inputs.keys(), clip_end_time_sec=duration)
        if args.output is None:
            bus = LogBusHandlerInputsOnly(reader, inputs=inputs)
        else:
            writer = LogWriter(filename=args.output, note=str(sys.argv), dt=timedelta(0))  # new command line
            writer.write(0, bytes(str(config), 'ascii'), dt=timedelta(0))  # original config
            bus = LogBusHandlerInputsReaderOutputsWriter(reader, inputs=inputs, writer=writer,
                                                         outputs=outputs, module_name=module)
    else:
        streams = list(inputs.keys()) + list(outputs.keys())
        reader = LogReader(args.logfile, only_stream_id=streams, clip_end_time_sec=duration)
        bus = LogBusHandler(reader, inputs, outputs, ignore_streams=args.ignore)

    driver_name = module_config['driver']
    module_class = get_class_by_name(driver_name)
    module_config_init = module_config.get('init', {})
    env = config['robot'].get('env')
    if env is not None:
        module_config_init['env'] = env
    module_instance = module_class(module_config_init, bus=bus)
    return module_instance


def main():
    import signal
    logging.basicConfig(
        level=logging.DEBUG,
        format='%(name)-12s %(levelname)-8s %(message)s',
        #datefmt='%Y-%m-%d %H:%M',
    )
    logging.getLogger("matplotlib").setLevel(logging.INFO)
    parser = argparse.ArgumentParser(description='Replay module from log')
    parser.add_argument('logfile', help='recorded log file')
    parser.add_argument('--force', '-F', dest='force', action='store_true', help='force replay even for failing output asserts')
    parser.add_argument('--config', nargs='+', help='force alternative configuration file')
    parser.add_argument('--params', nargs='+',
                        help='optional list of configuration parameters like app.max_speed=0.1 app.dist=-2.0. '
                             'For string parameters use double quotes e.g.: app.logfile=\'"name.log"\'')
    parser.add_argument('--module', help='module name for analysis')  # TODO default "all"
    parser.add_argument('--verbose', '-v', help="verbose mode", action='store_true')
    parser.add_argument('--draw', help="draw debug results", nargs='?', const=True)
    parser.add_argument('--debug', help="print debug info about I/O streams", action='store_true')
    parser.add_argument('--duration', help="limit replay to given time", type=float)
    parser.add_argument('--output', help="optional output for force replay")
    parser.add_argument('--ignore', nargs='+', help="do not assert particular stream(s) output")
    args = parser.parse_args()

    if args.module is None:
        modules = set()
        for s in logger.lookup_stream_names(args.logfile):
            modules.add(s.split('.')[0])
        print("Modules available for replay with `--module`:")
        for m in modules:
            print(" ", m)
        return

    module_instance = replay(args)
    module_instance.verbose = args.verbose

    if args.draw == 'help':
        draw_func = getattr(module_instance, 'draw', None)
        if draw_func:
            doc = inspect.getdoc(draw_func)
            if doc:
                print(doc)
            else:
                print(f"No help available for {args.module}.draw()")
        else:
            g_logger.warning(f"Module {args.module} does not have a draw() method.")
        return

    signal.signal(signal.SIGINT, lambda signum, frame: module_instance.request_stop())
    module_instance.start()
    # now wait until the module is alive
    while module_instance.is_alive():
        module_instance.join(0.2)

    # The worker already reported its traceback, but join() does not propagate failures.
    if getattr(module_instance, '_run_error', None) is not None:
        raise SystemExit(1)

    if not args.force:
        print("maximum delay:", module_instance.bus.max_delay)

    if args.draw:
        draw_func = getattr(module_instance, 'draw', None)
        if draw_func:
            if args.draw is True:
                draw_func()
            else:
                try:
                    draw_func(args.draw)
                except TypeError:
                    # Fallback for modules that don't support arguments yet
                    g_logger.warning(f"Module {args.module} does not support draw arguments.")
                    draw_func()
        else:
            g_logger.warning(f"Module {args.module} does not have a draw() method.")


if __name__ == "__main__":
    main()

# vim: expandtab sw=4 ts=4
