"""Remove streams from a logfile while preserving complete bundles."""
from osgar.bundle import metadata
from osgar.bundle_replay import read_header
from osgar.logger import LogReader, LogWriter, lookup_stream_names


def strip_logfile(logfile, only_stream, outfile):
    if outfile is None:
        outfile = logfile[:-4] + '-strip' + logfile[-4:]
    print('Out:', outfile)
    dropped = set()
    if only_stream is not None:
        keep = {only_stream} if isinstance(only_stream, int) else set(only_stream)
        keep.add(0)
        ids = {name: i for i, name in enumerate(lookup_stream_names(logfile), 1)}
        with LogReader(logfile) as reader:
            manifests = read_header(reader)
        for name, manifest in manifests.items():
            marker = ids.get(name, 0)  # Experimental logs used Stream 0.
            if marker not in keep or any(ids[field] not in keep for field in manifest.fields):
                dropped.add(name)
                if marker:
                    keep.discard(marker)
        only_stream = keep

    with LogReader(logfile, only_stream_id=only_stream) as log:
        with LogWriter(filename=outfile, start_time=log.start_time) as out:
            for timestamp, stream_id, data in log:
                # Keep the names table intact so retained stream IDs never change.
                if dropped and stream_id == 0:
                    info = metadata(data)
                    if info.get('bundle') in dropped:
                        continue
                    if dropped.intersection(info.get('bundles', ())):
                        info['bundles'] = {k: v for k, v in info['bundles'].items() if k not in dropped}
                        if not info['bundles']:
                            continue
                        data = repr(info).encode('ascii')
                out.write(stream_id=stream_id, data=data, dt=timestamp)


def main():
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('logfile', help='input log file')
    selection = parser.add_mutually_exclusive_group()
    selection.add_argument('--keep', help='stream IDs or names to keep, including members of selected bundles', nargs='+')
    selection.add_argument('--remove', help='stream IDs or names to remove', nargs='+')
    parser.add_argument('--out', '-o', help='output logfile')
    args = parser.parse_args()

    only_stream = None
    if args.keep or args.remove:
        ids = {name: i for i, name in enumerate(lookup_stream_names(args.logfile), 1)}
        selected = {int(s) if s.isdecimal() else ids[s] for s in args.keep or args.remove}
        if args.keep:
            with LogReader(args.logfile) as reader:
                manifests = read_header(reader)
            for name, manifest in manifests.items():
                if ids.get(name) in selected:
                    selected.update(ids[field] for field in manifest.fields)
            only_stream = selected
        else:
            only_stream = set(ids.values()) - selected

    strip_logfile(args.logfile, only_stream, args.out)


if __name__ == "__main__":
    main()

# vim: expandtab sw=4 ts=4
