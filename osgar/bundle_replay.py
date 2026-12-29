"""Decode marked publications for offline readers and module replay."""

import logging
from typing import NamedTuple

from osgar.bundle import BUNDLE_MARKER, endpoint, metadata, projection
from osgar.lib.serialize import deserialize

logger = logging.getLogger(__name__)


class Manifest(NamedTuple):
    fields: tuple
    suppressed: frozenset


def read_header(reader):
    bundles = {}
    for _, stream_id, raw in reader:
        if stream_id != 0:
            break
        info = metadata(raw)
        for name, fields in info.get('bundles', {}).items():
            bundles[name] = Manifest(tuple(fields), frozenset(info.get('null', ())))
    return bundles


class BundleDecoder:
    """Route ordinary streams and selected bundle fields to caller-supplied keys."""

    def __init__(self, names, manifests):
        self.ids = ids = {name: i for i, name in enumerate(names, 1)}
        self.markers = {ids[name]: name for name in manifests if name in ids}
        self.manifests = manifests
        self.member_ids = {name: tuple(ids[field] for field in manifest.fields)
                           for name, manifest in manifests.items()}
        self.members = {name: tuple(field.split('.', 1)[1] for field in manifest.fields)
                        for name, manifest in manifests.items()}
        self.direct = {}
        self.projected = {}
        self.outputs = {}
        self.strict = False

    def select(self, key, source, selected=None, fields=None):
        if source in self.members:
            indexes, fields = projection(self.members[source], selected, fields)
            self.projected.setdefault(source, []).append((key, indexes, fields))
        elif selected is not None or fields is not None:
            raise ValueError(f'No recorded bundle for link from {source}')
        elif source in self.ids:
            self.direct.setdefault(self.ids[source], []).append(key)
        else:
            raise ValueError(f'Missing stream or bundle: {source}')

    def events(self, reader, duration=None):
        # Direct and projected links can share members. Decode each required value once.
        required_by_bundle = {}
        for name, members in self.member_ids.items():
            required = {i for i, member in enumerate(members) if member in self.direct}
            for _, indexes, _ in self.projected.get(name, ()):
                required.update(indexes)
            if self.strict and name in self.outputs:
                required.update(range(len(members)))
            required_by_bundle[name] = required

        reader = iter(reader)
        for dt, stream_id, raw in reader:
            if duration is not None and dt.total_seconds() > duration:
                break
            if stream_id in self.markers:
                name = self.markers[stream_id]
                if raw != BUNDLE_MARKER:
                    raise ValueError(f'Invalid bundle marker {name} at {dt}')
                suppressed = self.manifests[name].suppressed
            elif stream_id == 0:
                # Deprecated experimental format with per-publication Stream 0 markers.
                marker = metadata(raw)
                name = marker.get('bundle')
                if name is None:
                    continue
                suppressed = set(marker.get('null', ()))
            else:
                if self.strict and stream_id in self.outputs:
                    yield dt, stream_id, deserialize(raw)
                for key in self.direct.get(stream_id, ()):
                    yield dt, key, deserialize(raw)
                continue
            members = self.member_ids[name]
            own_output = self.strict and name in self.outputs
            packets = []
            for member in members:
                packet = next(reader, None)
                if packet is None:
                    if own_output:
                        raise ValueError(f'Truncated output bundle {name} at {dt}')
                    logger.warning('Truncated bundle %s at %s', name, dt)
                    return
                if packet[:2] != (dt, member):
                    raise ValueError(f'Invalid bundle {name} at {dt}: expected stream {member}')
                packets.append(packet[2])
            required = required_by_bundle[name]
            if not required:
                continue
            values = [deserialize(packet) if i in required else None for i, packet in enumerate(packets)]
            if own_output:
                yield dt, name, {m: v for m, v in zip(self.members[name], values) if m not in suppressed}
            for member, value in zip(members, values):
                for key in self.direct.get(member, ()):
                    yield dt, key, value
            for key, indexes, fields in self.projected.get(name, ()):
                if any(self.members[name][i] in suppressed for i in indexes):
                    raise ValueError(f'Cannot replay {name} with a selected :null member')
                yield dt, key, {field: values[i] for field, i in zip(fields, indexes)}


class BundleReplay(BundleDecoder):
    def __init__(self, names, manifests, module, links, *, strict):
        super().__init__(names, manifests)
        self.inputs = {}
        self.strict = strict
        for source, target in links:
            receiver, target = target.split('.', 1)
            if receiver != module:
                continue
            source, selected = endpoint(source)
            target, fields = endpoint(target)
            # Older logs embed destination names from synchronous callback links.
            key = ('input', len(self.inputs))
            self.inputs[key] = target.removeprefix('slot_')
            if source not in manifests and source not in self.ids and selected is None and fields is None:
                logger.warning('Missing stream or bundle: %s', source)
                continue
            self.select(key, source, selected, fields)
        shutdown = self.ids.get(f'_system.shutdown_{module}')
        if shutdown is not None:
            key = ('input', len(self.inputs))
            self.inputs[key] = 'shutdown'
            self.direct.setdefault(shutdown, []).append(key)
        for name, stream_id in self.ids.items():
            if name not in manifests and name.startswith(module + '.'):
                self.outputs[stream_id] = name.split('.', 1)[1]
        for name in manifests:
            if name.startswith(module + '.'):
                self.outputs[name] = name.split('.', 1)[1]
