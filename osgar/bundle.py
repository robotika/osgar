"""Bundle schemas, link projections and log framing."""

import re
from ast import literal_eval
from collections.abc import Mapping


def endpoint(value):
    match = re.fullmatch(r'([^\[\]]+)(?:\[([^\[\]]*)\])?', value)
    if match is None:
        raise ValueError(f'Invalid link endpoint: {value}')
    name, fields = match.groups()
    if fields is None:
        return name, None
    fields = tuple(field.strip() for field in fields.split(','))
    if not all(fields):
        raise ValueError(f'Empty bundle field: {value}')
    return name, fields


def projection(members, selected, names):
    selected = members if selected is None else selected
    names = selected if names is None else names
    if len(selected) != len(names) or len(set(names)) != len(names):
        raise ValueError('Bundle link requires one unique destination name per selected member')
    try:
        return tuple(members.index(member) for member in selected), names
    except ValueError as exc:
        raise ValueError(f'Unknown bundle member in {selected}; expected {members}') from exc


def register_bundles(streams, registry, definitions):
    validated = {}
    for name, members in (definitions or {}).items():
        if not isinstance(members, (list, tuple)):
            raise ValueError(f'Bundle {name} requires an ordered list of members')
        members = tuple(members)
        if (not isinstance(name, str) or not name or name in streams or name in registry or
                any(char in name for char in '.[]:,') or not members or
                any(not isinstance(member, str) or member not in streams for member in members) or
                len(set(members)) != len(members)):
            raise ValueError(f'Invalid bundle {name}: {members}')
        validated[name] = members
    registry.update(validated)
    return validated.items()


def bundle_values(members, data):
    if not isinstance(data, Mapping) or set(data) != set(members):
        raise ValueError(f'Bundle requires exactly {members}')
    return tuple(data[member] for member in members)


# v0 marker: ordinary 8-byte packet header plus MessagePack nil.
BUNDLE_MARKER = b'\xc0'


def write_manifest(logger, name, members, suppressed, dt=None):
    marker_id = logger.register(name, dt=dt)
    manifest = {'bundles': {name: list(members)}, 'null': list(suppressed)}
    logger.write(0, repr(manifest).encode('ascii'), dt=dt)
    return marker_id


def write_batch(logger, marker_id, packets, dt=None):
    with logger.lock:
        dt = logger.write(marker_id, BUNDLE_MARKER, dt=dt)
        for stream_id, data in packets:
            logger.write(stream_id, data, dt=dt)
    return dt


def metadata(data):
    if not data.startswith((b"{'bundle':", b"{'bundles':")):
        return {}
    return literal_eval(data.decode('ascii'))
