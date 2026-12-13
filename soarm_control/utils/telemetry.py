"""Publish local JSON snapshots without exposing partial writes."""

import json
from pathlib import Path
from tempfile import NamedTemporaryFile


def write_telemetry(filename, data):
    path = Path(filename).expanduser()
    path.parent.mkdir(parents=True, exist_ok=True)
    stream = NamedTemporaryFile(mode='w', dir=path.parent, delete=False)
    tmp = Path(stream.name)
    try:
        with stream:
            json.dump(data, stream, allow_nan=False)
        tmp.replace(path)
    finally:
        tmp.unlink(missing_ok=True)
