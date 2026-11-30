"""Read-only archive access without campaign, simulation or presentation imports."""

import contextlib
import json
from pathlib import Path
import sqlite3

from .errors import AdapterError


@contextlib.contextmanager
def database(directory):
    path = (Path(directory) / "archive.sqlite3").resolve()
    with contextlib.closing(sqlite3.connect(f"{path.as_uri()}?mode=ro", uri=True)) as db:
        db.row_factory = sqlite3.Row
        yield db


def definition(directory):
    with database(directory) as db:
        row = db.execute("SELECT p.definition FROM protocols p JOIN run r ON r.protocol=p.id").fetchone()
    if row is None:
        raise AdapterError("Archive has no active protocol definition.")
    try:
        protocol = json.loads(row[0])
    except (TypeError, json.JSONDecodeError) as error:
        raise AdapterError("Archive protocol definition is not valid JSON.") from error
    if not isinstance(protocol, dict):
        raise AdapterError("Archive protocol definition must be an object.")
    return protocol
