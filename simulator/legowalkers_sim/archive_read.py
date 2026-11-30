"""Read-only archive access without campaign, simulation or presentation imports."""

import contextlib
import json
from pathlib import Path
import sqlite3

from .errors import AdapterError
from .selection import evidence_invalidation, fitness
from .trial_accounting import require_identifier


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
    return decode_definition(row[0])


def decode_definition(raw):
    try:
        protocol = json.loads(raw)
    except (TypeError, json.JSONDecodeError) as error:
        raise AdapterError("Archive protocol definition is not valid JSON.") from error
    if not isinstance(protocol, dict):
        raise AdapterError("Archive protocol definition must be an object.")
    return protocol


class ArchiveReadModel:
    """Read projections over an existing connection; never initializes or migrates storage."""

    def protocol(self):
        row = self.db.execute("SELECT p.definition FROM protocols p JOIN run r ON r.protocol=p.id").fetchone()
        if row is None:
            raise AdapterError("Archive has no initialized protocol.")
        return decode_definition(row[0])

    def outcomes(self):
        if evidence_invalidation(self.protocol()):
            return []
        rows = [dict(row) for row in self.db.execute("""
            SELECT e.*, b.design, b.parent, b.operation, d.category, d.genome
            FROM evaluations e JOIN births b ON b.id=e.birth JOIN designs d ON d.id=b.design
            JOIN run r ON r.protocol=e.protocol WHERE e.status='complete' ORDER BY e.id
        """)]
        rows.extend(dict(row) for row in self.db.execute("""
            SELECT 0 AS id,r.birth,r.source_protocol AS protocol,'complete' AS status,r.result,
                   NULL AS error,NULL AS started,r.completed,b.design,b.parent,b.operation,d.category,d.genome,1 AS reused
            FROM reused_evaluations r JOIN births b ON b.id=r.birth JOIN designs d ON d.id=b.design
            ORDER BY r.birth
        """))
        return rows

    def founder(self, birth):
        require_identifier(birth, "birth")
        while True:
            row = self.db.execute("SELECT id,parent FROM births WHERE id=?", (birth,)).fetchone()
            if row is None:
                raise AdapterError("Unknown birth while resolving its founder neighborhood.")
            if row["parent"] is None:
                return row["id"]
            birth = row["parent"]

    def best(self, kind=None):
        rows = [row for row in self.outcomes() if kind is None or row["category"] == kind]
        return max(rows, key=lambda row: fitness(json.loads(row["result"]))) if rows else None

    def counts(self):
        return {row["status"]: row["n"] for row in self.db.execute(
            "SELECT status, count(*) n FROM evaluations GROUP BY status")}
