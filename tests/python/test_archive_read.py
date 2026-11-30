import contextlib
import sqlite3
import subprocess
import sys

import pytest

from legowalkers_sim.archive_read import database, definition
from legowalkers_sim.errors import AdapterError


def create(directory, stored='{"id":"historical-protocol"}'):
    directory.mkdir()
    with contextlib.closing(sqlite3.connect(directory / "archive.sqlite3")) as db, db:
        db.executescript("CREATE TABLE protocols(id TEXT,definition TEXT); CREATE TABLE run(protocol TEXT);")
        db.execute("INSERT INTO protocols VALUES (?,?)", ("protocol", stored))
        db.execute("INSERT INTO run VALUES (?)", ("protocol",))


@pytest.mark.parametrize("name", ["archive", "archive with ? and #"])
def test_archive_access_is_read_only_and_resolves_uri_sensitive_directory_names(tmp_path, name):
    directory = tmp_path / name
    create(directory)
    assert definition(directory) == {"id": "historical-protocol"}
    with database(directory) as db:
        with pytest.raises(sqlite3.OperationalError, match="readonly"):
            db.execute("CREATE TABLE unexpected(id INTEGER)")
    with pytest.raises(sqlite3.OperationalError):
        with database(tmp_path):
            pytest.fail("A read-only archive connection cannot create a database.")
    assert not (tmp_path / "archive.sqlite3").exists()


@pytest.mark.parametrize("stored", ["{", "[]", "null"])
def test_malformed_archived_protocol_is_an_explicit_boundary_error(tmp_path, stored):
    directory = tmp_path / "archive"
    create(directory, stored)
    with pytest.raises(AdapterError, match="Archive protocol definition"):
        definition(directory)


def test_missing_active_protocol_is_not_an_empty_protocol(tmp_path):
    directory = tmp_path / "archive"
    create(directory)
    with contextlib.closing(sqlite3.connect(directory / "archive.sqlite3")) as db, db:
        db.execute("DELETE FROM run")
    with pytest.raises(AdapterError, match="no active protocol"):
        definition(directory)


def test_archive_reader_does_not_initialize_simulation_or_campaign_orchestration():
    checked = subprocess.run([sys.executable, "-c", """
import sys
from legowalkers_sim.archive_read import database, definition
blocked = ('campaign', 'evolution', 'observations', 'dashboard', 'bridge')
assert not any('legowalkers_sim.' + name in sys.modules for name in blocked)
"""], capture_output=True, text=True, timeout=30)
    assert checked.returncode == 0, checked.stderr
