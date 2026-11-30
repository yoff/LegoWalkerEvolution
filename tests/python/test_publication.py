import json
from pathlib import Path
import sqlite3
import subprocess
import sys

import pytest

from legowalkers_sim.archive import Archive
from legowalkers_sim.errors import AdapterError
from legowalkers_sim.selection import ProtocolIdentity, identity
from legowalkers_sim.storage import write_json
from test_evolution import genome, protocol, result


@pytest.fixture
def promoted(tmp_path):
    archive = Archive(tmp_path / "archive")
    definition = {**protocol(), "execution": {"simulationGateAccounting": {
        "version": "prefix-before-trial-v1", "maxAttemptsPerFullSimulation": 3}}}
    archive.initialize(definition, 1, 42, False)
    birth, design = archive.record_birth(genome(), None, "founder", [], "generated")
    with archive.db:
        round_id = archive.db.execute("""
            INSERT INTO simulation_gate_rounds(full_budget,attempt_limit,created)
            VALUES (1,3,'test')
        """).lastrowid
    attempt = archive.start_attempt(birth, round_id)
    trial = archive.reserve(birth, attempt=attempt)
    source = archive.directory / "simulation-attempts" / f"{attempt:04d}"
    measured = {**result(), "compatibility": {"ldrawSha256": "a" * 64}}
    write_json(source / "result.json", measured)
    source.with_suffix(".log").write_text("retained worker log")
    write_json(archive.directory / "designs" / design / "candidate/manifest.json", {"ldrawSha256": "a" * 64})
    with archive.db:
        archive.db.execute("UPDATE simulation_attempts SET log=? WHERE id=?",
                           (str(source.with_suffix(".log").relative_to(archive.directory)), attempt))
    yield archive, birth, trial, attempt, source, measured
    archive.db.close()


def crash_after_move(monkeypatch, source):
    original = Path.rename

    def interrupted(path, target):
        moved = original(path, target)
        if path == source:
            raise RuntimeError("injected crash after filesystem move")
        return moved

    monkeypatch.setattr(Path, "rename", interrupted)


def test_promotion_replays_a_partial_move_after_database_rollback(promoted, monkeypatch):
    archive, birth, trial, attempt, source, measured = promoted
    with monkeypatch.context() as patch:
        crash_after_move(patch, source)
        with pytest.raises(RuntimeError, match="injected crash"):
            archive.publish_attempt(trial, attempt, claim=archive.work_claim("trial", trial))
    assert archive.counts() == {"running": 1}
    assert not source.exists() and source.with_suffix(".log").exists()
    assert len(list((archive.directory / ".publication-journal").glob("*.json"))) == 1
    reopened = Archive(archive.directory)
    try:
        reopened.recover()
        reopened.recover()
        assert reopened.counts() == {"complete": 1}
        assert json.loads(reopened.outcomes()[0]["result"]) == measured
        assert (archive.directory / "evaluations" / f"{trial:04d}.log").read_text() == "retained worker log"
        row = reopened.db.execute("SELECT status,trial,log FROM simulation_attempts").fetchone()
        assert tuple(row) == ("complete", trial, f"evaluations/{trial:04d}.log")
        assert reopened.db.execute("SELECT count(*) FROM evaluation_retries").fetchone()[0] == 0
        assert not list((archive.directory / ".publication-journal").glob("*.json"))
    finally:
        reopened.db.close()


def test_published_output_survives_failure_to_commit_completion(promoted):
    archive, birth, trial, attempt, source, measured = promoted
    archive.publish_attempt(trial, attempt, claim=archive.work_claim("trial", trial))
    archive.db.executescript("""
        CREATE TRIGGER injected_failure BEFORE UPDATE OF status ON evaluations
        WHEN NEW.status='complete'
        BEGIN SELECT RAISE(ABORT, 'injected completion failure'); END;
    """)
    with pytest.raises(sqlite3.IntegrityError, match="injected completion"):
        archive.finish(trial, measured)
    assert archive.counts() == {"running": 1}
    archive.db.execute("DROP TRIGGER injected_failure")
    archive.recover()
    assert archive.counts() == {"complete": 1}
    assert not list((archive.directory / ".publication-journal").glob("*.json"))


def test_pool_interruption_after_publication_keeps_diagnostics_with_published_output(promoted):
    from legowalkers_sim.parallel import TrialPool

    archive, birth, trial, attempt, source, measured = promoted
    pool = TrialPool(archive, 1, None)
    claim = archive.work_claim("trial", trial)
    archive.db.executescript("""
        CREATE TRIGGER injected_failure BEFORE UPDATE OF status ON evaluations
        WHEN NEW.status='complete'
        BEGIN SELECT RAISE(ABORT, 'injected completion failure'); END;
    """)
    with pytest.raises(sqlite3.IntegrityError, match="injected completion"):
        pool._finish(trial, birth, result=measured, attempt=attempt, claim=claim)
    pool._finish(trial, birth, error="Interrupted finalization", status="interrupted",
                 attempt=attempt, claim=claim)
    output = archive.directory / "evaluations" / f"{trial:04d}"
    assert not source.exists()
    assert json.loads((output / "result.json").read_text()) == measured
    assert json.loads((output / "error.json").read_text()) == {
        "status": "interrupted", "error": "Interrupted finalization"}
    assert archive.counts() == {"interrupted": 1}
    assert not list((archive.directory / ".publication-journal").glob("*.json"))


def test_committed_completion_reconciles_an_unacknowledged_publication(promoted, monkeypatch):
    from legowalkers_sim.publication import Publication

    archive, birth, trial, attempt, source, measured = promoted
    archive.publish_attempt(trial, attempt, claim=archive.work_claim("trial", trial))

    def interrupt_acknowledgement(self):
        raise RuntimeError("injected crash after database commit")

    with monkeypatch.context() as patch:
        patch.setattr(Publication, "acknowledge", interrupt_acknowledgement)
        with pytest.raises(RuntimeError, match="after database commit"):
            archive.finish(trial, measured)
    assert archive.counts() == {"complete": 1}
    archive.recover()
    archive.recover()
    assert archive.counts() == {"complete": 1}
    assert not list((archive.directory / ".publication-journal").glob("*.json"))


def test_interrupted_publication_rejects_changed_unmoved_evidence(promoted, monkeypatch):
    archive, birth, trial, attempt, source, measured = promoted
    with monkeypatch.context() as patch:
        crash_after_move(patch, source)
        with pytest.raises(RuntimeError, match="injected crash"):
            archive.publish_attempt(trial, attempt, claim=archive.work_claim("trial", trial))
    source.with_suffix(".log").write_text("changed after interruption")
    with pytest.raises(AdapterError, match="output changed"):
        archive.recover()
    assert archive.counts() == {"running": 1}
    assert source.with_suffix(".log").read_text() == "changed after interruption"
    assert not (archive.directory / "evaluations" / f"{trial:04d}.log").exists()


def test_retry_replays_partial_evidence_archiving_in_the_same_slot(tmp_path, monkeypatch):
    archive = Archive(tmp_path)
    archive.initialize(protocol(), 1, 42, False)
    try:
        birth, _ = archive.record_birth(genome(), None, "founder", [], "generated")
        trial = archive.reserve(birth)
        stale = archive.work_claim("trial", trial)
        output = tmp_path / "evaluations" / f"{trial:04d}"
        write_json(output / "partial.json", {"unfinished": True})
        output.with_suffix(".log").write_text("old execution")
        archive.finish(trial, error="interrupted", status="interrupted")
        with monkeypatch.context() as patch:
            crash_after_move(patch, output)
            with pytest.raises(RuntimeError, match="injected crash"):
                archive.restart_trial(trial, birth)
        assert archive.counts() == {"interrupted": 1}
        assert archive.db.execute("SELECT count(*) FROM evaluation_retries").fetchone()[0] == 0
        reopened = Archive(tmp_path)
        try:
            assert reopened.restart_trial(trial, birth) == trial
            saved = tmp_path / "interrupted-evaluations" / f"{trial:04d}" / "attempt-0001"
            assert json.loads((saved / output.name / "partial.json").read_text()) == {"unfinished": True}
            assert (saved / output.with_suffix(".log").name).read_text() == "old execution"
            assert reopened.db.execute("SELECT count(*) FROM evaluation_retries").fetchone()[0] == 1
            assert sum(reopened.counts().values()) == 1
            with pytest.raises(AdapterError, match="ownership claim"):
                archive.finish(trial, result(), claim=stale)
            reopened.finish(trial, result())
            assert reopened.counts() == {"complete": 1}
            assert not list((tmp_path / ".publication-journal").glob("*.json"))
        finally:
            reopened.db.close()
    finally:
        archive.db.close()


def test_publication_refuses_to_overwrite_an_existing_destination(promoted):
    archive, birth, trial, attempt, source, measured = promoted
    target = archive.directory / "evaluations" / f"{trial:04d}"
    write_json(target / "result.json", {"different": "retained"})
    with pytest.raises(AdapterError, match="destination already exists"):
        archive.publish_attempt(trial, attempt, claim=archive.work_claim("trial", trial))
    assert json.loads((source / "result.json").read_text()) == measured
    assert json.loads((target / "result.json").read_text()) == {"different": "retained"}
    assert archive.counts() == {"running": 1}


def test_legacy_search_rejects_replacement_accounting_before_recovering_work(promoted):
    from legowalkers_sim.evolution import search

    archive, birth, trial, attempt, source, measured = promoted
    with pytest.raises(AdapterError, match="native queue dispatcher"):
        search(archive, None, archive.directory, None)
    assert archive.counts() == {"running": 1}
    assert source.is_dir()
    assert archive.db.execute("SELECT status FROM run").fetchone()[0] == "ready"


def test_repeated_partial_results_do_not_overwrite_prior_interrupted_evidence(tmp_path):
    archive = Archive(tmp_path)
    archive.initialize(protocol(), 1, 42, False)
    try:
        birth, _ = archive.record_birth(genome(), None, "founder", [], "generated")
        trial = archive.reserve(birth)
        output = tmp_path / "evaluations" / f"{trial:04d}"
        output.mkdir(parents=True)
        (output / "result.json").write_text('{"first":')
        archive.recover()
        (output / "result.json").write_text('{"second":')
        archive.recover()
        assert {path.read_text() for path in output.glob("result-partial*.json")} == {'{"first":', '{"second":'}
        assert archive.counts() == {"interrupted": 1}
    finally:
        archive.db.close()


def test_atomic_json_failure_retains_the_previous_complete_document(tmp_path, monkeypatch):
    from legowalkers_sim import storage

    path = tmp_path / "result.json"
    write_json(path, {"old": True})
    with pytest.raises(ValueError):
        write_json(path, {"invalid": float("nan")})
    assert json.loads(path.read_text()) == {"old": True}

    def fail_replace(*args):
        raise OSError("injected publication failure")

    monkeypatch.setattr(storage.os, "replace", fail_replace)
    with pytest.raises(OSError, match="injected publication"):
        write_json(path, {"new": True})
    assert json.loads(path.read_text()) == {"old": True}
    assert list(tmp_path.iterdir()) == [path]


@pytest.mark.parametrize("invalid", [True, False, 1.0, "1", 0, -1])
def test_integer_compatibility_boundaries_do_not_alias_other_work(promoted, invalid):
    archive, birth, trial, attempt, source, measured = promoted
    with pytest.raises(AdapterError, match="positive integer"):
        archive.reserve(invalid)
    with pytest.raises(AdapterError, match="positive integer"):
        archive.finish(invalid, result())
    with pytest.raises(AdapterError, match="positive integer"):
        archive.restart_trial(invalid, birth)
    with pytest.raises(AdapterError, match="positive integer"):
        archive.reserve(birth, attempt=invalid)
    with pytest.raises(AdapterError, match="positive integer"):
        archive.start_attempt(birth, invalid)
    with pytest.raises(AdapterError, match="positive integer"):
        archive.finish_attempt(invalid, "failure", "failed")
    assert archive.counts() == {"running": 1}


def test_protocol_identity_is_nominal_and_matches_the_archive_definition(promoted):
    archive, birth, trial, attempt, source, measured = promoted
    assert archive.protocol_identity() == ProtocolIdentity(identity(archive.protocol()))
    with pytest.raises(AdapterError, match="positive integer"):
        archive.reserve(archive.protocol_identity())
    archive.db.execute("DROP TRIGGER immutable_protocol")
    with archive.db:
        archive.db.execute("UPDATE protocols SET definition='{}'")
    with pytest.raises(AdapterError, match="identity does not match"):
        archive.protocol_identity()


def test_writable_archive_initialization_does_not_load_simulation_or_orchestration(tmp_path):
    checked = subprocess.run([sys.executable, "-c", """
import sys
from legowalkers_sim.archive import Archive
archive = Archive(sys.argv[1])
archive.initialize({'execution': {'simulationGateAccounting': True}}, 0, 42, False)
blocked = ('evolution', 'parallel', 'evaluation', 'campaign', 'dashboard', 'bridge', 'native_episode')
assert not any('legowalkers_sim.' + name in sys.modules for name in blocked)
archive.db.close()
""", str(tmp_path)], capture_output=True, text=True, timeout=30)
    assert checked.returncode == 0, checked.stderr
