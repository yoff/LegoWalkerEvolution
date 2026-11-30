from copy import copy
from dataclasses import asdict
import json
import pickle
from types import SimpleNamespace

import pytest

from legowalkers_sim import completed_observation as observations, native_episode
from legowalkers_sim.archive_read import database
from legowalkers_sim.bridge import AdapterError, write_json
from legowalkers_sim.evaluation import EvaluationOptions
from legowalkers_sim.evolution import Archive, is_qualified
from legowalkers_sim.qualification import VERSION as qualification_version
from legowalkers_sim.trial_accounting import atomic, claim_work
from test_evolution import protocol, result
from test_native_episode import native_fixture
from test_observations import measured_compatibility, measured_founder, physics_protocol


@pytest.fixture
def trial(tmp_path):
    source, manifest = native_fixture(tmp_path)
    options = EvaluationOptions(duration=20, timestep=.002)
    versions = {name: "test-runtime" for name in ("mujoco", "numpy", "lego-technic-sim", "legowalkers-sim")}
    selected = native_episode.native_protocol({
        **protocol(), observations.FIELD: observations.VERSION, "evaluation": asdict(options),
        "versions": versions, "qualification": {"policyVersion": qualification_version},
    }, source)
    archive = Archive(tmp_path / "archive")
    try:
        archive.initialize(selected, 1, 42, False)
        native_episode.stage_native(archive, source)
        birth = archive.db.execute("SELECT id FROM births").fetchone()[0]
        identifier = archive.reserve(birth)
        design = archive.db.execute("SELECT design FROM births WHERE id=?", (birth,)).fetchone()[0]
        measured = result()
        measured.update(schemaVersion=1, options=asdict(options), versions=versions,
                        payloadProfile=selected["payloadProfile"],
                        compatibility=measured_compatibility(tmp_path, manifest))
        measured["metrics"].update(measurementSeconds=19, logicalFootCount=3, directedForwardMeters=.019)
        preflight = archive.directory / "designs" / design / "compatibility.json"
        saved = archive.directory / "evaluations" / f"{identifier:04d}" / "result.json"
        write_json(preflight, measured["compatibility"])
        write_json(saved, measured)
        yield SimpleNamespace(archive=archive, identifier=identifier, birth=birth, design=design,
                              measured=measured, saved=saved, preflight=preflight,
                              claim=archive.work_claim("trial", identifier))
    finally:
        archive.db.close()


def test_complete_observation_need_not_be_qualified(trial):
    trial.archive.finish(trial.identifier, trial.measured)
    recorded = json.loads(trial.archive.outcomes()[0]["result"])
    assert not is_qualified(recorded)
    assert recorded["metrics"]["rankingRejectionReasons"] == ["incomplete-motor-cycle"]
    assert trial.archive.counts() == {"complete": 1}
    assert trial.archive.db.execute("SELECT budget FROM run").fetchone()[0] == 1


@pytest.mark.parametrize("change,message", [
    ("conditions", "evaluation conditions"), ("versions", "runtime package versions"),
    ("duration", "measurement duration"), ("qualification", "qualification evidence"),
    ("preflight", "checked preflight model"), ("prefix", "short-gate"),
    ("unfinished-prefix", "unfinished prefix"), ("feet", "logical-foot count"),
    ("status", "evaluated measurement"), ("nonfinite", "finite JSON"),
])
def test_invalid_completed_evidence_cannot_finalize_or_release_a_claim(trial, change, message):
    measured = trial.measured
    if change == "conditions":
        measured["options"]["friction"] = 2
    elif change == "versions":
        measured["versions"] = {**measured["versions"], "numpy": "different"}
    elif change == "duration":
        measured["metrics"]["measurementSeconds"] = 1
    elif change == "qualification":
        measured["metrics"]["eligibleForRanking"] = True
    elif change == "preflight":
        measured["compatibility"]["changedModel"] = True
    elif change == "prefix":
        measured["simulationGate"] = {"status": "rejected"}
    elif change == "unfinished-prefix":
        measured["simulationGate"] = {"status": "running"}
    elif change == "feet":
        measured["metrics"]["logicalFootCount"] = 4
    elif change == "status":
        measured["status"] = "ready-for-dynamics"
    else:
        measured["metrics"]["speedMetersPerSecond"] = float("nan")
    if change != "nonfinite":
        write_json(trial.saved, measured)
    before = tuple(trial.archive.db.execute("SELECT * FROM evaluations").fetchone())
    with pytest.raises(AdapterError, match=message):
        trial.archive.finish(trial.identifier, measured)
    assert tuple(trial.archive.db.execute("SELECT * FROM evaluations").fetchone()) == before
    assert trial.archive.db.execute("SELECT token FROM work_claims WHERE kind='trial'").fetchone()[0] == trial.claim.token


def test_changed_saved_result_is_not_a_completed_observation(trial):
    saved = json.loads(trial.saved.read_text())
    saved["metrics"]["speedMetersPerSecond"] += 1
    write_json(trial.saved, saved)
    with pytest.raises(AdapterError, match="saved measurement"):
        trial.archive.finish(trial.identifier, trial.measured)
    assert trial.archive.counts() == {"running": 1}


@pytest.mark.parametrize("valid", [False, True])
def test_recovery_validates_saved_observations_without_another_reservation(trial, valid):
    trial.archive.finish(trial.identifier, error="Interrupted coordinator", status="interrupted")
    if valid:
        trial.archive.recover()
        assert trial.archive.counts() == {"complete": 1}
    else:
        measured = json.loads(trial.saved.read_text())
        measured["options"]["friction"] = 2
        write_json(trial.saved, measured)
        with pytest.raises(AdapterError, match="evaluation conditions"):
            trial.archive.recover()
        assert trial.archive.counts() == {"interrupted": 1}
    assert trial.archive.db.execute("SELECT count(*) FROM evaluations").fetchone()[0] == 1
    assert trial.archive.db.execute("SELECT budget FROM run").fetchone()[0] == 1


def test_capability_is_owned_and_rejects_copies_and_other_archives(trial):
    with pytest.raises(AdapterError, match="only be issued"):
        observations.CheckedObservation()
    value = observations.check_completion(trial.archive, trial.identifier, trial.measured, claim=trial.claim)
    other = Archive(trial.archive.directory)
    try:
        for owner, candidate in ((trial.archive, copy(value)), (trial.archive, pickle.loads(pickle.dumps(value))),
                                 (other, value)):
            with pytest.raises(AdapterError, match="checked observation capability"):
                observations.require_observation(owner, candidate, "trial", trial.identifier, claim=trial.claim)
    finally:
        other.db.close()


def test_checked_result_is_immutable_but_changed_artifacts_are_rejected(trial):
    value = observations.check_completion(trial.archive, trial.identifier, trial.measured, claim=trial.claim)
    trial.measured["metrics"]["speedMetersPerSecond"] = 10
    assert json.loads(observations.require_observation(
        trial.archive, value, "trial", trial.identifier, claim=trial.claim))["metrics"]["speedMetersPerSecond"] == .001
    trial.saved.write_text("{}")
    with pytest.raises(AdapterError, match="evidence changed"):
        observations.require_observation(trial.archive, value, "trial", trial.identifier, claim=trial.claim)


def test_checked_observation_cannot_cross_worker_generations(trial):
    value = observations.check_completion(trial.archive, trial.identifier, trial.measured, claim=trial.claim)
    with atomic(trial.archive.db):
        current = claim_work(trial.archive.db, "trial", trial.identifier)
    with pytest.raises(AdapterError, match="stale worker generation"):
        observations.require_observation(trial.archive, value, "trial", trial.identifier, claim=current)
    assert trial.archive.counts() == {"running": 1}


@pytest.mark.parametrize("change", ["saved", "parts"])
def test_reused_capability_rechecks_artifacts_and_library_before_recording(tmp_path, change):
    source, old = measured_founder(tmp_path)
    archive = Archive(tmp_path / "target")
    try:
        archive.initialize(native_episode.native_protocol(physics_protocol(), source), 0, 42, False)
        native_episode.stage_native(archive, source)
        birth = archive.db.execute("SELECT id FROM births").fetchone()[0]
        with database(old) as db:
            row = db.execute("""
                SELECT e.*,b.design,p.definition FROM evaluations e JOIN births b ON b.id=e.birth
                JOIN protocols p ON p.id=e.protocol
            """).fetchone()
        checked = observations.check_reuse(archive, birth, row, old, tmp_path)
        if change == "saved":
            (old / "evaluations/0001/result.json").write_text("{}")
        else:
            (tmp_path / "p/observation-primitive.dat").write_text("0 Changed recursive part dependency\n")
        with pytest.raises(AdapterError, match="evidence changed|part dependencies changed"):
            with atomic(archive.db):
                observations.require_observation(archive, checked, "reuse", birth)
        assert archive.db.execute("SELECT count(*) FROM reused_evaluations").fetchone()[0] == 0
        assert archive.db.execute("SELECT budget FROM run").fetchone()[0] == 0
    finally:
        archive.db.close()


@pytest.mark.parametrize("changed", [False, True])
def test_reuse_uses_literal_archive_paths_and_checks_target_assembly_bytes(tmp_path, changed):
    from legowalkers_sim.observations import reuse_observations

    root = tmp_path / "source # ?"
    root.mkdir()
    source, old = measured_founder(root)
    archive = Archive(tmp_path / "target")
    try:
        archive.initialize(native_episode.native_protocol(
            physics_protocol(), source, discover=True, reuse_archives=[old]), 0, 42, False)
        native_episode.stage_native(archive, source)
        if changed:
            design = archive.db.execute("SELECT design FROM births").fetchone()[0]
            candidate = archive.directory / "designs" / design / "candidate"
            manifest = json.loads((candidate / "manifest.json").read_text())
            with (candidate / manifest["modelFile"]).open("a") as stream:
                stream.write("0 Altered target assembly\n")
            with pytest.raises(AdapterError, match="LDraw checksum mismatch"):
                reuse_observations(archive, root)
        else:
            reuse_observations(archive, root)
        assert archive.db.execute("SELECT count(*) FROM reused_evaluations").fetchone()[0] == int(not changed)
        assert archive.db.execute("SELECT count(*) FROM evaluations").fetchone()[0] == 0
        assert archive.db.execute("SELECT budget FROM run").fetchone()[0] == 0
    finally:
        archive.db.close()
