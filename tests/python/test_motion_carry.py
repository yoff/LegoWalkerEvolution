import json
import multiprocessing
import sqlite3
from contextlib import closing
import subprocess
import shutil
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from types import SimpleNamespace

import pytest
import numpy as np

from legowalkers_sim import motion_carry, native_episode
from legowalkers_sim.bridge import AdapterError, SIMULATOR_REVISION, load_manifest, write_json
from legowalkers_sim.evolution import Archive, Generator, ROOT
from legowalkers_sim.evaluation import EvaluationOptions
from test_native_discovery import Proposals, setup_discovery
from test_native_episode import native_fixture
from test_native_discovery import mock_constructor
from test_evolution import protocol


def pending(archive):
    return archive.db.execute(
        "SELECT c.*,b.design FROM native_candidates c JOIN births b ON b.id=c.birth WHERE c.birth=1").fetchone()


def physical_model_fixture(manifest):
    from lego_technic_sim.ldraw.model import LDrawBuild, LDrawPart, Triangle
    from lego_technic_sim.physics.connection_ports import ConnectionPort, PortType
    from lego_technic_sim.physics.model import Joint, JointType, PhysicsScene, Unit
    from legowalkers_sim.bridge import CheckedModel

    vector = np.arange(6.0)[::2]
    port = ConnectionPort(PortType.AXLE_HOLE, vector, np.eye(3)[:, ::-1])
    part = LDrawPart("3701.dat", 16, np.eye(4)[:, ::-1],
                     [Triangle(vector, vector + 1, vector + 2, 16)], [port])
    build = LDrawBuild("admission-transfer", [part])
    scene = PhysicsScene(
        [Unit([part], 1., vector), Unit([], .5, np.zeros(3))],
        [Joint(0, 1, JointType.REVOLUTE, vector, np.array([0., 0., 1.]))],
        [], [], np.array([0., -9.81, 0.]))
    return CheckedModel(manifest, scene, {"chassis": 0}, {"hinge": 0}, {}, build)


def transferred_physical_model(checked, sender):
    from legowalkers_sim.admission import _model

    try:
        sender.send((_model(checked), checked))
    finally:
        sender.close()


@pytest.mark.integration
def test_actual_rerooted_construction_batch_binds_exported_mechanism_identity(tmp_path):
    generator = Generator(ROOT / ".tools/dotnet/dotnet",
                          ROOT / "src/LegoWalkers.Cli/bin/Debug/net10.0/LegoWalkers.Cli.dll")
    if not all(Path(path).is_file() for path in generator.command) or not (ROOT / ".venv/bin/z3").is_file():
        pytest.skip("Build the F# CLI and install Z3 for motion-first construction integration.")
    founder = tmp_path / "founder"
    generator.invoke("realize-walker", "--feet", 4, "--steps", 72, "--output", founder)
    parent = founder / "candidate-001"
    extension = next(edit for edit in generator.manual_edits(parent)["edits"]
                     if edit["operation"] == "shared-leg-lengthen-foot"
                     and any(change["path"].endswith("/contact") and 139.9 < change["after"][0] < 140.1
                             for change in edit["changed"]))
    extended = tmp_path / "extended-feet"
    extended_summary = generator.apply_edit(parent, extended, extension["id"], limit=1)
    assert extended_summary["generated"], extended_summary["gates"]
    parent = extended / extended_summary["generated"][0]["directory"]
    motor_edit = next(edit for edit in generator.manual_edits(parent)["edits"]
                      if edit["operation"] == "motor-layout"
                      and any(change["path"].endswith("->shaft-4") for change in edit["changed"])
                      and any(change["path"] == "hardware/motor/position" and change["after"][2] > 0
                              for change in edit["changed"]))
    rerooted = tmp_path / "rerooted-source"
    rerooted_summary = generator.apply_edit(parent, rerooted, motor_edit["id"], limit=1)
    assert rerooted_summary["generated"], rerooted_summary["gates"]
    parent = rerooted / rerooted_summary["generated"][0]["directory"]
    original = load_manifest(parent / "manifest.json")
    output = tmp_path / "constructed"
    live_path = output / "construction-live.json"
    heartbeats = {}
    with ThreadPoolExecutor(max_workers=1) as executor:
        build = executor.submit(generator.build_native, parent, output)
        while not build.done():
            if live_path.is_file():
                live = json.loads(live_path.read_text())
                if (live["activity"]["phase"] in ("enumerating", "preparing")
                        and live["inspection"] is None):
                    heartbeats.setdefault(live["node"], set()).add(live["updated"])
                previous = live["previousInspection"]
                if previous is not None:
                    assert previous["node"] != live["node"]
                choice = live["chosenProduction"]
                if choice is not None:
                    assert 1 <= choice["index"] <= choice["total"]
                    assert choice["choice"] == live["proof"]["steps"][-1]["choice"]
                    assert choice["goal"] == live["proof"]["steps"][-1]["goal"]
            time.sleep(0.1)
        summary = build.result()
    assert any(len(stamps) >= 2 for stamps in heartbeats.values()), "No heartbeat during geometry-free expansion."
    assert summary["generated"], summary["gates"]
    entry, = summary["generated"]
    candidate = output / entry["directory"]
    manifest = load_manifest(candidate / "manifest.json")
    assert manifest["motion"]["mechanismId"] != original["motion"]["mechanismId"]
    assert summary["mechanismId"] == manifest["motion"]["mechanismId"]
    queued, _ = native_episode._queue(output)
    assert queued == summary
    assert summary["counts"]["dynamicTrials"] == 0
    final = json.loads(live_path.read_text())
    assert final["activity"]["phase"] == "stopped" and final["status"] == "awaiting-oracle"
    assert final["proof"] == json.loads((candidate / "construction-proof.json").read_text())
    assert final["chosenProduction"] is not None
    assert final["inspection"] is not None or final["previousInspection"] is not None
    saved = live_path.read_bytes()
    time.sleep(0.7)
    assert live_path.read_bytes() == saved


def test_balance_model_uses_whole_robot_mass_and_support_bounds():
    layout = {"totalMassKg": 0.5, "centerOfMassLdu": [100, -50, 80],
              "sweptFootHullXZLdu": [[0, -100], [400, -100], [400, 200], [0, 200]],
              "components": [{"partInstance": part, "massKg": mass, "centerLdu": center}
                             for part, mass, center in [
                                 ("motor", .06, [40, 0, 200]), ("payload-battery", .2, [500, -120, 40]),
                                 ("payload-receiver", .025, [80, -80, 180])]]}
    model = motion_carry._balance_model(layout)
    assert model["supportCenterLdu"] == {"x": 200, "y": -50, "z": 50}
    assert model["supportHalfSpanLdu"] == {"x": 200, "y": 0, "z": 150}
    assert model["totalMassKg"] == .5 and model["centerOfMassLdu"] == {"x": 100, "y": -50, "z": 80}
    assert model["components"][0]["massKg"] == .06
    renamed = {**layout, "components": [
        {**c, "partInstance": "input-motor"} if c["partInstance"] == "motor" else c
        for c in layout["components"]]}
    assert motion_carry._balance_model(renamed, "input-motor")["components"][0]["part"] == "input-motor"
    source = {"bodies": [
        {"body": "chassis", "parts": [{"id": "ground-collar", "part": "3713.dat"}]},
        {"body": "shaft", "parts": [{"id": "rotating-collar", "part": "4265c.dat"},
                                   {"id": "rotating-beam", "part": "32523.dat"}]}],
        "mounts": [{"id": "mount-collar", "part": "3713.dat"}]}
    collar_layout = {**layout, "partMasses": layout["components"] + [
        {"partInstance": part, "massKg": .001, "centerLdu": [20, 40, 60]}
        for part in ("ground-collar", "rotating-collar", "mount-collar", "rotating-beam")]}
    with_collars = motion_carry._balance_model(
        collar_layout, scaffold_parts=["ground-collar", "mount-collar", "ground-collar", "motor"], source=source)
    assert {part["part"] for part in with_collars["scaffoldComponents"]} == {
        "ground-collar", "rotating-collar", "mount-collar", "rotating-beam"}
    assert len(with_collars["scaffoldComponents"]) == 4
    rotating, = [part for part in with_collars["scaffoldComponents"] if part["part"] == "rotating-collar"]
    assert rotating["massKg"] == .001 and rotating["centerLdu"] == {"x": 20, "y": 40, "z": 60}
    assert with_collars["components"] == model["components"] and with_collars["totalMassKg"] == model["totalMassKg"]
    with pytest.raises(AdapterError, match="Invalid source balance estimate"):
        motion_carry._balance_model({**layout, "totalMassKg": .1})
    with pytest.raises(AdapterError, match="degenerate"):
        motion_carry._balance_model({**layout, "sweptFootHullXZLdu": [[0, 0], [100, 0]]})


def test_balance_estimate_is_passed_into_each_constructor_alternative(tmp_path, monkeypatch):
    source, _, archive, _ = setup_discovery(tmp_path, monkeypatch)
    layout = {"totalMassKg": .5, "centerOfMassLdu": [100, -50, 80],
              "sweptFootHullXZLdu": [[0, -100], [400, 200]],
              "components": [{"partInstance": p, "massKg": m, "centerLdu": [0, 0, 0]}
                             for p, m in [("motor", .06), ("payload-battery", .2), ("payload-receiver", .025)]]}
    layout["partMasses"] = [{"partInstance": part, "massKg": .01, "centerLdu": [0, 0, 0]}
                            for part in ("beam-a", "beam-b", "pivot-hinge")]
    monkeypatch.setattr(motion_carry, "_centering", lambda *args: (
        {"payload-battery": {"x": 200, "y": -120, "z": 40}}, layout))
    models = []

    def build(*args, balance_model, **kwargs):
        models.append(json.loads(balance_model.read_text()))
        return {"generated": [], "rejected": [], "gates": []}

    monkeypatch.setattr(Proposals, "build_native", build)
    try:
        native_episode.stage_native(archive, source)
        motion_carry.ensure_pending(archive, pending(archive), Proposals(), tmp_path)
        assert len(models) == 4
        assert all(model == motion_carry._balance_model(
            layout, scaffold_parts=["beam-a", "beam-b", "pivot-hinge"]) for model in models)
        assert archive.counts() == {}
    finally:
        archive.db.close()

def test_same_genotype_construction_binds_new_proof_without_mutating_original_inputs(tmp_path, monkeypatch):
    source, _, archive, _ = setup_discovery(tmp_path, monkeypatch)
    try:
        native_episode.stage_native(archive, source)
        original = dict(pending(archive))
        constructed = motion_carry.ensure_pending(archive, pending(archive), Proposals(), tmp_path)
        assert dict(pending(archive)) == original
        assert constructed["birth"] == 1 and constructed["design"] == original["design"]
        assert constructed["batch"] != original["batch"]
        assert archive.counts() == {}
        checked = SimpleNamespace(manifest=load_manifest(
            archive.directory / constructed["batch"] / constructed["directory"] / "manifest.json"))
        motion_carry.require_construction(archive, 1, checked)
        assert motion_carry.ensure_pending(archive, pending(archive), Proposals(), tmp_path) == constructed
        with pytest.raises(sqlite3.IntegrityError, match="immutable"):
            archive.db.execute("UPDATE motion_candidates SET batch='stale' WHERE birth=1")
        proof = archive.directory / constructed["batch"] / "motion-carry-forward.json"
        proof.write_text("{}")
        with pytest.raises(AdapterError, match="changed after"):
            motion_carry.require_construction(archive, 1, checked)
    finally:
        archive.db.close()


def test_unbuilt_motion_cannot_reserve_a_trial(tmp_path, monkeypatch):
    source, _, archive, _ = setup_discovery(tmp_path, monkeypatch)
    try:
        native_episode.stage_native(archive, source)
        checked = SimpleNamespace(manifest=load_manifest(source / "candidate-0/manifest.json"))
        with pytest.raises(AdapterError, match="inherited hardware"):
            motion_carry.require_construction(archive, 1, checked)
        assert archive.counts() == {}
    finally:
        archive.db.close()


def checked_motion_admission(tmp_path, monkeypatch, *, replacement=False, model_factory=None):
    from legowalkers_sim import admission

    source, _, archive, _ = setup_discovery(tmp_path, monkeypatch, replacement=replacement)
    native_episode.stage_native(archive, source)
    constructed = motion_carry.ensure_pending(archive, pending(archive), Proposals(), tmp_path)
    candidate = archive.directory / constructed["batch"] / constructed["directory"]
    options = EvaluationOptions(short_gate=2 if replacement else 0)
    if model_factory is not None:
        monkeypatch.setattr(native_episode, "check", lambda path, library: model_factory(load_manifest(path)))
    checked, _ = native_episode.prepare_native_candidate(candidate / "manifest.json", tmp_path, options)
    return archive, candidate, checked, options, admission.admit(archive, 1, checked, options)


def test_current_construction_and_ready_dtos_do_not_invent_checked_admission(tmp_path, monkeypatch):
    from legowalkers_sim import admission

    archive, _, checked, options, capability = checked_motion_admission(tmp_path, monkeypatch)
    try:
        fake = SimpleNamespace(manifest=checked.manifest, report={"status": "ready-for-dynamics"})
        with pytest.raises(AdapterError, match="independently checked admission"):
            admission.admit(archive, 1, fake, options)
        with pytest.raises(AdapterError, match="checked admission capability"):
            admission.require_admission(archive, 1, {"status": "ready", "birth": 1})
        admission.require_admission(archive, 1, capability)
        assert archive.counts() == {}
    finally:
        archive.db.close()


def test_checked_admission_is_archive_owned(tmp_path, monkeypatch):
    import copy
    import pickle
    from legowalkers_sim import admission

    archive, _, checked, options, capability = checked_motion_admission(tmp_path, monkeypatch)
    other = Archive(archive.directory)
    try:
        with pytest.raises(AdapterError, match="only be issued"):
            admission.CheckedAdmission()
        for forged in (copy.copy(capability), pickle.loads(pickle.dumps(capability)),
                       object.__new__(admission.CheckedAdmission)):
            with pytest.raises(AdapterError, match="checked admission capability"):
                admission.require_admission(archive, 1, forged)
        with pytest.raises(AdapterError, match="checked admission capability"):
            admission.require_admission(other, 1, capability)
        with pytest.raises(AdapterError, match="checked admission capability"):
            admission.require_admission(archive, 2, capability)
        assert archive.counts() == {}
    finally:
        other.db.close()
        archive.db.close()


def test_real_model_preflight_survives_spawn_with_shared_noncontiguous_geometry(tmp_path, monkeypatch):
    from legowalkers_sim import admission

    archive, _, checked, options, _ = checked_motion_admission(
        tmp_path, monkeypatch, model_factory=physical_model_fixture)
    context = multiprocessing.get_context("spawn")
    receiver, sender = context.Pipe(duplex=False)
    process = context.Process(target=transferred_physical_model, args=(checked, sender))
    try:
        original = admission._model(checked)
        assert not checked.build.parts[0].transform.flags.c_contiguous
        process.start()
        sender.close()
        assert receiver.poll(30), "Real-model transfer worker did not return."
        child_digest, transferred = receiver.recv()
        process.join(timeout=30)
        assert process.exitcode == 0
        assert child_digest == original == admission._model(transferred)
        assert transferred.build.parts[0] is transferred.scene.units[0].bricks[0]
        capability = admission.admit(archive, 1, transferred, options)
        trial = archive.reserve(1, admission=capability)
        assert archive.counts() == {"running": 1}
        archive.finish(trial, error="Transfer-only regression; no dynamics.", status="interrupted")
    finally:
        if process.pid is not None:
            if process.is_alive():
                process.terminate()
                process.join()
            process.close()
        sender.close()
        receiver.close()
        archive.db.close()


def test_model_fingerprint_depends_on_contents_not_aliases_strides_or_unordered_layout():
    import copy
    from legowalkers_sim import admission

    original = physical_model_fixture({})
    structured = np.zeros(2, dtype=np.dtype([("index", np.int32), ("center", np.float64, (3,))], align=True))
    structured["index"] = [1, 2]
    structured["center"] = [[1, 2, 3], [4, 5, 6]]
    original.report = {"tags": {"shaft", "frame"}, "selection": {"left": 1, "right": 2},
                       "scalar": np.float32(.5), "frozen": frozenset(("a", "b")), "structured": structured}
    copied = copy.deepcopy(original)
    copied.build.parts = copy.deepcopy(copied.build.parts)
    copied.build.parts[0].transform = np.asfortranarray(copied.build.parts[0].transform)
    copied.report["structured"].view(np.uint8).reshape(2, -1)[:, 4:8] = 255
    copied.report = {"structured": copied.report["structured"],
                     "frozen": frozenset(("b", "a")), "scalar": np.float32(.5),
                     "selection": {"right": 2, "left": 1}, "tags": set(("frame", "shaft"))}
    assert copied.build.parts[0] is not copied.scene.units[0].bricks[0]
    assert admission._model(original) == admission._model(copied)


@pytest.mark.parametrize("change", ["mass", "vertex", "dtype", "shape", "enum"])
def test_real_model_mutations_remain_ineligible_after_preflight(tmp_path, monkeypatch, change):
    from dataclasses import replace
    from lego_technic_sim.physics.connection_ports import PortType
    from legowalkers_sim import admission

    archive, _, checked, options, _ = checked_motion_admission(
        tmp_path, monkeypatch, model_factory=physical_model_fixture)
    try:
        part = checked.build.parts[0]
        if change == "mass":
            checked.scene.units[0].mass += .1
        elif change == "vertex":
            part.triangles[0].v0[0] += .1
        elif change == "dtype":
            part.transform = part.transform.astype(np.float32)
        elif change == "shape":
            part.transform = part.transform.reshape(2, 8)
        else:
            part.ports[0] = replace(part.ports[0], port_type=PortType.ROUND_HOLE)
        with pytest.raises(AdapterError, match="Checked model .* changed"):
            admission.admit(archive, 1, checked, options)
        assert archive.counts() == {}
    finally:
        archive.db.close()


@pytest.mark.parametrize("unsupported", ["unknown", "cycle", "object-array"])
def test_model_fingerprint_rejects_unsupported_or_cyclic_physical_state(unsupported):
    from legowalkers_sim import admission

    checked = physical_model_fixture({})
    if unsupported == "object-array":
        checked.scene.gravity = np.array([object()], dtype=object)
    else:
        checked.build.parts[0].ports.append(object() if unsupported == "unknown" else checked.scene)
    with pytest.raises(AdapterError, match="Unsupported admission model|Cyclic admission model|Object-containing"):
        admission._model(checked)


@pytest.mark.parametrize("change", ["checked-model", "options", "candidate", "library", "screening-record", "protocol"])
def test_checked_admission_rejects_stale_evidence_without_spending_trials(tmp_path, monkeypatch, change):
    from dataclasses import replace
    from legowalkers_sim import admission

    archive, candidate, checked, options, capability = checked_motion_admission(tmp_path, monkeypatch)
    try:
        if change == "checked-model":
            checked.report["changed-after-check"] = True
        elif change == "options":
            options = replace(options, friction=2)
        elif change == "candidate":
            with (candidate / "program.json").open("a") as stream:
                stream.write("\n")
        elif change == "library":
            library = Path(capability.independent.exact.library)
            part = next((library / "parts").iterdir())
            part.write_text("0 Changed library content\n")
        elif change == "screening-record":
            with closing(sqlite3.connect(capability.independent.exact.database)) as db, db:
                db.execute("UPDATE assemblies SET report=?", ('{"status":"ready-for-dynamics"}',))
        else:
            from legowalkers_sim.evolution import canonical, identity
            changed = {**archive.protocol(), "changed-protocol": True}
            with archive.db:
                archive.db.execute("INSERT INTO protocols VALUES(?,?)", (identity(changed), canonical(changed)))
                archive.db.execute("UPDATE run SET protocol=?", (identity(changed),))
        with pytest.raises(AdapterError, match="changed|after independent|another construction"):
            if change in ("checked-model", "options"):
                admission.admit(archive, 1, checked, options)
            else:
                admission.require_admission(archive, 1, capability)
        assert archive.counts() == {}
        assert not archive.db.execute("SELECT 1 FROM sqlite_master WHERE name='simulation_attempts'").fetchone()
    finally:
        archive.db.close()


def test_ready_status_cannot_stand_in_for_owned_exact_load_evidence(tmp_path, monkeypatch):
    from legowalkers_sim import admission

    source, _ = native_fixture(tmp_path)
    candidate = source / "candidate-0"
    with pytest.raises(AdapterError, match="concrete exact load-only evidence"):
        admission._remember_exact(candidate, tmp_path, {"loadModel": True},
                                  tmp_path / "nonexistent.sqlite3", "forged",
                                  {"status": "ready-for-dynamics"}, "forged")


def test_admission_binds_payload_content_without_treating_profile_paths_as_physics(tmp_path, monkeypatch):
    from dataclasses import asdict, replace
    from legowalkers_sim import admission
    from legowalkers_sim.evolution import canonical, identity
    from legowalkers_sim.payload import load_profile

    archive, candidate, _, options, _ = checked_motion_admission(tmp_path, monkeypatch)
    try:
        frozen = {**archive.protocol(), "evaluation": asdict(options)}
        with archive.db:
            archive.db.execute("INSERT INTO protocols VALUES(?,?)", (identity(frozen), canonical(frozen)))
            archive.db.execute("UPDATE run SET protocol=?", (identity(frozen),))
        profile = tmp_path / "selected-profile.json"
        content = load_profile()
        write_json(profile, content)
        options = replace(options, payload_profile=str(profile))
        checked, _ = native_episode.prepare_native_candidate(candidate / "manifest.json", tmp_path, options)
        capability = admission.admit(archive, 1, checked, options)
        admission.require_admission(archive, 1, capability)
        content["components"]["8881"]["massKg"] += .001
        write_json(profile, content)
        checked, _ = native_episode.prepare_native_candidate(candidate / "manifest.json", tmp_path, options)
        with pytest.raises(AdapterError, match="payload content differs"):
            admission.admit(archive, 1, checked, options)
        assert archive.counts() == {}
    finally:
        archive.db.close()


def test_admission_checks_close_read_only_evidence_connections_on_success_and_rejection(tmp_path, monkeypatch):
    from legowalkers_sim import admission

    archive, _, _, _, capability = checked_motion_admission(tmp_path, monkeypatch)
    connect = sqlite3.connect
    connections = []

    def tracked_connection(*args, **kwargs):
        connection = connect(*args, **kwargs)
        connections.append(connection)
        return connection

    monkeypatch.setattr(admission.sqlite3, "connect", tracked_connection)
    try:
        admission.require_admission(archive, 1, capability)
        changed = connect(capability.independent.exact.database)
        try:
            with changed:
                changed.execute("UPDATE assemblies SET report=?", ('{"status":"ready-for-dynamics"}',))
        finally:
            changed.close()
        with pytest.raises(AdapterError, match="evidence changed"):
            admission.require_admission(archive, 1, capability)
        assert connections
        for connection in connections:
            with pytest.raises(sqlite3.ProgrammingError, match="closed"):
                connection.execute("SELECT 1")
    finally:
        archive.db.close()


def test_archive_reservation_requires_owned_admission_without_changing_trial_accounting(tmp_path, monkeypatch):
    import copy

    archive, _, _, _, capability = checked_motion_admission(tmp_path, monkeypatch)
    try:
        for value in (None, {"status": "ready"}, copy.copy(capability)):
            with pytest.raises(AdapterError, match="checked admission capability"):
                archive.reserve(1, admission=value)
            assert archive.counts() == {}
        trial = archive.reserve(1, admission=capability)
        assert archive.counts() == {"running": 1}
        with pytest.raises(sqlite3.IntegrityError):
            archive.reserve(1, admission=capability)
        assert archive.counts() == {"running": 1}
        archive.finish(trial, error="Test ends without simulation.", status="interrupted")
        archive.restart_trial(trial, 1)
        assert archive.counts() == {"running": 1}
    finally:
        archive.db.close()


def test_archive_attempt_reservation_and_promotion_retain_checked_admission(tmp_path, monkeypatch):
    from legowalkers_sim.evolution import now

    archive, candidate, _, _, capability = checked_motion_admission(tmp_path, monkeypatch, replacement=True)
    try:
        with archive.db:
            round_id = archive.db.execute(
                "INSERT INTO simulation_gate_rounds(full_budget,attempt_limit,created) VALUES(3,3,?)",
                (now(),)).lastrowid
        with pytest.raises(AdapterError, match="checked admission capability"):
            archive.start_attempt(1, round_id)
        assert archive.db.execute("SELECT COUNT(*) FROM simulation_attempts").fetchone()[0] == 0
        attempt = archive.start_attempt(1, round_id, admission=capability)
        assert archive.counts() == {}
        original = (candidate / "program.json").read_bytes()
        (candidate / "program.json").write_bytes(original + b"\n")
        with pytest.raises(AdapterError, match="changed"):
            archive.reserve(1, attempt=attempt, admission=capability)
        assert archive.counts() == {}
        (candidate / "program.json").write_bytes(original)
        trial = archive.reserve(1, attempt=attempt, admission=capability)
        assert archive.counts() == {"running": 1}
        row = archive.db.execute("SELECT trial,status FROM simulation_attempts WHERE id=?", (attempt,)).fetchone()
        assert tuple(row) == (trial, "promoted")
    finally:
        archive.db.close()


def test_construction_rejection_keeps_motion_source_without_spending_budget(tmp_path, monkeypatch):
    source, _, archive, _ = setup_discovery(tmp_path, monkeypatch)
    try:
        native_episode.stage_native(archive, source)
        original = dict(pending(archive))
        monkeypatch.setattr(Proposals, "build_native", lambda *args, **kwargs: {
            "generated": [], "rejected": [{"code": "no-route"}], "gates": []})
        assert motion_carry.ensure_pending(archive, pending(archive), Proposals(), tmp_path) is None
        assert dict(pending(archive)) == original and archive.counts() == {}
        assert archive.db.execute("SELECT status FROM births WHERE id=1").fetchone()[0] == "construction-rejected"
        result = json.loads((archive.directory / "motion-builds/000001/result.json").read_text())
        assert len(result["attempts"]) == 2 and result["dynamicTrials"] == 0
    finally:
        archive.db.close()


@pytest.mark.parametrize("effective,same_physical", [(False, False), (True, False), (True, True)])
def test_effective_duplicate_requests_are_carried_between_alternatives(tmp_path, monkeypatch, effective, same_physical):
    source, _, archive, _ = setup_discovery(tmp_path, monkeypatch)
    searched, seen = [], []
    monkeypatch.setattr(motion_carry, "_centering", lambda *args: (
        {"payload-battery": {"x": 0, "y": 0, "z": 0}}, None))

    def build(generator, parent, output, *, layers, placements, seen_requests, balance_model):
        output.mkdir()
        physical_id = str(1 if same_physical else layers) * 64
        request_id = f"{layers}-{placements is not None}" if effective else physical_id
        duplicate = physical_id in seen_requests
        seen.append(list(seen_requests))
        if not duplicate:
            searched.append(physical_id)
        return {"generated": [], "rejected": [], "gates": [{"diagnostics": [f"{layers} plate layers"]}],
                "motionFirst": {"requestId": request_id,
                                **({"effectiveRequestId": physical_id} if effective else {}),
                                "status": "duplicate-request" if duplicate else "productions-exhausted"}}

    monkeypatch.setattr(Proposals, "build_native", build)
    try:
        native_episode.stage_native(archive, source)
        assert motion_carry.ensure_pending(archive, pending(archive), Proposals(), tmp_path) is None
        outcome = json.loads((archive.directory / "motion-builds/000001/result.json").read_text())
        assert len(searched) == (1 if same_physical else 2) and len(outcome["attempts"]) == 4
        assert [entry["status"] for entry in outcome["attempts"]] == [
            "construction-rejected", "duplicate-request" if same_physical else "construction-rejected",
            "duplicate-request", "duplicate-request"]
        expected_ids = ["1"*64] if same_physical else ["1"*64, "2"*64]
        assert seen == [[], ["1"*64], expected_ids, expected_ids]
        if effective:
            assert [entry["requestId"] for entry in outcome["attempts"]] == [
                "1-True", "2-True", "1-False", "2-False"]
            assert [entry["effectiveRequestId"] for entry in outcome["attempts"]] == [
                str(1 if same_physical else layers) * 64 for layers in (1, 2, 1, 2)]
        assert [entry["gates"][0]["diagnostics"] for entry in outcome["attempts"]] == [
            [f"{layers} plate layers"] for layers in (1, 2, 1, 2)]
        assert archive.counts() == {}
    finally:
        archive.db.close()


def test_cli_effective_request_identity_preserves_physics_and_exact_provenance(tmp_path):
    dotnet = ROOT / ".tools/dotnet/dotnet"
    core = ROOT / "src/LegoWalkers.Core/bin/Debug/net10.0/LegoWalkers.Core.dll"
    if not dotnet.is_file() or not core.is_file():
        pytest.skip("Build the F# core to exercise CLI request identities.")
    cli_source = tmp_path / "Program.fsx"
    cli_source.write_text((ROOT / "src/LegoWalkers.Cli/Program.fs").read_text())
    script = tmp_path / "request-identities.fsx"
    script.write_text(
        f'#load {json.dumps(str(cli_source))}\n'
        f'let work = {json.dumps(str(tmp_path))}\n' + """
open System
open System.IO
open LegoWalkers
let unwrap value = value |> Result.defaultWith (Realization.json >> failwith)
let require value message = if not value then failwith message
let program,genome = JansenSeeds.walker 4
let screened = Realization.screen program 72 |> unwrap
let baseline = WalkerRealization.compile screened genome |> unwrap
let request layers =
    let source,gates = WalkerFootPlates.prepareWithLayers layers screened baseline.Genome |> unwrap
    {WalkerPackaging.rebuildRequestWithFeet true screened source with
        FootConstructionGates=gates;GroundClearance=Some WalkerMotionSpace.defaultGroundClearance}
let one,two = request 1,request 2
let oracle = "motion-first-build-awaiting-exact-admission-v1"
let effective request = Program.effectiveConstructionRequestId request oracle
let exact request = WalkerConstructionTheory.scope request oracle
let original = Realization.json two
require (one.Source=two.Source && one.FootConstructionGates<>two.FootConstructionGates) "Expected retained Jansen feet."
require (exact one<>exact two && effective one=effective two) "Display diagnostics changed search identity."
require (original=Realization.json two) "Identity normalization mutated provenance."
let normalized = {two with FootConstructionGates=two.FootConstructionGates |> List.map (fun gate -> {gate with Diagnostics=[]})}
require (effective two=exact normalized) "Effective identity escaped the current theory scope."
let changedGate change = {two with FootConstructionGates=two.FootConstructionGates |> List.map change}
let ground = two.GroundClearance.Value
let target = two.Targets.Head
let moved = {target with Placement={target.Placement with Position=Vec3.add target.Placement.Position (Vec3.create 20 0 0)}}
let changes = [
    {two with Source={two.Source with Speed=two.Source.Speed+1.0}}
    {two with Targets=moved::two.Targets.Tail}
    {two with GroundClearance=Some {ground with MinimumNonFootClearanceLdu=ground.MinimumNonFootClearanceLdu+1.0}}
    {two with GroundClearance=Some {ground with MaximumRollRadians=0.1}}
    {two with Drive={two.Drive with MotorClockScale=0.5}}
    changedGate (fun gate -> {gate with Gate="different-gate"})
    changedGate (fun gate -> {gate with Outcome="reject"})
    changedGate (fun gate -> {gate with Code="different-code"})]
require (changes |> List.forall (fun changed -> effective changed<>effective two)) "Physical or gate inputs collapsed."
require (Program.effectiveConstructionRequestId two (oracle+"/different-oracle")<>effective two) "Oracle scope collapsed."
let supportedProgram,supportedGenome = Walker1Seeds.walker 2
let supportedScreened = Realization.screen supportedProgram 72 |> unwrap
let supported layers =
    let source,gates = WalkerFootPlates.prepareWithLayers layers supportedScreened supportedGenome |> unwrap
    {WalkerPackaging.rebuildRequestWithFeet true supportedScreened source with FootConstructionGates=gates}
let supportedOne,supportedTwo = supported 1,supported 2
require (supportedOne.Source<>supportedTwo.Source && effective supportedOne<>effective supportedTwo)
    "Physically different sole stacks collapsed."
let parent = WalkerRealization.write (Path.Combine(work,"parent")) screened baseline
let run folder layers identity =
    let options = Map.ofList [
        "--parent",parent;"--output",Path.Combine(work,folder);"--foot-layers",string layers
        "--seen-requests",Realization.json [identity]]
    require (Program.buildWalker options=1) "Duplicate request unexpectedly exported a construction."
let stdout = Console.Out
try
    Console.SetOut TextWriter.Null
    run "effective" 2 (effective one)
    run "legacy" 1 (exact one)
finally Console.SetOut stdout
printfn "%s" (Realization.json {|exactOne=exact one;exactTwo=exact two;effective=effective one|})
""")
    result = subprocess.run(
        [str(dotnet), "fsi", "--exec", f"--reference:{core}", str(script)],
        cwd=ROOT, text=True, capture_output=True, timeout=60, check=False,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    identities = json.loads(result.stdout)
    for folder, exact in (("effective", identities["exactTwo"]), ("legacy", identities["exactOne"])):
        output = tmp_path / folder
        summary = json.loads((output / "candidates.json").read_text())
        request = json.loads((output / "request.json").read_text())
        state = json.loads((output / "construction-search.json").read_text())
        live = json.loads((output / "construction-live.json").read_text())
        assert summary["motionFirst"]["requestId"] == state["scope"] == exact
        assert summary["motionFirst"]["effectiveRequestId"] == live["effectiveRequestId"] == identities["effective"]
        assert live["status"] == "duplicate-request" and live["activity"]["phase"] == "stopped"
        assert summary["counts"]["realizationAttempts"] == summary["counts"]["rejected"] == state["visited"] == 0
        assert summary["counts"]["duplicates"] == 1 and not summary["generated"]
        assert request["footConstructionGates"][0] in summary["gates"]
        assert f"{2 if folder == 'effective' else 1} plate layer(s)" in request["footConstructionGates"][0]["diagnostics"][0]
        assert summary["rejected"][0]["code"] == "duplicate-effective-request"
        assert all(gate["code"] != "no-bounded-motion-first-construction" for gate in summary["gates"])
        events = json.loads((output / "construction-progress.json").read_text())["events"]
        assert events[-1]["status"] == "duplicate-request"


def test_historical_motion_is_queued_unchanged_then_imported_and_built_with_live_progress(tmp_path, monkeypatch):
    source, _ = native_fixture(tmp_path)
    manifest_path = source / "candidate-0/manifest.json"
    manifest = json.loads(manifest_path.read_text())
    manifest["simulator"]["revision"] = "0"*40
    write_json(manifest_path, manifest)
    original = manifest_path.read_bytes()
    base = protocol()
    mock_constructor(tmp_path, monkeypatch, base)
    archive = Archive(tmp_path / "deferred")
    archive.initialize(native_episode.native_protocol(base, source, discover=True, defer_construction=True), 1, 42, False)
    calls = []

    class Compiler(Proposals):
        def invoke(self, *args):
            calls.append(args[0])
            parent = (Path(args[args.index("--parent")+1]) if "--parent" in args
                      else Path(args[args.index("--program")+1]).parent)
            target = Path(args[args.index("--output")+1]) / "candidate-001"
            shutil.copytree(parent, target)
            current = json.loads((target / "manifest.json").read_text())
            current["simulator"]["revision"] = SIMULATOR_REVISION
            write_json(target / "manifest.json", current)
            if args[0] == "migrate-walker-legs":
                write_json(target.parent / "leg-family-conversion.json",
                           {"status": "no-matching-legs", "families": [], "unmatched": []})

        def build_native(self, parent, output, **kwargs):
            calls.append("build")
            assert archive.db.execute("SELECT stage FROM pipeline_events ORDER BY id DESC LIMIT 1").fetchone()[0] == "building"
            return super().build_native(parent, output, **kwargs)

    try:
        native_episode.stage_native(archive, source)
        assert calls == [] and archive.counts() == {}
        checked = SimpleNamespace(manifest=manifest)
        with pytest.raises(AdapterError, match="inherited hardware"):
            motion_carry.require_construction(archive, 1, checked)
        compiled = motion_carry.ensure_pending(archive, pending(archive), Compiler(), tmp_path)
        assert calls == ["realize-walker", "migrate-walker-legs", "build"]
        assert manifest_path.read_bytes() == original
        assert (archive.directory / "native-input/candidate-0/manifest.json").read_bytes() == original
        checked.manifest = load_manifest(archive.directory / compiled["batch"] / compiled["directory"] / "manifest.json")
        motion_carry.require_construction(archive, compiled["birth"], checked)
        assert archive.counts() == {}
    finally:
        archive.db.close()


def test_construction_timeout_is_recorded_without_spending_or_repeating_work(tmp_path, monkeypatch):
    source, _, archive, _ = setup_discovery(tmp_path, monkeypatch)
    calls = []

    def timeout(*args, **kwargs):
        calls.append(args)
        args[2].mkdir()
        (args[2] / "partial.txt").write_text("unfinished")
        raise subprocess.TimeoutExpired(["build-walker"], 600)

    monkeypatch.setattr(Proposals, "build_native", timeout)
    try:
        native_episode.stage_native(archive, source)
        assert motion_carry.ensure_pending(archive, pending(archive), Proposals(), tmp_path) is None
        result = json.loads((archive.directory / "motion-builds/000001/result.json").read_text())
        assert result["status"] == "construction-timeout" and result["dynamicTrials"] == 0
        assert (archive.directory / "motion-builds/000001/attempt-001/partial.txt").exists()
        assert archive.db.execute("SELECT status FROM births WHERE id=1").fetchone()[0] == "construction-rejected"
        assert motion_carry.ensure_pending(archive, pending(archive), Proposals(), tmp_path) is None
        assert len(calls) == 1 and archive.counts() == {}
    finally:
        archive.db.close()


@pytest.mark.parametrize("change", ["reference", "clock", "speed", "proof", "balance"])
def test_generator_rejects_changed_intent_control_or_missing_construction_proof(tmp_path, monkeypatch, change):
    source, _ = native_fixture(tmp_path)
    parent = source / "candidate-0"
    output = tmp_path / "build"
    program = {"id": "retained-motion"}
    (parent / "program.json").write_text(json.dumps({"program": program}))
    balance_file = tmp_path / "balance-model.json"
    balance_file.write_text('{"totalMassKg": 0.5}')
    solver = tmp_path / "z3"
    solver.write_bytes(b"solver fixture")
    solver.chmod(0o755)

    def run(*args, **kwargs):
        command = args[0]
        assert command[command.index("--constraint-solver")+1] == str(solver)
        summary = Proposals().build_native(parent, output)
        summary.update(parentGenotypeId=load_manifest(parent / "manifest.json")["motion"]["genotypeId"],
                       counts={"exported": 1, "dynamicTrials": 0},
                       motionFirst={"packagingVersion": motion_carry.POLICY["packagingVersion"],
                                    "theoryVersion": motion_carry.POLICY["theoryVersion"]})
        summary["rejected"] = []
        (output / "candidates.json").write_text(json.dumps(summary))
        request = {"reference": {} if change == "reference" else program,
                   "drive": {"motorClockScale": 5 if change == "clock" else 1},
                   "groundClearance": {"minimumNonFootClearanceLdu": 8}}
        (output / "request.json").write_text(json.dumps(request))
        candidate = output / "candidate-001"
        for name in ("ground-plan.json", "construction-proof.json"):
            if change != "proof":
                (candidate / name).write_text("{}")
        if change == "speed":
            genome = json.loads((candidate / "realization.json").read_text())
            genome["speed"] = -genome["speed"]
            (candidate / "realization.json").write_text(json.dumps(genome))
        return SimpleNamespace(returncode=0)

    monkeypatch.setattr("legowalkers_sim.evolution.subprocess.run", run)
    with pytest.raises(AdapterError, match="reference intent|electrical control|construction proof|balance estimate"):
        Generator(Path("dotnet"), tmp_path / "generator.dll").build_native(
            parent, output, balance_model=balance_file if change == "balance" else None)
