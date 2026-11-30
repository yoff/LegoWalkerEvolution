from copy import deepcopy
import hashlib
import ast
import json
from pathlib import Path
import shutil
from types import SimpleNamespace

import pytest

from legowalkers_sim import discovery, native_episode, upgrades
from legowalkers_sim import observations
from legowalkers_sim.archive_read import definition
from legowalkers_sim.bridge import AdapterError, library_fingerprint, load_manifest, write_json
from legowalkers_sim.evaluation import EvaluationOptions
from legowalkers_sim.evolution import Archive
from legowalkers_sim.gallery import publish
from legowalkers_sim.observations import PHYSICS_SOURCES, evaluation_signature, reuse_observations
from test_evolution import protocol, result
from test_native_discovery import Proposals, mock_constructor
from test_native_episode import historical_native_protocol, native_fixture
from test_scientific_identity import (
    installed_runtime, runtime_protocol, scientific_protocol, ROOT as SCIENTIFIC_ROOT,
)
from legowalkers_sim.scientific_identity import (
    RUNTIME_FIELD, scientific_runtime_sources, verify_scientific_snapshot,
)


def physics_protocol():
    return {**protocol(), "simulatorRevision": "pinned", "partsDependencySha256": "same-library",
            "versions": {"mujoco": "3.2.7"}, "evaluation": {"duration": 20}, "controller": "same-controller",
            "sourceSha256": {f"simulator/legowalkers_sim/{name}": name for name in PHYSICS_SOURCES}}

def measured_compatibility(library, manifest):
    for directory in ("parts", "p"):
        (library / directory).mkdir(exist_ok=True)
    primitive = library / "p/observation-primitive.dat"
    if not primitive.exists():
        primitive.write_text("0 observation primitive\n")
    for part in manifest["parts"]:
        path = library / "parts" / part["part"]
        if not path.exists():
            path.write_text("0 observation part\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 observation-primitive.dat\n")
    return {"ldrawSha256": manifest["ldrawSha256"],
            "partsDependencySha256": library_fingerprint(library, [part["part"] for part in manifest["parts"]])}


def measured_founder(tmp_path, *, base=None, simulation_gate=None, part_proof=True):
    source, data = native_fixture(tmp_path)
    archive = Archive(tmp_path / "old-archive")
    archive.initialize(native_episode.native_protocol(physics_protocol() if base is None else base, source), 1, 42, False)
    native_episode.stage_native(archive, source)
    birth = archive.db.execute("SELECT id FROM births").fetchone()[0]
    trial = archive.reserve(birth)
    measured = result(qualified=True)
    measured["compatibility"] = measured_compatibility(tmp_path, data)
    if simulation_gate is not None:
        measured["simulationGate"] = simulation_gate
    if not part_proof:
        del measured["compatibility"]["partsDependencySha256"]
    if simulation_gate is not None and simulation_gate.get("status") == "rejected":
        # Reproduce malformed historical storage without using today's completion validator.
        with archive.db:
            archive.db.execute("UPDATE evaluations SET status='complete',result=?,completed='historical' WHERE id=?",
                               (json.dumps(measured), trial))
    else:
        archive.finish(trial, measured)
    write_json(archive.directory / "evaluations/0001/result.json", measured)
    directory = archive.directory
    archive.db.close()
    return source, directory


def frozen_scientific_fixture(directory, protocol):
    for name in scientific_runtime_sources(protocol):
        destination = directory / "protocol-source" / name
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(SCIENTIFIC_ROOT / name, destination)


@pytest.fixture
def scientific_upgrade(tmp_path, installed_runtime):
    source, manifest = native_fixture(tmp_path)
    original = runtime_protocol()
    original["sourceSha256"].update(scientific_runtime_sources(original))
    original = historical_native_protocol(original, source, discover=True)
    old, latest = tmp_path / "old-science", tmp_path / "latest-science"
    for directory in (old, latest):
        archive = Archive(directory)
        try:
            archive.initialize(original, int(directory == old), 42, False)
            native_episode.stage_native(archive, source)
            if directory == old:
                birth = archive.db.execute("SELECT id FROM births").fetchone()[0]
                measured = result(qualified=True)
                measured["compatibility"] = measured_compatibility(tmp_path, manifest)
                archive.finish(archive.reserve(birth), measured)
                write_json(directory / "evaluations/0001/result.json", measured)
            frozen_scientific_fixture(directory, original)
        finally:
            archive.db.close()
    metadata = installed_runtime.root / "leaf/leaf-1.dist-info/METADATA"
    metadata.write_text(metadata.read_text().replace("Version: 1", "Version: 2"))
    (installed_runtime.root / "leaf/leaf/native.so").write_bytes(b"legitimate upgraded runtime binary")
    current = runtime_protocol()
    current["sourceSha256"].update(scientific_runtime_sources(current))
    return SimpleNamespace(old=old, latest=latest, original=original, current=current,
                           library=tmp_path, source=source)


def test_v2_upgrade_retains_historical_genotypes_without_reusing_changed_runtime_fitness(
        scientific_upgrade, tmp_path):
    fixture = scientific_upgrade
    verify_scientific_snapshot(fixture.original, fixture.old / "protocol-source")
    assert observations.historically_comparable(
        fixture.old, fixture.original, target_source=fixture.latest)
    with pytest.raises(AdapterError, match="runtime package evidence changed"):
        observations.reusable(fixture.old, fixture.original, target_source=fixture.latest)
    assert not observations.compatible_evaluation(
        fixture.original, fixture.current, fixture.old)

    target, seeds = upgrades.prepare(
        fixture.latest, sources=[fixture.old, fixture.latest], target=tmp_path / "upgraded")
    parents = json.loads((target / "upgrade.json").read_text())["parents"]
    assert len(parents) == 1
    assert parents[0]["sourceArchive"] == str(fixture.old)
    assert parents[0]["historicalMeasurement"]
    selected = historical_native_protocol(
        fixture.current, seeds, discover=True, reuse_archives=[fixture.old])
    assert observations.observation_sources([fixture.old, fixture.latest], selected, target=target) == []

    archive = Archive(target)
    try:
        archive.initialize(selected, 0, 42, False)
        native_episode.stage_native(archive, seeds)
        frozen_scientific_fixture(target, selected)
        with pytest.raises(AdapterError, match="different physics or evaluation conditions"):
            reuse_observations(archive, fixture.library)
        assert archive.db.execute("SELECT count(*) FROM evaluations").fetchone()[0] == 0
        assert archive.db.execute("SELECT count(*) FROM reused_evaluations").fetchone()[0] == 0
        assert archive.db.execute("SELECT budget FROM run").fetchone()[0] == 0
    finally:
        archive.db.close()


def test_v2_reuses_complete_measurements_when_the_live_runtime_still_matches(
        scientific_upgrade, tmp_path):
    root = tmp_path / "matching-runtime"
    root.mkdir()
    source, old = measured_founder(root, base=scientific_upgrade.current)
    frozen_scientific_fixture(old, definition(old))
    selected = historical_native_protocol(
        scientific_upgrade.current, source, discover=True, reuse_archives=[old])
    assert observations.observation_sources([old], selected) == [str(old)]
    archive = Archive(tmp_path / "matching-target")
    try:
        archive.initialize(selected, 0, 42, False)
        native_episode.stage_native(archive, source)
        frozen_scientific_fixture(archive.directory, selected)
        reuse_observations(archive, root)
        assert archive.db.execute("SELECT count(*) FROM evaluations").fetchone()[0] == 0
        assert archive.db.execute("SELECT count(*) FROM reused_evaluations").fetchone()[0] == 1
        assert archive.db.execute("SELECT budget FROM run").fetchone()[0] == 0
    finally:
        archive.db.close()


@pytest.mark.parametrize("damage", ["older-source", "older-asset", "latest-asset", "claim-closure"])
def test_historical_seed_retention_rejects_malformed_or_tampered_frozen_science(
        scientific_upgrade, tmp_path, damage):
    fixture = scientific_upgrade
    if damage == "claim-closure":
        malformed = deepcopy(fixture.original)
        del malformed[RUNTIME_FIELD]["distributions"]["leaf"]
        directory = tmp_path / "malformed-science"
        archive = Archive(directory)
        try:
            archive.initialize(malformed, 0, 42, False)
            native_episode.stage_native(archive, fixture.source)
        finally:
            archive.db.close()
        shutil.copytree(fixture.old / "protocol-source", directory / "protocol-source")
        fixture.old = directory
    else:
        directory = fixture.latest if damage == "latest-asset" else fixture.old
        package = directory / "protocol-source/simulator/legowalkers_sim"
        if damage == "older-source":
            path = package / "motor.py"
            path.write_text(path.read_text() + "\n# tampered historical science\n")
        else:
            (package / "workbench.html").unlink()
    target = tmp_path / "rejected-upgrade"
    with pytest.raises(AdapterError, match="[Ss]cientific|runtime"):
        upgrades.prepare(fixture.latest, sources=[fixture.old, fixture.latest], target=target)
    assert not target.exists()
    if damage != "latest-asset":
        with pytest.raises(AdapterError, match="[Ss]cientific|runtime"):
            observations.compatible_evaluation(
                definition(fixture.old), fixture.current, fixture.old)


def test_search_changes_preserve_evaluation_identity_but_physics_changes_do_not():
    old = physics_protocol()
    changed = {**old, "nativeDiscovery": {"new": "operators"},
               "sourceSha256": {**old["sourceSha256"], "src/LegoWalkers.Core/WalkerEvolution.fs": "different"}}
    assert evaluation_signature(old) == evaluation_signature(changed)
    assert evaluation_signature(old) == evaluation_signature({**old, "partsDependencySha256": "catalogue-with-L"})
    assert evaluation_signature(old) == evaluation_signature({**old, "evaluation": {**old["evaluation"], "short_gate": 2}})
    assert evaluation_signature(old) != evaluation_signature({**old, "evaluation": {"duration": 21}})
    with pytest.raises(AdapterError, match="complete evaluation protocol"):
        evaluation_signature(protocol())


def test_fixed_forward_convention_invalidates_legacy_reuse_and_binds_its_implementation_even_without_cycles():
    legacy = physics_protocol()
    name = "simulator/legowalkers_sim/cycles.py"
    current = {**legacy,
               "qualification": {**legacy["qualification"], "forwardConvention": "fixed-world-x-forward-v1"},
               "sourceSha256": {**legacy["sourceSha256"], name: "original"}}
    assert evaluation_signature(legacy) != evaluation_signature(current)
    assert evaluation_signature(current) != evaluation_signature({
        **current, "sourceSha256": {**current["sourceSha256"], name: "changed"}})
    with pytest.raises(AdapterError, match="physics implementation fingerprints"):
        evaluation_signature({**current, "sourceSha256": legacy["sourceSha256"]})


def test_named_qualification_kernel_requires_its_fingerprint_and_cannot_reuse_different_policy():
    old = physics_protocol()
    name = "simulator/legowalkers_sim/qualification.py"
    current = {**old, "qualification": {**old["qualification"], "policyVersion": "walking-qualification-v1"},
               "sourceSha256": {**old["sourceSha256"], name: "original"}}
    assert evaluation_signature(old) != evaluation_signature(current)
    assert evaluation_signature(current) != evaluation_signature({
        **current, "sourceSha256": {**current["sourceSha256"], name: "changed"}})
    assert evaluation_signature(current) != evaluation_signature({
        **current, "qualification": {**current["qualification"], "policyVersion": "different"}})
    with pytest.raises(AdapterError, match="physics implementation fingerprints"):
        evaluation_signature({**current, "sourceSha256": old["sourceSha256"]})


def test_legacy_scientific_signature_remains_frozen_even_with_new_dependency_fingerprints():
    legacy = {
        "simulatorRevision": "pinned", "versions": {"mujoco": "3.2.7"},
        "evaluation": {"duration": 20}, "payloadProfile": {"mass": 1},
        "qualification": {"feet": "designated"}, "controller": "fixed",
        "sourceSha256": {f"simulator/legowalkers_sim/{name}": name for name in PHYSICS_SOURCES},
    }
    expected = "8930ec1cb0ad4db2c1fc01a2fd899bfa197fd5896309c4fe8ce064b7e241be08"
    assert evaluation_signature(legacy) == expected
    legacy["sourceSha256"]["simulator/legowalkers_sim/joint_tree.py"] = "changed"
    assert evaluation_signature(legacy) == expected


@pytest.mark.parametrize("target_mode", ["workspace", "frozen"])
@pytest.mark.parametrize("damage", ["none", "source-changed", "target-changed",
                                   "source-missing", "target-missing"])
def test_explicit_science_verifies_entire_snapshots_even_for_equal_signatures(
        tmp_path, monkeypatch, target_mode, damage):
    original, target = scientific_protocol(), scientific_protocol()
    source, target_archive = tmp_path / "source", tmp_path / "target"
    target_root = target_archive / "protocol-source" if target_mode == "frozen" else target_archive
    for root in (source / "protocol-source", target_root):
        for name in original["scientificCompatibility"]["sources"]:
            destination = root / name
            destination.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(SCIENTIFIC_ROOT / name, destination)
    damaged_root = source / "protocol-source" if damage.startswith("source") else target_root
    path = damaged_root / "simulator/legowalkers_sim/joint_tree.py"
    if damage.endswith("changed"):
        path.write_text(path.read_text() + "\n# changed frozen physics\n")
    elif damage.endswith("missing"):
        path.unlink()
    monkeypatch.setattr(observations, "ROOT", target_root)
    options = {"target_source": target_archive if target_mode == "frozen" else None}
    if damage == "none":
        assert observations.compatible_evaluation(original, target, source, **options)
    else:
        with pytest.raises(AdapterError, match="[Ss]cientific-source snapshot"):
            observations.compatible_evaluation(original, target, source, **options)


def test_explicit_science_never_promotes_legacy_evidence_or_uses_ast_equivalence(tmp_path):
    original, target = scientific_protocol(), scientific_protocol()
    legacy = {key: value for key, value in original.items() if key != "scientificCompatibility"}
    assert not observations.compatible_evaluation(legacy, target, tmp_path)
    assert not observations.compatible_evaluation(original, legacy, tmp_path)
    assert evaluation_signature(original) != evaluation_signature(legacy)
    target["scientificCompatibility"]["sources"].pop()
    with pytest.raises(AdapterError, match="compatibility manifest"):
        evaluation_signature(target)


def test_explicit_science_rejects_changed_code_even_when_only_comments_differ(tmp_path, monkeypatch):
    original, target = scientific_protocol(), scientific_protocol()
    source = tmp_path / "source"
    target_root = tmp_path / "target"
    for root in (source / "protocol-source", target_root):
        for name in original["scientificCompatibility"]["sources"]:
            destination = root / name
            destination.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(SCIENTIFIC_ROOT / name, destination)
    name = "simulator/legowalkers_sim/evaluation.py"
    path = target_root / name
    path.write_text(path.read_text() + "\n# even source-equivalent edits need a new identity\n")
    target["sourceSha256"][name] = hashlib.sha256(path.read_bytes()).hexdigest()
    monkeypatch.setattr(observations, "ROOT", target_root)
    assert not observations.compatible_evaluation(original, target, source)


def test_new_protocol_registration_freezes_the_scientific_contract(tmp_path, monkeypatch):
    from legowalkers_sim import evolution
    from legowalkers_sim.motion_carry import POLICY
    from legowalkers_sim.scientific_identity import scientific_contract, verify_scientific_sources

    for name in ("LegoWalkers.Cli.dll", "LegoWalkers.Core.dll", "z3"):
        path = tmp_path / name
        path.write_bytes(b"fixture")
        if name == "z3":
            path.chmod(0o755)
    generator = SimpleNamespace(command=["dotnet", str(tmp_path / "LegoWalkers.Cli.dll")],
                                invoke=lambda command: json.dumps(POLICY)
                                if command == "construction-policy" else "3001.dat")
    monkeypatch.setattr(evolution, "library_fingerprint", lambda *args: "fixture")
    definition = evolution.protocol_definition(generator, tmp_path, EvaluationOptions(), {})
    assert definition["scientificCompatibility"] == scientific_contract(version=2, source_revision=2)
    verify_scientific_sources(definition, SCIENTIFIC_ROOT)
    assert evaluation_signature(definition)


def test_floor_contact_settings_and_timestep_have_distinct_evaluation_identities():
    from dataclasses import asdict, replace
    options = EvaluationOptions(timestep=.0005, floor_contact_time_constant=.002)
    baseline = {**physics_protocol(), "evaluation": asdict(options)}
    for changed in (replace(options, floor_contact_time_constant=.004),
                    replace(options, timestep=.00025),
                    replace(options, floor_contact_time_constant=None)):
        assert evaluation_signature(baseline) != evaluation_signature({
            **baseline, "evaluation": asdict(changed)})


@pytest.mark.parametrize("change", ["none", "physics", "cache", "guard", "cleanup", "default",
                                  "source-snapshot", "target-snapshot"])
@pytest.mark.parametrize("target_mode", ["workspace", "frozen"])
def test_optional_parser_cache_proof_is_exact_and_preserves_snapshot_verification(tmp_path, monkeypatch, change, target_mode):
    current = (Path(observations.__file__).with_name("bridge.py")).read_text()
    legacy_check = ast.parse('''
def check(path: Path, library: Path) -> CheckedModel:
    path, library = path.resolve(), library.expanduser().resolve()
    manifest = load_manifest(path)
    fingerprint = library_fingerprint(library, [part["part"] for part in manifest["parts"]])
    distribution = importlib.metadata.distribution("lego-technic-sim")
    direct = distribution.read_text("direct_url.json")
    source = json.loads(direct) if direct else {}
    installed_revision = source.get("vcs_info", {}).get("commit_id")
    if installed_revision and installed_revision != SIMULATOR_REVISION:
        raise AdapterError(f"Installed simulator revision {installed_revision} differs from {SIMULATOR_REVISION}.")
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        build = LDrawParser(parts_dir=library).parse_build(path.parent / manifest["modelFile"])
        scene = build_units_and_joints(build)
    if caught:
        raise AdapterError("Simulator warnings: " + "; ".join(str(item.message) for item in caught))
    bodies, joints = compare_scene(manifest, build, scene)
    report = {
        "schemaVersion": 1, "status": "compatible", "modelKind": manifest["modelKind"],
        "ldrawSha256": manifest["ldrawSha256"], "partsDependencySha256": fingerprint,
        "simulatorRevision": installed_revision,
        "expectedSimulatorRevision": SIMULATOR_REVISION,
        "parts": len(build.parts), "bodies": len(scene.units), "joints": len(scene.joints),
        "gearMeshes": len(scene.gears), "motors": len(scene.motors),
        "bodyIndices": bodies, "jointIndices": joints,
        "warnings": manifest["warnings"] + [
            "Upstream compatibility units exclude connectors; evaluation reattaches their geometry/mass.",
            *([] if installed_revision else ["Installed simulator revision cannot be verified from package metadata."]),
        ],
    }
    return CheckedModel(manifest, scene, bodies, joints, report, build)
''').body[0]
    legacy_tree = ast.parse(current)
    legacy_tree.body = [
        legacy_check if isinstance(node, ast.FunctionDef) and node.name == "check" else node
        for node in legacy_tree.body
        if not (isinstance(node, ast.ClassDef) and node.name == "PartParserCache")
    ]
    legacy = ast.unparse(legacy_tree)
    replacements = {
        "physics": ("bodies, joints = compare_scene(manifest, build, scene)",
                    "bodies, joints = different_scene(manifest, build, scene)"),
        "cache": ("self._dependencies.update(dependencies)", "self._dependencies.clear()"),
        "guard": ("if parser_cache is None else", "if True else"),
        "cleanup": ("if not parsed and parser_cache is not None:", "if False:"),
        "default": ("parser_cache: PartParserCache | None = None",
                    "parser_cache: PartParserCache | None = PartParserCache()"),
    }
    if change in replacements:
        old, new = replacements[change]
        assert old in current
        current = current.replace(old, new)
    original, target = physics_protocol(), physics_protocol()
    name = "simulator/legowalkers_sim/bridge.py"
    source, target_archive = tmp_path / "old", tmp_path / "current"
    target_root = target_archive / "protocol-source" if target_mode == "frozen" else target_archive
    old_path, new_path = source / "protocol-source" / name, target_root / name
    old_path.parent.mkdir(parents=True)
    new_path.parent.mkdir(parents=True)
    old_path.write_text(legacy + ("\n# altered frozen source\n" if change == "source-snapshot" else ""))
    new_path.write_text(current + ("\n# altered target source\n" if change == "target-snapshot" else ""))
    original["sourceSha256"][name] = hashlib.sha256(legacy.encode()).hexdigest()
    target["sourceSha256"][name] = hashlib.sha256(current.encode()).hexdigest()
    monkeypatch.setattr(observations, "ROOT", tmp_path / "unrelated-working-tree" if target_mode == "frozen" else target_root)
    options = {"target_source": target_archive if target_mode == "frozen" else None}
    if change.endswith("-snapshot"):
        with pytest.raises(AdapterError, match="Physics-source snapshot changed: .*bridge.py"):
            observations.compatible_evaluation(original, target, source, **options)
    else:
        assert observations.compatible_evaluation(original, target, source, **options) is (change == "none")


@pytest.mark.parametrize("change", ["none", "physics", "guard", "schema", "opted-in", "snapshot"])
def test_support_upgrade_proof_applies_only_to_identical_legacy_manifests(tmp_path, monkeypatch, change):
    current = Path(observations.__file__).parent
    original = physics_protocol()
    target = physics_protocol()
    source = tmp_path / "old"
    target_root = tmp_path / "new"
    for filename in ("ground.py", "schema.py"):
        name = "simulator/legowalkers_sim/" + filename
        text = (current / filename).read_text()
        old = ast.unparse(observations._WithoutOptionalSupport().visit(ast.parse(text)))
        if change == "physics" and filename == "ground.py":
            text = text.replace("if distance > 0:", "if distance > .001:")
        if change == "guard" and filename == "ground.py":
            text = text.replace('if any("contactShape" in foot for foot in manifest.get("motion", {}).get("logicalFeet", [])):', "if True:")
        if change == "schema" and filename == "schema.py":
            text = text.replace('"maximum": .004', '"maximum": .005')
        path = source / "protocol-source" / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(old)
        path = target_root / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text + ("\n# changed after freezing\n" if change == "snapshot" else ""))
        original["sourceSha256"][name] = hashlib.sha256(old.encode()).hexdigest()
        target["sourceSha256"][name] = hashlib.sha256(text.encode()).hexdigest()
    name = "simulator/legowalkers_sim/support_surfaces.py"
    text = (current / "support_surfaces.py").read_bytes()
    (target_root / name).write_bytes(text)
    target["sourceSha256"][name] = hashlib.sha256(text).hexdigest()
    monkeypatch.setattr(observations, "ROOT", target_root)
    manifest = {"motion": {"logicalFeet": [{"contactShape": "rectangle"} if change == "opted-in" else {}]}}
    if change == "snapshot":
        with pytest.raises(AdapterError, match="snapshot changed"):
            observations.compatible_evaluation(original, target, source, manifest=manifest)
    else:
        assert observations.compatible_evaluation(original, target, source, manifest=manifest) is (change == "none")
    assert not observations.compatible_evaluation(original, target, source)


@pytest.mark.parametrize("change", ["none", "physics", "observer", "snapshot", "partial"])
def test_gate_only_upgrade_reuses_full_measurements_but_requires_exact_physics_proof(tmp_path, monkeypatch, change):
    legacy = """def evaluate(output, options):
    settle_steps = 1000
    steps = 20000
    for step in range(steps):
        physics_step()
    return score()
"""
    gated = """from .simulation_gate import SimulationPrefixGate, validate_short_gate
from copy import deepcopy
def evaluate(output, options):
    settle_steps = 1000
    steps = 20000
    gate = SimulationPrefixGate(output, options.short_gate, options.timestep, settle_steps, steps)
    if gate.active:
        gate.observe(0, float(data.time), max_tilt, max_closure, deepcopy(penetrations), deepcopy(ground_contacts.report()), frames)
    for step in range(steps):
        physics_step()
        if gate.active:
            gate.observe(step + 1, float(data.time), max_tilt, max_closure, deepcopy(penetrations), deepcopy(ground_contacts.report()), frames)
    if options.short_gate:
        result["simulationGate"] = gate.report
    return score()
"""
    if change == "physics":
        gated = gated.replace("physics_step()", "different_physics()")
    elif change == "observer":
        gated = gated.replace("gate.observe(step + 1,", "gate.observe(step + 2,")
    name = "simulator/legowalkers_sim/evaluation.py"
    old_protocol = physics_protocol()
    old_protocol["sourceSha256"][name] = hashlib.sha256(legacy.encode()).hexdigest()
    source, old = measured_founder(
        tmp_path, base=old_protocol,
        simulation_gate={"status": "rejected"} if change == "partial" else None)
    snapshot = old / "protocol-source" / name
    snapshot.parent.mkdir(parents=True)
    snapshot.write_text(legacy + ("\n# changed after freezing\n" if change == "snapshot" else ""))
    current = tmp_path / "new-source"
    path = current / name
    path.parent.mkdir(parents=True)
    path.write_text(gated)
    monkeypatch.setattr(observations, "ROOT", current)
    target = {**old_protocol,
              "evaluation": {**old_protocol["evaluation"], "short_gate": 2},
              "sourceSha256": {**old_protocol["sourceSha256"], name: hashlib.sha256(gated.encode()).hexdigest()}}
    before = (old / "evaluations/0001/result.json").read_bytes()
    archive = Archive(tmp_path / "gated-archive")
    archive.initialize(native_episode.native_protocol(target, source, discover=True, reuse_archives=[old]), 0, 42, False)
    try:
        native_episode.stage_native(archive, source)
        if change == "none":
            reuse_observations(archive, tmp_path)
            assert archive.best()["reused"] == 1
            assert discovery._pending(archive) is None
            assert json.loads((archive.directory / "observations/0001/result.json").read_text()) == json.loads(before)
        else:
            message = ("snapshot changed" if change == "snapshot" else
                       "not a complete reusable measurement" if change == "partial" else "different physics")
            with pytest.raises(AdapterError, match=message):
                reuse_observations(archive, tmp_path)
            assert not archive.outcomes()
        assert archive.counts() == {}
        assert (old / "evaluations/0001/result.json").read_bytes() == before
    finally:
        archive.db.close()


def test_existing_measurement_is_visible_and_selectable_without_spending_a_new_trial(tmp_path):
    source, old = measured_founder(tmp_path)
    archive = Archive(tmp_path / "new-archive")
    archive.initialize(native_episode.native_protocol(physics_protocol(), source, discover=True, reuse_archives=[old]), 4, 42, False)
    try:
        native_episode.stage_native(archive, source)
        reuse_observations(archive, tmp_path)
        assert archive.counts() == {} and archive.best()["reused"] == 1
        assert discovery._pending(archive) is None
        assert archive.db.execute("SELECT count(*) FROM reused_evaluations").fetchone()[0] == 1
        reuse_observations(archive, tmp_path)
        assert archive.db.execute("SELECT count(*) FROM reused_evaluations").fetchone()[0] == 1
        publish(archive)
        page = (archive.directory / "index.html").read_text()
        assert "reused observations / zero new trials" in page
        assert "observations/0001/provenance.json" in page
        assert "Reused observation (no new trial)" in (archive.directory / "history/0001.html").read_text()
        assert (archive.directory / "observations/0001/source-protocol.json").exists()
    finally:
        archive.db.close()

def test_unused_catalogue_extension_reuses_the_original_score_with_used_part_provenance(tmp_path, monkeypatch):
    source, old = measured_founder(tmp_path)
    original_result = (old / "evaluations/0001/result.json").read_bytes()
    (tmp_path / "parts/32526.dat").write_text("0 newly available, unused molded L\n")
    base = {**physics_protocol(), "partsDependencySha256": "catalogue-with-L"}
    archive = Archive(tmp_path / "new-archive")
    archive.initialize(native_episode.native_protocol(base, source, discover=True, reuse_archives=[old]), 0, 42, False)
    try:
        native_episode.stage_native(archive, source)
        monkeypatch.chdir(tmp_path)
        reuse_observations(archive, Path("."))
        assert archive.counts() == {} and archive.best()["reused"] == 1
        assert discovery._pending(archive) is None
        assert json.loads((archive.directory / "observations/0001/result.json").read_text()) == json.loads(original_result)
        provenance = json.loads((archive.directory / "observations/0001/provenance.json").read_text())
        measured = json.loads(original_result)
        assert provenance["partsDependencySha256"] == measured["compatibility"]["partsDependencySha256"]
        assert provenance["newDynamicTrials"] == 0
        assert (old / "evaluations/0001/result.json").read_bytes() == original_result
    finally:
        archive.db.close()


@pytest.mark.parametrize("change", ["part", "subpart", "missing-proof", "missing-file"])
def test_used_part_dependencies_must_match_even_when_catalogue_fingerprint_is_unchanged(tmp_path, change):
    source, old = measured_founder(tmp_path, part_proof=change != "missing-proof")
    if change in ("part", "missing-file"):
        manifest = load_manifest(source / "candidate-0/manifest.json")
        path = tmp_path / "parts" / manifest["parts"][0]["part"]
        if change == "part":
            path.write_text(path.read_text() + "0 changed used part\n")
        else:
            path.unlink()
    elif change == "subpart":
        (tmp_path / "p/observation-primitive.dat").write_text("0 changed recursive dependency\n")
    archive = Archive(tmp_path / "new-archive")
    archive.initialize(native_episode.native_protocol(physics_protocol(), source, discover=True, reuse_archives=[old]), 0, 42, False)
    try:
        native_episode.stage_native(archive, source)
        with pytest.raises(AdapterError, match="recursive part dependencies|Missing LDraw dependency"):
            reuse_observations(archive, tmp_path)
        assert archive.counts() == {} and not archive.outcomes()
        assert not (archive.directory / "observations/0001/provenance.json").exists()
    finally:
        archive.db.close()


@pytest.mark.parametrize("change", ["physics", "manifest"])
def test_incompatible_observations_are_rejected_before_new_trials(tmp_path, change):
    source, old = measured_founder(tmp_path)
    base = physics_protocol()
    if change == "physics":
        base["evaluation"]["duration"] = 21
    archive = Archive(tmp_path / "new-archive")
    archive.initialize(native_episode.native_protocol(base, source, discover=True, reuse_archives=[old]), 4, 42, False)
    try:
        native_episode.stage_native(archive, source)
        if change == "manifest":
            candidate = next((archive.directory / "designs").iterdir()) / "candidate/manifest.json"
            data = json.loads(candidate.read_text())
            data["genome"]["speed"] = data["expected"]["drives"][0]["speed"] = -3
            candidate.write_text(json.dumps(data))
        with pytest.raises(AdapterError, match="different physics|identical complete"):
            reuse_observations(archive, tmp_path)
        assert archive.counts() == {} and not archive.outcomes()
    finally:
        archive.db.close()


def test_four_new_trials_are_balanced_across_both_neighborhoods_with_a_reused_founder(tmp_path, monkeypatch):
    from legowalkers_sim import admission
    from test_native_episode import seal_fixture_preflight

    monkeypatch.setattr(admission, "_seal_preflight", seal_fixture_preflight)
    source, old = measured_founder(tmp_path)
    second = tmp_path / "second"
    second.mkdir()
    other, data = native_fixture(second, feet=2)
    entry = json.loads((other / "candidates.json").read_text())
    data["motion"]["genotypeId"] = entry["generated"][0]["genotypeId"] = "1"*64
    data["motion"]["assemblyId"] = entry["generated"][0]["assemblyId"] = "2"*64
    (other / "candidate-0/manifest.json").write_text(json.dumps(data))
    (other / "candidates.json").write_text(json.dumps(entry))
    pool = tmp_path / "pool"
    pool.mkdir()
    shutil.copytree(source, pool / "four-bar")
    shutil.copytree(other, pool / "walker1")
    write_json(pool / "seeds.json", {"schemaVersion": 1, "batches": ["four-bar", "walker1"]})
    archive = Archive(tmp_path / "search")
    base = physics_protocol()
    mock_constructor(tmp_path, monkeypatch, base)
    archive.initialize(native_episode.native_protocol(base, pool, discover=True, reuse_archives=[old]), 4, 42, False)
    calls = []
    def screen(batch, output, library, **kwargs):
        summary, _ = native_episode._queue(batch)
        return {"counts": {"reconstructionAttempts": 1}, "results": [
            {"candidate": str(batch / e["directory"]), "status": "ready-for-dynamics"} for e in summary["generated"]]}
    def evaluate(checked, output, options):
        calls.append(checked.manifest["motion"]["genotypeId"])
        return result(qualified=True, speed=.001+len(calls)*.001)
    monkeypatch.setattr(discovery, "screen_batch", screen)
    monkeypatch.setattr(native_episode, "check", lambda path, library: SimpleNamespace(manifest=load_manifest(path), report={}))
    monkeypatch.setattr(native_episode, "mass_layout_gate", lambda *args: {"gate": {"outcome": "pass"}})
    monkeypatch.setattr(native_episode, "evaluate", evaluate)
    try:
        discovery.search_discovery(archive, Proposals(siblings=2), pool, tmp_path, EvaluationOptions(duration=20))
        assert len(calls) == 4 and archive.counts() == {"complete": 4}
        roots = [archive.founder(row[0]) for row in archive.db.execute("SELECT birth FROM evaluations")]
        assert roots.count(1) == roots.count(2) == 2
        assert archive.db.execute("SELECT count(*) FROM reused_evaluations").fetchone()[0] == 1
        assert calls[0] == "1"*64
    finally:
        archive.db.close()


def test_native_sole_patches_are_grouped_as_two_logical_feet_not_eight(tmp_path):
    source, data = native_fixture(tmp_path, feet=2)
    next(p for p in data["parts"] if p["id"] == "beam-b")["part"] = "3701.dat"
    for body in data["genome"]["bodies"]:
        for part in body["parts"]:
            if part["id"] == "beam-b":
                part["part"] = "3701.dat"
    regions = []
    for foot in data["feet"]:
        names = []
        for index, (x,z) in enumerate(((-40,-10), (-40,10), (40,-10), (40,10))):
            name = f"{foot['id']}-{index}"
            names.append(name)
            regions.append({**foot, "id": name, "position": [foot["position"][0]+x, 14, z]})
        next(f for f in data["motion"]["logicalFeet"] if f["id"] == foot["id"])["regions"] = names
    data["feet"] = regions
    path = source / "candidate-0/manifest.json"
    path.write_text(json.dumps(data))
    from legowalkers_sim.bridge import logical_foot_count
    assert logical_foot_count(load_manifest(path)) == 2
