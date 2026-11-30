from copy import deepcopy
import hashlib
import importlib.metadata
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
from types import SimpleNamespace

import pytest

from legowalkers_sim.scientific_identity import (
    PROTOCOL_FIELD, RUNTIME_FIELD, RUNTIME_PACKAGES, SCIENTIFIC_SOURCES, ScientificContractError,
    capture_scientific_runtime, scientific_contract, scientific_runtime_sources, scientific_signature,
    verify_scientific_snapshot, verify_scientific_sources,
)
from legowalkers_sim import scientific_identity


ROOT = Path(__file__).resolve().parents[2]


def scientific_protocol():
    contract = scientific_contract(source_revision=2)
    return {
        PROTOCOL_FIELD: contract,
        "simulatorRevision": "pinned",
        "versions": dict.fromkeys(RUNTIME_PACKAGES, "1"),
        "evaluation": {"duration": 20, "short_gate": 0},
        "payloadProfile": {"mass": 1},
        "qualification": {"policyVersion": "walking-qualification-v1"},
        "controller": {"model": "fixed"},
        "sourceSha256": {
            name: hashlib.sha256((ROOT / name).read_bytes()).hexdigest()
            for name in contract["sources"]
        },
    }


@pytest.mark.parametrize("module,export", [
    ("scientific_identity", "scientific_contract"),
    ("trial_accounting", "TrialOutcome"),
])
def test_contract_kernels_import_without_site_packages_or_orchestration(module, export):
    code = (
        f"import sys; sys.path.insert(0, {str(ROOT / 'simulator')!r}); "
        f"from legowalkers_sim.{module} import {export}; "
        "assert 'legowalkers_sim.evolution' not in sys.modules; "
        "assert 'legowalkers_sim.bridge' not in sys.modules"
    )
    subprocess.run([sys.executable, "-I", "-S", "-c", code], check=True)


def test_current_scientific_tree_has_a_closed_local_import_manifest():
    verify_scientific_sources(scientific_protocol(), ROOT)


@pytest.mark.parametrize("filename", scientific_contract(source_revision=2)["sources"])
def test_every_scientific_dependency_is_required_and_changes_identity(filename):
    protocol = scientific_protocol()
    signature = scientific_signature(protocol)
    protocol["sourceSha256"][filename] = "0" * 64
    assert scientific_signature(protocol) != signature
    del protocol["sourceSha256"][filename]
    with pytest.raises(ScientificContractError, match="implementation fingerprints"):
        scientific_signature(protocol)


@pytest.mark.parametrize("change", ["version", "scope", "omitted", "extra", "package", "digest"])
def test_contract_cannot_be_weakened_or_reinterpreted(change):
    protocol = scientific_protocol()
    contract = protocol[PROTOCOL_FIELD]
    if change in ("version", "scope"):
        contract[change] = "unknown"
    elif change == "omitted":
        contract["sources"].pop()
    elif change == "extra":
        contract["sources"].append("simulator/legowalkers_sim/evolution.py")
    elif change == "package":
        del protocol["versions"]["jsonschema"]
    else:
        protocol["sourceSha256"][SCIENTIFIC_SOURCES[0]] = "not-a-digest"
    with pytest.raises(ScientificContractError):
        scientific_signature(protocol)


@pytest.mark.parametrize("statement", [
    "from .unregistered_physics import solve",
    "import unregistered_physics",
])
@pytest.mark.parametrize("module", ["motor.py", "storage.py"])
def test_unregistered_import_cannot_hide_behind_matching_checksums(tmp_path, statement, module):
    protocol = scientific_protocol()
    for name in protocol[PROTOCOL_FIELD]["sources"]:
        destination = tmp_path / name
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_bytes((ROOT / name).read_bytes())
    name = f"simulator/legowalkers_sim/{module}"
    destination = tmp_path / name
    destination.write_text(destination.read_text() + f"\n{statement}\n")
    protocol["sourceSha256"][name] = hashlib.sha256(destination.read_bytes()).hexdigest()
    with pytest.raises(ScientificContractError, match="Unregistered scientific .*dependency"):
        verify_scientific_sources(protocol, tmp_path)


def test_scientific_identity_binds_scoring_not_search_or_episode_scheduling():
    protocol = scientific_protocol()
    signature = scientific_signature(protocol)
    protocol.update({"schedule": "different", "searchPolicy": "different", "selection": "different",
                     "partsDependencySha256": "checked separately"})
    protocol["evaluation"]["short_gate"] = 2
    protocol["sourceSha256"]["simulator/legowalkers_sim/discovery.py"] = "0" * 64
    assert scientific_signature(protocol) == signature
    protocol["qualification"]["policyVersion"] = "different"
    assert scientific_signature(protocol) != signature


@pytest.mark.parametrize("field", [
    "simulatorRevision", "versions", "evaluation", "payloadProfile", "controller",
])
def test_scientific_conditions_are_bound(field):
    protocol = scientific_protocol()
    signature = scientific_signature(protocol)
    if isinstance(protocol[field], dict):
        protocol[field]["changed"] = "different"
    else:
        protocol[field] = "different"
    assert scientific_signature(protocol) != signature


def test_nonfinite_scientific_conditions_are_rejected():
    protocol = scientific_protocol()
    protocol["evaluation"]["duration"] = float("nan")
    with pytest.raises(ScientificContractError, match="finite JSON"):
        scientific_signature(protocol)


def test_contract_metadata_survives_json_roundtrip():
    protocol = scientific_protocol()
    assert scientific_signature(json.loads(json.dumps(protocol))) == scientific_signature(protocol)


@pytest.fixture
def installed_runtime(tmp_path, monkeypatch):
    distributions = {}

    def install(name, requires=(), extras=()):
        root = tmp_path / name
        info = root / f"{name.replace('-', '_')}-1.dist-info"
        info.mkdir(parents=True)
        metadata = ["Metadata-Version: 2.1", f"Name: {name}", "Version: 1"]
        metadata += [f"Requires-Dist: {value}" for value in requires]
        metadata += [f"Provides-Extra: {value}" for value in extras]
        (info / "METADATA").write_text("\n".join(metadata) + "\n")
        module = root / name.replace("-", "_")
        module.mkdir()
        (module / "__init__.py").write_text("value = 1\n")
        (module / "native.so").write_bytes(b"native fixture")
        (module / "data.json").write_text('{"value": 1}\n')
        (info / "RECORD").write_text("\n".join(
            f"{path.relative_to(root).as_posix()},,"
            for path in [*sorted(root.rglob("*")), info / "RECORD"] if not path.is_dir()
        ) + "\n")
        distribution = importlib.metadata.PathDistribution(info)
        distributions[name] = distribution
        return root, info, module

    for name in RUNTIME_PACKAGES:
        requires = {"mujoco": ("alpha[io]>=1",), "jsonschema": ("alpha",)}.get(name, ())
        install(name, requires=requires)
    install("alpha", requires=(
        'leaf; extra == "io"',
        'optional; extra == "preview"',
        'other-platform; sys_platform == "not-this-platform"',
    ), extras=("io", "preview"))
    install("leaf", requires=("alpha",))
    install("optional")

    def distribution(name):
        try:
            return distributions[name]
        except KeyError:
            raise importlib.metadata.PackageNotFoundError(name) from None

    monkeypatch.setattr(scientific_identity.importlib.metadata, "distribution", distribution)
    return SimpleNamespace(distributions=distributions, install=install, root=tmp_path)


def runtime_protocol():
    protocol = scientific_protocol()
    protocol[PROTOCOL_FIELD] = scientific_contract(version=2, source_revision=2)
    protocol[RUNTIME_FIELD] = capture_scientific_runtime()
    return protocol


def test_v2_traverses_transitive_extras_to_a_fixed_point_and_binds_their_sources(installed_runtime):
    protocol = runtime_protocol()
    entries = protocol[RUNTIME_FIELD]["distributions"]
    assert set(entries) == {*RUNTIME_PACKAGES, "alpha", "leaf"}
    assert entries["alpha"]["selectedExtras"] == ["io"]
    assert "optional" not in entries
    verify_scientific_sources(protocol, ROOT)
    assert scientific_signature(json.loads(json.dumps(protocol))) == scientific_signature(protocol)
    changed = deepcopy(protocol)
    changed[RUNTIME_FIELD]["distributions"]["leaf"]["files"]["record/leaf/native.so"] = "0" * 64
    assert scientific_signature(changed) != scientific_signature(protocol)


@pytest.mark.parametrize("package,filename", [
    ("numpy", "__init__.py"), ("mujoco", "native.so"),
    ("leaf", "native.so"), ("alpha", "data.json"),
])
def test_v2_rechecks_root_and_transitive_bytes_without_caching(installed_runtime, package, filename):
    protocol = runtime_protocol()
    path = installed_runtime.root / package / package.replace("-", "_") / filename
    path.write_bytes(path.read_bytes() + b"\nchanged")
    with pytest.raises(ScientificContractError, match="runtime package evidence changed"):
        verify_scientific_sources(protocol, ROOT)
    changed = runtime_protocol()
    assert scientific_signature(changed) != scientific_signature(protocol)
    verify_scientific_sources(changed, ROOT)


@pytest.mark.parametrize("change", ["source", "native", "version", "missing"])
def test_frozen_snapshot_validation_is_independent_of_live_runtime(
        installed_runtime, tmp_path, monkeypatch, change):
    protocol = runtime_protocol()
    snapshot = tmp_path / "snapshot"
    for name in scientific_runtime_sources(protocol):
        destination = snapshot / name
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(ROOT / name, destination)
    if change == "missing":
        del installed_runtime.distributions["leaf"]
    else:
        relative = {
            "source": "alpha/alpha/__init__.py",
            "native": "leaf/leaf/native.so",
            "version": "leaf/leaf-1.dist-info/METADATA",
        }[change]
        path = installed_runtime.root / relative
        if change == "version":
            path.write_text(path.read_text().replace("Version: 1", "Version: 2"))
        else:
            path.write_bytes(path.read_bytes() + b"\nupdated runtime")
        updated = runtime_protocol()
        assert scientific_signature(updated) != scientific_signature(protocol)
        verify_scientific_snapshot(updated, ROOT)
        verify_scientific_sources(updated, ROOT)
    verify_scientific_snapshot(protocol, snapshot)
    with pytest.raises(ScientificContractError):
        verify_scientific_sources(protocol, snapshot)

    def forbidden_capture():
        raise AssertionError("Snapshot validation must not inspect the live installation.")

    monkeypatch.setattr(scientific_identity, "capture_scientific_runtime", forbidden_capture)
    verify_scientific_snapshot(protocol, snapshot)


@pytest.mark.parametrize("damage", ["missing-file", "unrecorded-file", "metadata", "record"])
def test_v2_rejects_missing_or_incomplete_installed_inventory(installed_runtime, damage):
    protocol = runtime_protocol()
    root = installed_runtime.root / "leaf"
    if damage == "missing-file":
        (root / "leaf/native.so").unlink()
    elif damage == "unrecorded-file":
        (root / "leaf/shadow.py").write_text("value = 2\n")
    elif damage == "metadata":
        path = root / "leaf-1.dist-info/METADATA"
        path.write_text(path.read_text() + "Requires-Dist: another-required-package\n")
    else:
        (root / "leaf-1.dist-info/RECORD").unlink()
    with pytest.raises(ScientificContractError):
        verify_scientific_sources(protocol, ROOT)


@pytest.mark.parametrize("missing", ["mujoco", "alpha", "leaf"])
def test_v2_never_omits_a_missing_required_distribution(installed_runtime, missing):
    del installed_runtime.distributions[missing]
    with pytest.raises(ScientificContractError, match="installed runtime distribution"):
        capture_scientific_runtime()


@pytest.mark.parametrize("damage", [
    "absent", "missing-root", "missing-transitive", "missing-files", "omitted-file",
    "malformed-digest", "selected-extra", "extra-distribution", "version", "environment",
    "project-source-omitted", "project-source-traversal", "project-source-conflict",
    "obsolete-runtime-version",
])
def test_v2_rejects_incomplete_or_tampered_claimed_evidence(installed_runtime, damage):
    protocol = runtime_protocol()
    evidence = protocol[RUNTIME_FIELD]
    entries = evidence["distributions"]
    if damage == "absent":
        del protocol[RUNTIME_FIELD]
    elif damage.startswith("missing-") and damage != "missing-files":
        del entries["mujoco" if damage == "missing-root" else "leaf"]
    elif damage == "missing-files":
        del entries["leaf"]["files"]
    elif damage == "omitted-file":
        del entries["leaf"]["files"]["record/leaf/native.so"]
    elif damage == "malformed-digest":
        entries["leaf"]["files"]["record/leaf/native.so"] = "not-a-digest"
    elif damage == "selected-extra":
        entries["alpha"]["selectedExtras"] = []
    elif damage == "extra-distribution":
        entries["unreferenced"] = deepcopy(entries["leaf"])
    elif damage == "version":
        protocol["versions"]["mujoco"] = "2"
    elif damage == "project-source-omitted":
        del entries["legowalkers-sim"]["files"]["source/legowalkers_sim/workbench.html"]
    elif damage == "project-source-traversal":
        entries["legowalkers-sim"]["files"]["source/legowalkers_sim/../escape.py"] = "0" * 64
    elif damage == "project-source-conflict":
        protocol["sourceSha256"]["simulator/legowalkers_sim/workbench.html"] = "0" * 64
    elif damage == "obsolete-runtime-version":
        evidence["version"] = "installed-scientific-runtime-v1"
    else:
        del evidence["environment"]["sys_platform"]
    with pytest.raises(ScientificContractError):
        verify_scientific_sources(protocol, ROOT)


@pytest.mark.parametrize("marker,expected", [
    ('python_version >= "3.10"', True),
    ('python_version < "3.9"', False),
    ('"3.10" <= python_version', True),
    ('python_full_version == "3.12.0"', True),
    ('sys_platform == "test-platform"', True),
    ('sys_platform not in "linux,win32"', True),
    ('extra == "io" and python_version >= "3.10"', True),
    ('extra == "preview"', False),
])
def test_dependency_environment_markers_use_numeric_versions_and_selected_extras(marker, expected):
    environment = {**scientific_identity._marker_environment(),
                   "python_version": "3.12", "python_full_version": "3.12",
                   "sys_platform": "test-platform"}
    assert scientific_identity._marker_applies(marker, environment, {"io"}) is expected


@pytest.mark.parametrize("marker", [
    'unknown_environment == "x"',
    'extra == "inactive" and unknown_environment == "x"',
    'python_version ~= "3.10"',
    'python_version == "3.*"',
    '"not a boolean"',
])
def test_unknown_marker_syntax_never_silently_excludes_dependencies(installed_runtime, marker):
    info = installed_runtime.root / "alpha/alpha-1.dist-info/METADATA"
    info.write_text(info.read_text() + f"Requires-Dist: missing; {marker}\n")
    with pytest.raises(ScientificContractError, match="Unsupported runtime .*marker"):
        capture_scientific_runtime()


def test_environment_active_dependency_is_required_even_without_an_extra(installed_runtime):
    protocol = runtime_protocol()
    info = installed_runtime.root / "alpha/alpha-1.dist-info/METADATA"
    info.write_text(info.read_text() + f'Requires-Dist: required; sys_platform == "{sys.platform}"\n')
    with pytest.raises(ScientificContractError, match="installed runtime distribution: required"):
        capture_scientific_runtime()
    with pytest.raises(ScientificContractError):
        verify_scientific_sources(protocol, ROOT)


def test_v1_is_not_relabelled_and_ignores_new_runtime_evidence(installed_runtime):
    protocol = scientific_protocol()
    signature = scientific_signature(protocol)
    protocol[RUNTIME_FIELD] = {"untrusted": "ignored by the exact v1 identity"}
    assert scientific_contract() == scientific_contract(version=1)
    assert scientific_signature(protocol) == signature
    verify_scientific_sources(protocol, ROOT)
    protocol[PROTOCOL_FIELD] = scientific_contract(version=2)
    with pytest.raises(ScientificContractError, match="runtime package evidence"):
        scientific_signature(protocol)


def test_v1_signature_retains_the_original_serialization_and_scope():
    protocol = scientific_protocol()
    protocol[PROTOCOL_FIELD] = scientific_contract()
    protocol["sourceSha256"] = dict.fromkeys(SCIENTIFIC_SOURCES, "a" * 64)
    assert scientific_signature(protocol) == "244a74d5d0d9355a7aa6bc893f2db85eac5bddfc2dd7fcb73554d05490fb6532"


def test_original_source_closure_still_verifies_historical_snapshots(tmp_path):
    protocol = scientific_protocol()
    protocol[PROTOCOL_FIELD] = scientific_contract()
    protocol["sourceSha256"] = {}
    for name in SCIENTIFIC_SOURCES:
        destination = tmp_path / name
        destination.parent.mkdir(parents=True, exist_ok=True)
        content = b"# Historical scientific source fixture.\n"
        destination.write_bytes(content)
        protocol["sourceSha256"][name] = hashlib.sha256(content).hexdigest()
    verify_scientific_snapshot(protocol, tmp_path)
    signature = scientific_signature(protocol)
    protocol["sourceSha256"]["simulator/legowalkers_sim/storage.py"] = "a" * 64
    assert scientific_signature(protocol) == signature


def test_bytecode_exclusion_does_not_hide_sourceless_runtime_binaries(installed_runtime):
    root = installed_runtime.root / "leaf/leaf"
    protocol = runtime_protocol()
    cache = root / "__pycache__"
    cache.mkdir()
    (cache / "__init__.cpython-312.pyc").write_bytes(b"generated cache")
    (root / "__init__.pyc").write_bytes(b"source-backed cache")
    verify_scientific_sources(protocol, ROOT)
    (root / "sourceless.pyc").write_bytes(b"executable without source")
    with pytest.raises(ScientificContractError, match="evidence changed"):
        verify_scientific_sources(protocol, ROOT)


@pytest.mark.parametrize("damage", ["metadata-unlisted", "files-missing", "undeclared-extra"])
def test_capture_fails_closed_for_unsupported_or_incomplete_distribution_metadata(installed_runtime, damage):
    info = installed_runtime.root / "alpha/alpha-1.dist-info"
    if damage == "metadata-unlisted":
        record = info / "RECORD"
        record.write_text("\n".join(
            line for line in record.read_text().splitlines() if not line.startswith("alpha-1.dist-info/METADATA,")
        ) + "\n")
    elif damage == "files-missing":
        (info / "RECORD").unlink()
    else:
        path = installed_runtime.root / "mujoco/mujoco-1.dist-info/METADATA"
        path.write_text(path.read_text() + "Requires-Dist: alpha[not-declared]\n")
    with pytest.raises(ScientificContractError):
        capture_scientific_runtime()


def test_editable_distribution_binds_resolved_sources_and_rejects_shadowing(
        installed_runtime, monkeypatch):
    root = installed_runtime.root / "alpha"
    info, module = root / "alpha-1.dist-info", root / "alpha"
    (info / "direct_url.json").write_text(json.dumps({
        "url": root.as_uri(), "dir_info": {"editable": True},
    }))
    (info / "top_level.txt").write_text("alpha\n")
    record = info / "RECORD"
    record.write_text(record.read_text() + "\n".join(
        f"{path.relative_to(root).as_posix()},," for path in
        [info / "direct_url.json", info / "top_level.txt"]) + "\n")
    find_spec = scientific_identity.importlib.util.find_spec
    monkeypatch.setattr(
        scientific_identity.importlib.util, "find_spec",
        lambda name: SimpleNamespace(origin=str(module / "__init__.py"),
                                     submodule_search_locations=[str(module)])
        if name == "alpha" else find_spec(name))
    protocol = runtime_protocol()
    assert any(path.startswith("editable/alpha/")
               for path in protocol[RUNTIME_FIELD]["distributions"]["alpha"]["files"])
    (module / "unrecorded.py").write_text("value = 'editable mutation'\n")
    with pytest.raises(ScientificContractError, match="evidence changed"):
        verify_scientific_sources(protocol, ROOT)
    monkeypatch.setattr(
        scientific_identity.importlib.util, "find_spec",
        lambda name: SimpleNamespace(origin=str(installed_runtime.root / "shadow/__init__.py"))
        if name == "alpha" else find_spec(name))
    with pytest.raises(ScientificContractError, match="Shadowed editable runtime module"):
        capture_scientific_runtime()


def test_real_capture_freeze_and_fresh_frozen_process(tmp_path):
    from legowalkers_sim.evolution import freeze_runtime
    from legowalkers_sim.pinned import verify_snapshot

    protocol = scientific_protocol()
    protocol[PROTOCOL_FIELD] = scientific_contract(version=2, source_revision=2)
    protocol[RUNTIME_FIELD] = capture_scientific_runtime()
    protocol["versions"] = {
        name: protocol[RUNTIME_FIELD]["distributions"][name]["version"]
        for name in RUNTIME_PACKAGES
    }
    binary = tmp_path / "compiler/LegoWalkers.Cli.dll"
    binary.parent.mkdir()
    binary.write_bytes(b"frozen runtime identity fixture")
    protocol["generatorBinarySha256"] = {
        binary.name: hashlib.sha256(binary.read_bytes()).hexdigest(),
    }
    archive = tmp_path / "archive"
    archive.mkdir()
    code = """
import json
from pathlib import Path
import sys
from legowalkers_sim import scientific_identity as science
archive = Path(sys.argv[1])
snapshot = archive / "protocol-source"
assert Path(science.__file__).resolve() == snapshot / "simulator/legowalkers_sim/scientific_identity.py"
protocol = json.loads((archive / "protocol.json").read_text())
science.verify_scientific_sources(protocol, snapshot)
assert science.capture_scientific_runtime() == protocol[science.RUNTIME_FIELD]
"""

    def freeze():
        freeze_runtime(SimpleNamespace(directory=archive), protocol,
                       SimpleNamespace(command=["dotnet", str(binary)]))
        (archive / "protocol.json").write_text(json.dumps(protocol))

    def worker(directory):
        return subprocess.run(
            [sys.executable, "-c", code, str(directory)], cwd=tmp_path,
            env={**os.environ, "PYTHONPATH": str(directory / "protocol-source/simulator")},
            capture_output=True, text=True,
        )

    freeze()
    incomplete = worker(archive)
    assert incomplete.returncode != 0
    assert "Missing scientific-source snapshot" in incomplete.stderr

    # This registration addition uses the actual, unchanged production freezer.
    protocol["sourceSha256"].update(scientific_runtime_sources(protocol))
    freeze()
    assert verify_snapshot(archive) == archive / "protocol-source"
    result = worker(archive)
    assert result.returncode == 0, result.stderr
    relocated = tmp_path / "standalone/archive"
    shutil.copytree(archive, relocated)
    result = worker(relocated)
    assert result.returncode == 0, result.stderr

    for damage in ("missing-asset", "changed-asset", "unclaimed-source"):
        damaged = tmp_path / damage
        shutil.copytree(archive, damaged)
        package = damaged / "protocol-source/simulator/legowalkers_sim"
        if damage == "missing-asset":
            (package / "dashboard.js").unlink()
        elif damage == "changed-asset":
            (package / "workbench.html").write_text("tampered asset")
        else:
            (package / "unclaimed.py").write_text("value = 'unclaimed source'\n")
        result = worker(damaged)
        assert result.returncode != 0
        assert "ScientificContractError" in result.stderr

    updated = tmp_path / "updated-runtime"
    shutil.copytree(archive, updated)
    motor = updated / "protocol-source/simulator/legowalkers_sim/motor.py"
    motor.write_text(motor.read_text() + "\n# legitimate future scientific source revision\n")
    update_code = """
from copy import deepcopy
import hashlib
import json
from pathlib import Path
import sys
from legowalkers_sim import scientific_identity as science
old, current = (Path(value) for value in sys.argv[1:])
assert Path(science.__file__).resolve().is_relative_to(current / "protocol-source")
old_protocol = json.loads((old / "protocol.json").read_text())
science.verify_scientific_snapshot(old_protocol, old / "protocol-source")
new_protocol = deepcopy(old_protocol)
new_protocol[science.RUNTIME_FIELD] = science.capture_scientific_runtime()
name = "simulator/legowalkers_sim/motor.py"
new_protocol["sourceSha256"][name] = hashlib.sha256((current / "protocol-source" / name).read_bytes()).hexdigest()
new_protocol["sourceSha256"].update(science.scientific_runtime_sources(new_protocol))
science.verify_scientific_snapshot(new_protocol, current / "protocol-source")
assert science.scientific_signature(old_protocol) != science.scientific_signature(new_protocol)
try:
    science.verify_scientific_sources(old_protocol, old / "protocol-source")
except science.ScientificContractError:
    pass
else:
    raise AssertionError("Changed live scientific sources authorized historical fitness reuse")
science.verify_scientific_sources(new_protocol, current / "protocol-source")
"""
    result = subprocess.run(
        [sys.executable, "-c", update_code, str(archive), str(updated)], cwd=tmp_path,
        env={**os.environ, "PYTHONPATH": str(updated / "protocol-source/simulator")},
        capture_output=True, text=True,
    )
    assert result.returncode == 0, result.stderr
