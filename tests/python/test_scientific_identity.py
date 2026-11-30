import hashlib
import json
from pathlib import Path
import subprocess
import sys

import pytest

from legowalkers_sim.scientific_identity import (
    PROTOCOL_FIELD, RUNTIME_PACKAGES, SCIENTIFIC_SOURCES, ScientificContractError,
    scientific_contract, scientific_signature, verify_scientific_sources,
)


ROOT = Path(__file__).resolve().parents[2]


def scientific_protocol():
    return {
        PROTOCOL_FIELD: scientific_contract(),
        "simulatorRevision": "pinned",
        "versions": dict.fromkeys(RUNTIME_PACKAGES, "1"),
        "evaluation": {"duration": 20, "short_gate": 0},
        "payloadProfile": {"mass": 1},
        "qualification": {"policyVersion": "walking-qualification-v1"},
        "controller": {"model": "fixed"},
        "sourceSha256": {
            name: hashlib.sha256((ROOT / name).read_bytes()).hexdigest()
            for name in SCIENTIFIC_SOURCES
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


@pytest.mark.parametrize("filename", SCIENTIFIC_SOURCES)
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
def test_unregistered_import_cannot_hide_behind_matching_checksums(tmp_path, statement):
    protocol = scientific_protocol()
    for name in SCIENTIFIC_SOURCES:
        destination = tmp_path / name
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_bytes((ROOT / name).read_bytes())
    name = "simulator/legowalkers_sim/motor.py"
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
