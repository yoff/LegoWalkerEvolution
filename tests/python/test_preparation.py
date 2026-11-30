from pathlib import Path

import pytest

from legowalkers_sim.bridge import AdapterError
from legowalkers_sim.preparation import (CoordinatorFreshness, PreparationLifecycle,
                                        PreparationPhase, PreparationState, implementation_sources)
from legowalkers_sim.scientific_identity import PROTOCOL_FIELD, scientific_contract


def test_preparation_owns_ordered_phases_and_preserves_partial_target_on_recovery():
    lifecycle = PreparationLifecycle()
    lifecycle.begin("v0001", "started")
    lifecycle.advance(PreparationPhase.CHECKING, "Checking")
    lifecycle.advance(PreparationPhase.COLLECTING, "Collecting", "v0002")
    recovered = PreparationLifecycle(lifecycle.snapshot())
    recovered.recover("restarted")
    snapshot = recovered.snapshot()
    assert snapshot["status"] == "failed" and "interrupted" in snapshot["error"]
    assert (snapshot["sourceVersion"], snapshot["targetVersion"]) == ("v0001", "v0002")
    recovered.begin("v0001", "retry")
    for phase in list(PreparationPhase)[1:]:
        recovered.advance(phase, phase.value)
    recovered.finish(PreparationState.READY, "completed")
    recovered.require("New inputs")
    assert recovered.state is PreparationState.REQUIRED


def test_preparation_rejects_illegal_commands_and_duplicate_preparation():
    lifecycle = PreparationLifecycle()
    with pytest.raises(AdapterError, match="completion"):
        lifecycle.finish(PreparationState.READY, "not started")
    lifecycle.begin("v0001", "started")
    before = lifecycle.snapshot()
    with pytest.raises(AdapterError, match="already running"):
        lifecycle.begin("v0001", "duplicate")
    with pytest.raises(AdapterError, match="phase transition"):
        lifecycle.advance(PreparationPhase.FREEZING, "Skipped checks")
    with pytest.raises(AdapterError, match="completion"):
        lifecycle.finish(PreparationState.READY, "too early")
    assert lifecycle.snapshot() == before
    lifecycle.advance(PreparationPhase.CHECKING, "No changes")
    lifecycle.finish(PreparationState.READY, "checked")
    with pytest.raises(AdapterError, match="phase transition"):
        lifecycle.advance(PreparationPhase.COLLECTING, "After completion")
    with pytest.raises(AdapterError, match="persisted"):
        PreparationLifecycle({"status": "invented"})


def test_coordinator_contract_support_is_loaded_identity_not_disk_or_archive_identity():
    coordinator = CoordinatorFreshness(sources={}, read_sources=lambda: {})
    coordinator.require_contract({PROTOCOL_FIELD: scientific_contract(1)})
    coordinator.require_contract({PROTOCOL_FIELD: scientific_contract(2)})
    state = coordinator.snapshot()
    state["supportedContracts"].clear()
    assert len(coordinator.snapshot()["supportedContracts"]) == 4
    stale = CoordinatorFreshness(sources={}, contracts=[scientific_contract(1)], read_sources=lambda: {})
    with pytest.raises(AdapterError, match="restart required"):
        stale.require_contract({PROTOCOL_FIELD: scientific_contract(2)})
    assert stale.snapshot()["status"] == "restart-required"


@pytest.mark.parametrize("state,error", [
    (PreparationState.READY, "Unexpected error"),
    (PreparationState.READY, ""),
    (PreparationState.FAILED, None),
    (PreparationState.FAILED, ""),
    (PreparationState.FAILED, " \n "),
])
def test_preparation_rejects_contradictory_terminal_outcomes(state, error):
    lifecycle = PreparationLifecycle()
    lifecycle.begin("v0001", "started")
    lifecycle.advance(PreparationPhase.CHECKING, "Checking")
    before = lifecycle.snapshot()
    with pytest.raises(AdapterError, match="completion"):
        lifecycle.finish(state, "completed", error)
    assert lifecycle.snapshot() == before
    with pytest.raises(AdapterError, match="persisted"):
        PreparationLifecycle({"status": state.value, "error": error})


def test_preparation_rejects_empty_persisted_records_but_accepts_legacy_records():
    with pytest.raises(AdapterError, match="persisted"):
        PreparationLifecycle({})
    for state, error in (("ready", None), ("failed", "Retained failure"), ("running", None)):
        legacy = {"status": state, "stage": "Legacy stage", "error": error}
        assert PreparationLifecycle(legacy).snapshot() == legacy


def test_source_capture_fails_explicitly_when_a_source_is_unreadable(monkeypatch):
    def unreadable(path):
        raise PermissionError(f"Cannot read {path.name}")

    monkeypatch.setattr(Path, "read_bytes", unreadable)
    with pytest.raises(PermissionError, match="Cannot read"):
        implementation_sources()


def test_later_source_read_failure_requires_restart_and_retains_read_error():
    def unreadable():
        raise PermissionError("scientific_identity.py: permission denied")

    coordinator = CoordinatorFreshness(sources={}, read_sources=unreadable)
    state = coordinator.snapshot()
    assert state["status"] == "restart-required"
    assert "scientific_identity.py: permission denied" in state["reason"]
    coordinator._read_sources = lambda: {}
    with pytest.raises(AdapterError, match="permission denied"):
        coordinator.require_current()
