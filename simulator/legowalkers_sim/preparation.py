"""Owned preparation transitions and process-local coordinator freshness."""

import hashlib
import json
from enum import Enum
from pathlib import Path

from .bridge import AdapterError
from .scientific_identity import PROTOCOL_FIELD, scientific_contract


class PreparationState(str, Enum):
    REQUIRED = "required"
    RUNNING = "running"
    READY = "ready"
    FAILED = "failed"


class PreparationPhase(str, Enum):
    QUEUED = "queued"
    CHECKING = "checking"
    COLLECTING = "collecting"
    FREEZING = "freezing"
    VERIFYING = "verifying"


def _valid_outcome(state, error):
    return ((state is PreparationState.READY and error is None)
            or (state is PreparationState.FAILED and isinstance(error, str) and bool(error.strip())))


class PreparationLifecycle:
    def __init__(self, record=None):
        if record is not None and not isinstance(record, dict):
            raise AdapterError("Invalid persisted preparation lifecycle.")
        self._record = dict({
            "status": "required", "stage": "Prepare the current implementation before resuming.",
            "error": None} if record is None else record)
        try:
            self.state = PreparationState(self._record["status"])
            self.phase = PreparationPhase(self._record.get("phase", "queued"))
        except (ValueError, KeyError) as error:
            raise AdapterError("Invalid persisted preparation lifecycle.") from error
        if (self.state in (PreparationState.READY, PreparationState.FAILED)
                and not _valid_outcome(self.state, self._record.get("error"))):
            raise AdapterError("Invalid persisted preparation outcome.")

    @property
    def running(self):
        return self.state is PreparationState.RUNNING

    def snapshot(self):
        return dict(self._record)

    def begin(self, source, timestamp):
        if self.running:
            raise AdapterError("Preparation is already running.")
        self.state, self.phase = PreparationState.RUNNING, PreparationPhase.QUEUED
        self._record = {
            "status": self.state.value, "phase": self.phase.value, "stage": "Preparation queued.",
            "started": timestamp, "completed": None, "error": None,
            "sourceVersion": source, "targetVersion": None, "log": "/migration.log"}

    def advance(self, phase, stage, target=None):
        order = list(PreparationPhase)
        if (not self.running or not isinstance(phase, PreparationPhase)
                or order.index(phase) != order.index(self.phase) + 1):
            raise AdapterError("Illegal preparation phase transition.")
        self.phase = phase
        self._record.update(phase=phase.value, stage=stage)
        if target is not None:
            self._record["targetVersion"] = target

    def finish(self, state, timestamp, error=None):
        if (not self.running or not isinstance(state, PreparationState)
                or not _valid_outcome(state, error)
                or (state is PreparationState.READY
                    and self.phase not in (PreparationPhase.CHECKING, PreparationPhase.VERIFYING))):
            raise AdapterError("Illegal preparation completion transition.")
        self.state = state
        self._record.update(
            status=state.value, completed=timestamp, error=error,
            stage=("Ready to resume; no episode started." if state is PreparationState.READY else
                   "Preparation failed; previous version retained."))

    def require(self, reason):
        if self.state is PreparationState.READY:
            self.state = PreparationState.REQUIRED
            self._record.update(status=self.state.value, stage=reason)

    def recover(self, timestamp):
        if self.running:
            self.finish(PreparationState.FAILED, timestamp,
                        "Preparation was interrupted; the active version and partial outputs were retained.")


def implementation_sources():
    root = Path(__file__).resolve().parents[2]
    paths = [*Path(__file__).parent.rglob("*.py"), *Path(__file__).parent.glob("*.json"),
             Path(__file__).with_name("dashboard.js"), root / "pyproject.toml",
             *sorted((root / "src").rglob("*.fs"))]
    result = {}
    for path in sorted(paths):
        result[str(path.relative_to(root))] = hashlib.sha256(path.read_bytes()).hexdigest()
    return result


# Capture loaded-process support, not an archive's scientific identity. No reload
# or OS-worker liveness claim is made by this source-byte comparison.
_STARTUP_SOURCES = implementation_sources()
_STARTUP_CONTRACTS = tuple(scientific_contract(version, source_revision=revision)
                           for version in (1, 2) for revision in (1, 2))


class CoordinatorFreshness:
    def __init__(self, *, sources=None, contracts=None, read_sources=None):
        self._sources = dict(_STARTUP_SOURCES if sources is None else sources)
        self._contracts = json.loads(json.dumps(_STARTUP_CONTRACTS if contracts is None else contracts))
        self._read_sources = read_sources or implementation_sources
        self._reason = None
        encoded = json.dumps(self._sources, sort_keys=True).encode()
        self._implementation = hashlib.sha256(encoded).hexdigest()

    def snapshot(self):
        try:
            current = self._read_sources()
        except OSError as error:
            self._reason = f"Cannot read coordinator implementation; restart required: {error}"
        else:
            if current != self._sources:
                self._reason = "Coordinator implementation changed on disk; restart the dashboard before preparation."
        return {"status": "restart-required" if self._reason else "current",
                "restartRequired": bool(self._reason), "reason": self._reason,
                "implementation": self._implementation,
                "supportedContracts": json.loads(json.dumps(self._contracts))}

    def require_current(self):
        state = self.snapshot()
        if state["restartRequired"]:
            raise AdapterError(state["reason"])

    def require_contract(self, protocol):
        self.require_current()
        if PROTOCOL_FIELD in protocol and protocol[PROTOCOL_FIELD] not in self._contracts:
            self._reason = "Requested scientific contract is not supported by this coordinator; restart required."
            raise AdapterError(self._reason)
