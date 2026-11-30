"""Trial transitions and transactional ownership, independent of simulation."""

from contextlib import contextmanager
from dataclasses import dataclass
from enum import Enum
import uuid

from .errors import AdapterError


class TrialState(str, Enum):
    RUNNING = "running"
    INTERRUPTED = "interrupted"
    COMPLETE = "complete"
    FAILED = "failed"
    REJECTED = "rejected"


class AttemptState(str, Enum):
    RUNNING = "running"
    PROMOTED = "promoted"
    INTERRUPTED = "interrupted"
    COMPLETE = "complete"
    FAILED = "failed"
    REJECTED = "rejected"


@dataclass(frozen=True)
class TrialOutcome:
    state: TrialState
    result: dict | None
    error: str | None

    def __post_init__(self):
        if not isinstance(self.state, TrialState) or self.state is TrialState.RUNNING:
            raise AdapterError("A trial outcome must complete, fail, reject or interrupt work.")
        if self.state is TrialState.COMPLETE:
            if not isinstance(self.result, dict) or self.error is not None:
                raise AdapterError("A completed trial requires a result object and no error.")
        elif self.result is not None or not isinstance(self.error, str) or not self.error:
            raise AdapterError("An unsuccessful trial requires an error and no result.")

    @classmethod
    def parse(cls, status, result, error):
        try:
            state = TrialState(status)
        except ValueError as cause:
            raise AdapterError(f"Unknown trial outcome: {status!r}.") from cause
        return cls(state, result, error)


@dataclass(frozen=True)
class WorkClaim:
    kind: str
    identifier: int
    token: str

    def __post_init__(self):
        require_identifier(self.identifier, self.kind)
        if self.kind not in ("trial", "attempt") or not isinstance(self.token, str) or not self.token:
            raise AdapterError("A work claim requires a simulation kind and generation token.")


def require_identifier(value, name):
    if type(value) is not int or value < 1:
        raise AdapterError(f"{name} must be a positive integer identifier.")
    return value


@contextmanager
def atomic(db):
    """Keep nested archive operations inside the caller's ownership transaction."""
    if db.in_transaction:
        name = "accounting_" + uuid.uuid4().hex
        db.execute(f"SAVEPOINT {name}")
        try:
            yield
        except BaseException:
            db.execute(f"ROLLBACK TO {name}")
            db.execute(f"RELEASE {name}")
            raise
        else:
            db.execute(f"RELEASE {name}")
    else:
        with db:
            db.execute("BEGIN IMMEDIATE")
            yield


def ensure_trial_schema(db):
    db.executescript("""
        CREATE TABLE IF NOT EXISTS work_claims(
            kind TEXT NOT NULL CHECK(kind IN ('trial','attempt')),
            identifier INTEGER NOT NULL, token TEXT NOT NULL, coordinator_pid INTEGER,
            PRIMARY KEY(kind,identifier));
        CREATE TRIGGER IF NOT EXISTS legal_trial_insert BEFORE INSERT ON evaluations
        WHEN NEW.status != 'running' OR NEW.result IS NOT NULL OR NEW.completed IS NOT NULL OR NEW.error IS NOT NULL
        BEGIN SELECT RAISE(ABORT, 'Trials must begin with a running reservation'); END;
        CREATE TRIGGER IF NOT EXISTS trial_budget_guard BEFORE INSERT ON evaluations
        WHEN (SELECT count(*) FROM evaluations) >= (SELECT budget FROM run WHERE id=1)
        BEGIN SELECT RAISE(ABORT, 'Trial budget exhausted'); END;
        CREATE TRIGGER IF NOT EXISTS legal_trial_transition BEFORE UPDATE OF status ON evaluations
        WHEN NOT (
            (OLD.status='running' AND NEW.status IN ('complete','failed','rejected','interrupted'))
            OR (OLD.status='interrupted' AND OLD.result IS NULL AND NEW.status IN ('running','complete')))
        BEGIN SELECT RAISE(ABORT, 'Illegal trial transition; existing outcomes are immutable'); END;
        CREATE TRIGGER IF NOT EXISTS valid_trial_outcome BEFORE UPDATE OF status,result,error,completed ON evaluations
        WHEN (NEW.status='complete' AND (NEW.result IS NULL OR NEW.error IS NOT NULL))
          OR (NEW.status IN ('failed','rejected','interrupted')
              AND (NEW.result IS NOT NULL OR NEW.error IS NULL OR NEW.error=''))
          OR (NEW.status='running' AND (NEW.result IS NOT NULL OR NEW.completed IS NOT NULL OR NEW.error IS NOT NULL))
          OR (NEW.status!='running' AND NEW.completed IS NULL)
        BEGIN SELECT RAISE(ABORT, 'Trial state and outcome disagree'); END;
        CREATE TRIGGER IF NOT EXISTS immutable_trial_binding
        BEFORE UPDATE OF birth,protocol ON evaluations
        BEGIN SELECT RAISE(ABORT, 'Trial reservation binding is immutable'); END;
        CREATE TRIGGER IF NOT EXISTS immutable_terminal_trial
        BEFORE UPDATE OF status,result,error,completed ON evaluations
        WHEN OLD.status IN ('complete','failed','rejected')
        BEGIN SELECT RAISE(ABORT, 'Illegal trial transition; terminal outcomes are immutable'); END;
    """)


def ensure_attempt_constraints(db):
    db.executescript("""
        CREATE UNIQUE INDEX IF NOT EXISTS occupied_simulation_slot ON simulation_attempts(slot)
            WHERE trial IS NOT NULL OR status='running';
        CREATE TRIGGER IF NOT EXISTS legal_attempt_insert BEFORE INSERT ON simulation_attempts
        WHEN NEW.status!='running' OR NEW.trial IS NOT NULL OR NEW.completed IS NOT NULL
        BEGIN SELECT RAISE(ABORT, 'Cheap attempts must begin running without a trial'); END;
        CREATE TRIGGER IF NOT EXISTS attempt_allowance_guard BEFORE INSERT ON simulation_attempts
        WHEN NOT EXISTS(SELECT 1 FROM simulation_gate_rounds
                        WHERE id=NEW.round AND status='running' AND NEW.slot BETWEEN 1 AND full_budget
                        AND (SELECT count(*) FROM simulation_attempts
                             WHERE round=NEW.round AND slot=NEW.slot) < attempt_limit)
        BEGIN SELECT RAISE(ABORT, 'Cheap attempt allowance exhausted'); END;
        CREATE TRIGGER IF NOT EXISTS legal_attempt_transition
        BEFORE UPDATE OF status,trial ON simulation_attempts
        WHEN NOT (
            (OLD.status='running' AND OLD.trial IS NULL AND (
                (NEW.status='promoted' AND NEW.trial IS NOT NULL)
                OR (NEW.status IN ('failed','rejected','interrupted') AND NEW.trial IS NULL)))
            OR (OLD.status='promoted' AND NEW.trial=OLD.trial
                AND NEW.status IN ('complete','failed','rejected','interrupted'))
            OR (OLD.status='interrupted' AND OLD.trial IS NOT NULL
                AND NEW.trial=OLD.trial AND NEW.status IN ('promoted','complete')))
        BEGIN SELECT RAISE(ABORT, 'Illegal cheap attempt transition'); END;
        CREATE TRIGGER IF NOT EXISTS matching_attempt_trial
        BEFORE UPDATE OF status,trial ON simulation_attempts
        WHEN NEW.trial IS NOT NULL AND NOT EXISTS(
            SELECT 1 FROM evaluations WHERE id=NEW.trial AND birth=NEW.birth
            AND status=CASE WHEN NEW.status='promoted' THEN 'running' ELSE NEW.status END)
        BEGIN SELECT RAISE(ABORT, 'Attempt and trial states must agree'); END;
        CREATE TRIGGER IF NOT EXISTS immutable_attempt_binding
        BEFORE UPDATE OF birth,round,slot ON simulation_attempts
        BEGIN SELECT RAISE(ABORT, 'Cheap attempt reservation binding is immutable'); END;
        CREATE TRIGGER IF NOT EXISTS immutable_terminal_attempt
        BEFORE UPDATE OF status,trial,error,completed ON simulation_attempts
        WHEN OLD.status IN ('complete','failed','rejected')
        BEGIN SELECT RAISE(ABORT, 'Illegal cheap attempt transition; terminal outcomes are immutable'); END;
    """)


def ensure_attempt_schema(db):
    db.executescript("""
        CREATE TABLE IF NOT EXISTS simulation_gate_rounds(
            id INTEGER PRIMARY KEY, full_budget INTEGER NOT NULL,
            attempt_limit INTEGER NOT NULL, created TEXT NOT NULL,
            status TEXT NOT NULL DEFAULT 'running');
        CREATE TABLE IF NOT EXISTS simulation_attempts(
            id INTEGER PRIMARY KEY, birth INTEGER NOT NULL UNIQUE REFERENCES births(id),
            round INTEGER NOT NULL REFERENCES simulation_gate_rounds(id), slot INTEGER NOT NULL,
            trial INTEGER UNIQUE REFERENCES evaluations(id), status TEXT NOT NULL,
            pid INTEGER, log TEXT, error TEXT, started TEXT NOT NULL, completed TEXT);
    """)
    ensure_attempt_constraints(db)


def claim_work(db, kind, identifier, *, coordinator_pid=None):
    if coordinator_pid is not None:
        require_identifier(coordinator_pid, "coordinator PID")
    claim = WorkClaim(kind, identifier, uuid.uuid4().hex)
    db.execute("INSERT OR REPLACE INTO work_claims VALUES (?,?,?,?)",
               (claim.kind, claim.identifier, claim.token, coordinator_pid))
    return claim


def require_claim(db, claim, kind, identifier):
    require_identifier(identifier, kind)
    if (not isinstance(claim, WorkClaim) or claim.kind != kind or claim.identifier != identifier
            or not db.execute("SELECT 1 FROM work_claims WHERE kind=? AND identifier=? AND token=?",
                              (kind, identifier, claim.token)).fetchone()):
        raise AdapterError("Stale or missing simulation ownership claim; refusing a transition.")


def available_slots(db, round_id):
    require_identifier(round_id, "simulation round")
    row = db.execute(
        "SELECT full_budget,attempt_limit FROM simulation_gate_rounds WHERE id=?", (round_id,)).fetchone()
    if row is None:
        raise AdapterError("Unknown simulation gate round.")
    budget, limit = row
    occupied = {row[0] for row in db.execute(
        "SELECT slot FROM simulation_attempts WHERE trial IS NOT NULL OR status='running'")}
    occupied.update(row[0] for row in db.execute("""
        SELECT e.id FROM evaluations e WHERE NOT EXISTS(
            SELECT 1 FROM simulation_attempts a WHERE a.trial=e.id)
    """))
    counts = dict(db.execute(
        "SELECT slot,COUNT(*) FROM simulation_attempts WHERE round=? GROUP BY slot", (round_id,)))
    return [slot for slot in range(1, budget + 1)
            if slot not in occupied and counts.get(slot, 0) < limit]


def attempt_summary(db):
    if not db.execute("SELECT 1 FROM sqlite_master WHERE name='simulation_attempts'").fetchone():
        return None
    counts = dict(db.execute("SELECT status,COUNT(*) FROM simulation_attempts GROUP BY status"))
    latest = db.execute("SELECT id,attempt_limit,status FROM simulation_gate_rounds ORDER BY id DESC LIMIT 1").fetchone()
    return {"attempts": sum(counts.values()), "counts": counts,
            "maxAttemptsPerFullSimulation": latest[1] if latest else 3,
            "pausedAtLimit": bool(latest and latest[2] == "limit")}


def worker_count(value):
    if type(value) is not int or value < 1:
        raise AdapterError("Simulation worker count must be a positive integer.")
    return value
