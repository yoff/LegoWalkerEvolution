"""Writable archive ownership, independent of orchestration."""

from __future__ import annotations

import contextlib
import json
import os
import sqlite3
import sys
import uuid
from pathlib import Path

from .errors import AdapterError
from .archive_read import ArchiveReadModel, decode_definition
from .selection import (
    CATEGORIES,
    GRAMMAR,
    LEGACY_CATEGORIES,
    ProtocolIdentity,
    ROOT,
    SEARCH_POLICY,
    canonical,
    categories_for,
    category,
    category_descriptors,
    category_genome,
    design_identity,
    evidence_invalidation,
    fitness,
    foot_count_categories,
    identity,
    is_qualified,
    now,
    trusted_result,
    validate_search_candidate,
    validate_search_manifest,
)
from .schema import MIN_WALKER_FEET, MAX_FEET, logical_foot_count
from .storage import write_json
from .trial_accounting import (TrialOutcome, atomic, available_slots, claim_work,
                               ensure_attempt_schema, ensure_trial_schema, require_claim,
                               require_identifier)


class Archive(ArchiveReadModel):
    def __init__(self, directory):
        self.directory = Path(directory).resolve()
        self.directory.mkdir(parents=True, exist_ok=True)
        self.db = sqlite3.connect(self.directory / "archive.sqlite3")
        self.db.row_factory = sqlite3.Row
        self.db.execute("PRAGMA foreign_keys=ON")
        self._claims = {}
        self.db.executescript("""
            CREATE TABLE IF NOT EXISTS protocols(
                id TEXT PRIMARY KEY, definition TEXT NOT NULL);
            CREATE TABLE IF NOT EXISTS run(
                id INTEGER PRIMARY KEY CHECK(id=1), protocol TEXT NOT NULL REFERENCES protocols(id),
                budget INTEGER NOT NULL, seed INTEGER NOT NULL, status TEXT NOT NULL,
                created TEXT NOT NULL, updated TEXT NOT NULL);
            CREATE TABLE IF NOT EXISTS designs(
                id TEXT PRIMARY KEY, category TEXT NOT NULL, genome TEXT NOT NULL);
            CREATE TABLE IF NOT EXISTS births(
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                design TEXT NOT NULL REFERENCES designs(id),
                parent INTEGER REFERENCES births(id), operation TEXT NOT NULL,
                changes TEXT NOT NULL, seed INTEGER NOT NULL,
                status TEXT NOT NULL, error TEXT, created TEXT NOT NULL);
            CREATE TABLE IF NOT EXISTS evaluations(
                id INTEGER PRIMARY KEY AUTOINCREMENT, birth INTEGER NOT NULL UNIQUE REFERENCES births(id),
                protocol TEXT NOT NULL REFERENCES protocols(id), status TEXT NOT NULL,
                result TEXT, error TEXT, started TEXT NOT NULL, completed TEXT);
            CREATE TABLE IF NOT EXISTS trial_workers(
                trial INTEGER PRIMARY KEY REFERENCES evaluations(id), pid INTEGER NOT NULL, log TEXT NOT NULL);
            CREATE TABLE IF NOT EXISTS evaluation_retries(
                id INTEGER PRIMARY KEY, trial INTEGER NOT NULL REFERENCES evaluations(id),
                error TEXT, started TEXT NOT NULL, interrupted TEXT, archived_output TEXT NOT NULL,
                restarted TEXT NOT NULL);
            CREATE TABLE IF NOT EXISTS pipeline_events(
                id INTEGER PRIMARY KEY, birth INTEGER NOT NULL REFERENCES births(id),
                stage TEXT NOT NULL, detail TEXT NOT NULL, created TEXT NOT NULL);
            CREATE INDEX IF NOT EXISTS pipeline_birth ON pipeline_events(birth,id);
            CREATE TABLE IF NOT EXISTS screening_workers(
                birth INTEGER PRIMARY KEY REFERENCES births(id),pid INTEGER NOT NULL,log TEXT NOT NULL,status TEXT NOT NULL);
            CREATE TABLE IF NOT EXISTS media_errors(
                design TEXT PRIMARY KEY REFERENCES designs(id), error TEXT NOT NULL);
            CREATE TABLE IF NOT EXISTS native_proposals(
                id INTEGER PRIMARY KEY AUTOINCREMENT, parent INTEGER NOT NULL REFERENCES births(id),
                seed INTEGER NOT NULL, attempt INTEGER NOT NULL, after_trial INTEGER NOT NULL,
                status TEXT NOT NULL, summary TEXT, error TEXT, created TEXT NOT NULL);
            CREATE TABLE IF NOT EXISTS native_assemblies(
                assembly TEXT PRIMARY KEY, birth INTEGER NOT NULL REFERENCES births(id));
            CREATE TABLE IF NOT EXISTS native_actuations(
                assembly TEXT NOT NULL, controller TEXT NOT NULL, birth INTEGER NOT NULL REFERENCES births(id),
                PRIMARY KEY(assembly,controller));
            CREATE TABLE IF NOT EXISTS native_candidates(
                birth INTEGER PRIMARY KEY REFERENCES births(id), batch TEXT NOT NULL,
                directory TEXT NOT NULL, files TEXT NOT NULL);
            CREATE TABLE IF NOT EXISTS native_checks(
                id INTEGER PRIMARY KEY AUTOINCREMENT, after_trial INTEGER NOT NULL,
                allowance INTEGER NOT NULL, batch TEXT NOT NULL);
            CREATE TABLE IF NOT EXISTS reused_evaluations(
                birth INTEGER PRIMARY KEY REFERENCES births(id), source_archive TEXT NOT NULL,
                source_trial INTEGER NOT NULL, source_protocol TEXT NOT NULL, signature TEXT NOT NULL,
                result TEXT NOT NULL, completed TEXT);
            CREATE TRIGGER IF NOT EXISTS immutable_reused_evaluation BEFORE UPDATE ON reused_evaluations
            BEGIN SELECT RAISE(ABORT, 'Reused observation provenance is immutable'); END;
            CREATE TRIGGER IF NOT EXISTS chronological_parent AFTER INSERT ON births
            WHEN NEW.parent IS NOT NULL AND NEW.parent >= NEW.id
            BEGIN SELECT RAISE(ABORT, 'Birth ancestry must point backwards'); END;
            CREATE TRIGGER IF NOT EXISTS immutable_birth
            BEFORE UPDATE OF design,parent,operation,changes,seed,created ON births
            BEGIN SELECT RAISE(ABORT, 'Birth provenance is immutable'); END;
            CREATE TRIGGER IF NOT EXISTS immutable_design BEFORE UPDATE ON designs
            BEGIN SELECT RAISE(ABORT, 'Design identity is immutable'); END;
            CREATE TRIGGER IF NOT EXISTS immutable_protocol BEFORE UPDATE ON protocols
            BEGIN SELECT RAISE(ABORT, 'Evaluation protocol is immutable'); END;
            CREATE TRIGGER IF NOT EXISTS immutable_native_candidate BEFORE UPDATE ON native_candidates
            BEGIN SELECT RAISE(ABORT, 'Native candidate inputs are immutable'); END;
            CREATE TRIGGER IF NOT EXISTS immutable_native_assembly BEFORE UPDATE ON native_assemblies
            BEGIN SELECT RAISE(ABORT, 'Native physical identity is immutable'); END;
            CREATE TRIGGER IF NOT EXISTS immutable_native_actuation BEFORE UPDATE ON native_actuations
            BEGIN SELECT RAISE(ABORT, 'Native controller identity is immutable'); END;
        """)
        ensure_trial_schema(self.db)
        with self.db:
            for row in self.db.execute("""
                SELECT a.assembly,a.birth,d.genome FROM native_assemblies a
                JOIN births b ON b.id=a.birth JOIN designs d ON d.id=b.design
            """).fetchall():
                self.db.execute("INSERT OR IGNORE INTO native_actuations VALUES (?,?,?)",
                                (row["assembly"], self._native_controller(json.loads(row["genome"])), row["birth"]))

    @staticmethod
    def _native_controller(genome):
        return canonical({"polarity": 1 if genome["speed"] > 0 else -1, "maxTorque": genome["maxTorque"]})

    def initialize(self, protocol, budget, seed, resume):
        if (not isinstance(protocol, dict) or type(budget) is not int or budget < 0
                or type(seed) is not int or type(resume) is not bool):
            raise AdapterError("Archive initialization requires an integer budget/seed and an explicit resume flag.")
        identifier = ProtocolIdentity(identity(protocol)).value
        run = self.db.execute("SELECT * FROM run").fetchone()
        if run is not None:
            if not resume:
                raise AdapterError("Archive already exists; use --resume or a different output directory.")
            if (run["protocol"], run["budget"], run["seed"]) != (identifier, budget, seed):
                raise AdapterError("Resume protocol/budget/seed differs. Use a new archive for a different experiment.")
        else:
            if resume:
                raise AdapterError("Cannot resume an archive with no initialized run.")
            with self.db:
                self.db.execute("INSERT INTO protocols VALUES (?,?)", (identifier, canonical(protocol)))
                self.db.execute("INSERT INTO run VALUES (1,?,?,?,?,?,?)",
                                (identifier, budget, seed, "ready", now(), now()))
            write_json(self.directory / "protocol.json", {"id": identifier, **protocol})
        if protocol.get("execution", {}).get("simulationGateAccounting"):
            ensure_attempt_schema(self.db)
        return identifier


    def protocol(self):
        return self._protocol_record()[1]

    def protocol_identity(self):
        return self._protocol_record()[0]

    def _protocol_record(self):
        row = self.db.execute("SELECT p.id,p.definition FROM protocols p JOIN run r ON r.protocol=p.id").fetchone()
        if row is None:
            raise AdapterError("Archive has no initialized protocol.")
        definition = decode_definition(row["definition"])
        return ProtocolIdentity.from_record(row["id"], definition), definition


    def record_birth(self, genome, parent, operation, changed, status, error=None):
        foot_only = foot_count_categories(self.protocol())
        if foot_only and (genome["remote"] is not True or genome.get("towWagon", False)
                          or type(genome["pairs"]) is not int or not 1 <= genome["pairs"] <= MAX_FEET//2):
            raise AdapterError("Active search requires remote, non-towing designs with two to six logical feet.")
        identifier = design_identity(genome)
        return self._record_birth(genome, identifier, category(genome, foot_only=foot_only),
                                  parent, operation, changed, genome["seed"], status, error)

    def record_native_birth(self, manifest, *, status="generated", error=None, parent=None,
                            operation="import-motion-walker", changed=None, seed=None, native=None):
        if (self.protocol().get("grammarVersion") != "technic-motion-v3"
                or manifest["grammarVersion"] != "technic-motion-v3"):
            raise AdapterError("Native walker births require an isolated motion-v3 protocol.")
        count = logical_foot_count(manifest)
        validate_search_manifest(manifest, count)
        if seed is None:
            seed = self.db.execute("SELECT seed FROM run WHERE id=1").fetchone()[0]
        return self._record_birth(manifest["genome"], manifest["motion"]["genotypeId"], f"{count}-feet",
                                  parent, operation, changed or [], seed, status, error, native=native)

    def _record_birth(self, genome, identifier, kind, parent, operation, changed, seed, status, error, *, native=None):
        if parent is not None:
            require_identifier(parent, "parent birth")
        with self.db:
            if native is not None:
                controller = self._native_controller(genome)
                prior = self.db.execute("SELECT birth FROM native_actuations WHERE assembly=? AND controller=?",
                                        (native["assembly"], controller)).fetchone()
                if prior is not None:
                    status, error = "duplicate", f"Physical assembly and controller already recorded at birth {prior['birth']}; no trial spent."
            self.db.execute("INSERT OR IGNORE INTO designs VALUES (?,?,?)",
                            (identifier, kind, canonical(genome)))
            cursor = self.db.execute("""
                INSERT INTO births(design,parent,operation,changes,seed,status,error,created)
                VALUES (?,?,?,?,?,?,?,?)
            """, (identifier, parent, operation, canonical(changed), seed, status, error, now()))
            if native is not None:
                birth = cursor.lastrowid
                self.db.execute("INSERT OR IGNORE INTO native_assemblies VALUES (?,?)", (native["assembly"], birth))
                self.db.execute("INSERT OR IGNORE INTO native_actuations VALUES (?,?,?)",
                                (native["assembly"], controller, birth))
                self.db.execute("INSERT INTO native_candidates VALUES (?,?,?,?)",
                                (birth, native["batch"], native["directory"], canonical(native["files"])))
        return cursor.lastrowid, identifier

    def reserve(self, birth, *, attempt=None, coordinator_pid=None, claim=None, admission=None):
        from .admission import require_admission

        require_identifier(birth, "birth")
        if attempt is not None:
            require_identifier(attempt, "attempt")
        with atomic(self.db):
            require_admission(self, birth, admission)
            run = self.db.execute("SELECT * FROM run").fetchone()
            protocol = self.protocol_identity()
            used = self.db.execute("SELECT count(*) FROM evaluations").fetchone()[0]
            if attempt is None and self._has_attempts():
                used += self.db.execute(
                    "SELECT count(*) FROM simulation_attempts WHERE status='running' AND trial IS NULL").fetchone()[0]
            if used >= run["budget"]:
                raise AdapterError("Evaluation budget exhausted; refusing another simulation.")
            if attempt is not None:
                if not self.db.execute(
                        "SELECT 1 FROM work_claims WHERE kind='attempt' AND identifier=?", (attempt,)).fetchone():
                    self._claims[("attempt", attempt)] = claim_work(self.db, "attempt", attempt)
                require_claim(self.db, claim or self.work_claim("attempt", attempt), "attempt", attempt)
            cursor = self.db.execute("""
                INSERT INTO evaluations(birth,protocol,status,started) VALUES (?,?,'running',?)
            """, (birth, protocol.value, now()))
            if attempt is not None:
                updated = self.db.execute("""
                    UPDATE simulation_attempts SET trial=?,status='promoted'
                    WHERE id=? AND birth=? AND status='running' AND trial IS NULL
                """, (cursor.lastrowid, attempt, birth))
                if updated.rowcount != 1:
                    raise AdapterError("Only a running cheap attempt may reserve a full-simulation slot.")
                self.db.execute("UPDATE births SET status='generated' WHERE id=?", (birth,))
            claim = claim_work(self.db, "trial", cursor.lastrowid, coordinator_pid=coordinator_pid)
        self._claims[("trial", cursor.lastrowid)] = claim
        return cursor.lastrowid

    def _has_attempts(self):
        return self.db.execute("SELECT 1 FROM sqlite_master WHERE name='simulation_attempts'").fetchone() is not None

    def work_claim(self, kind, identifier):
        require_identifier(identifier, kind)
        return self._claims.get((kind, identifier))

    def start_attempt(self, birth, round_id, *, pid=None, coordinator_pid=None, admission=None):
        from .admission import require_admission
        from .simulation_gate import GateAttemptLimit

        require_identifier(birth, "birth")
        require_identifier(round_id, "simulation round")
        with atomic(self.db):
            require_admission(self, birth, admission)
            slots = available_slots(self.db, round_id)
            if not slots:
                raise GateAttemptLimit("Cheap simulation gate attempt cap reached; unused full-simulation allowance is retained.")
            attempt = self.db.execute("""
                INSERT INTO simulation_attempts(birth,round,slot,status,started,pid) VALUES (?,?,?,'running',?,?)
            """, (birth, round_id, slots[0], now(), pid)).lastrowid
            claim = claim_work(self.db, "attempt", attempt, coordinator_pid=coordinator_pid)
            self.db.execute("UPDATE births SET status='gating' WHERE id=?", (birth,))
        self._claims[("attempt", attempt)] = claim
        return attempt

    def finish_attempt(self, attempt, error, status, *, claim=None):
        outcome = TrialOutcome.parse(status, None, error)
        with atomic(self.db):
            require_claim(self.db, claim or self.work_claim("attempt", attempt), "attempt", attempt)
            row = self.db.execute("SELECT birth FROM simulation_attempts WHERE id=?", (attempt,)).fetchone()
            updated = self.db.execute("""
                UPDATE simulation_attempts SET status=?,error=?,completed=?
                WHERE id=? AND status='running' AND trial IS NULL
            """, (outcome.state.value, error, now(), attempt))
            if updated.rowcount != 1:
                raise AdapterError("Only a running unpromoted attempt can be finalized.")
            self.db.execute("UPDATE births SET status=?,error=? WHERE id=?",
                            ("simulation-" + outcome.state.value, error, row["birth"]))
            self.db.execute("UPDATE work_claims SET coordinator_pid=NULL WHERE kind='attempt' AND identifier=?",
                            (attempt,))

    def finish(self, evaluation, result=None, error=None, status="complete", *, claim=None):
        from .completed_observation import check_completion, require_observation

        outcome = TrialOutcome.parse(status, result, error)
        with atomic(self.db):
            claim = claim or self.work_claim("trial", evaluation)
            require_claim(self.db, claim, "trial", evaluation)
            measured = None
            if result is not None:
                checked = check_completion(self, evaluation, result, claim=claim)
                measured = require_observation(self, checked, "trial", evaluation, claim=claim)
            cursor = self.db.execute("""
                UPDATE evaluations SET status=?,result=?,error=?,completed=? WHERE id=? AND status='running'
            """, (outcome.state.value, measured, error, now(), evaluation))
            if cursor.rowcount != 1:
                raise AdapterError("Only a running trial can be finalized; existing outcomes are immutable.")
            self._sync_attempt(evaluation)
            self.db.execute("UPDATE work_claims SET coordinator_pid=NULL WHERE kind='trial' AND identifier=?",
                            (evaluation,))
            if self._has_attempts():
                self.db.execute("""
                    UPDATE work_claims SET coordinator_pid=NULL WHERE kind='attempt'
                    AND identifier IN (SELECT id FROM simulation_attempts WHERE trial=?)
                """, (evaluation,))
        self.complete_publications()

    def _sync_attempt(self, trial):
        if self._has_attempts():
            self.db.execute("""
                UPDATE simulation_attempts SET status=(SELECT status FROM evaluations WHERE id=trial),
                completed=(SELECT completed FROM evaluations WHERE id=trial),
                error=(SELECT error FROM evaluations WHERE id=trial)
                WHERE trial=? AND status IN ('promoted','interrupted')
                  AND status!=(SELECT status FROM evaluations WHERE id=trial)
            """, (trial,))

    def interrupted_trials(self):
        return self.db.execute("""
            SELECT e.id,e.birth,b.design FROM evaluations e JOIN births b ON b.id=e.birth
            JOIN run r ON r.protocol=e.protocol
            WHERE e.status='interrupted' AND e.result IS NULL ORDER BY e.id
        """).fetchall()

    def restart_trial(self, trial, birth, *, coordinator_pid=None):
        require_identifier(trial, "trial")
        require_identifier(birth, "birth")
        self.complete_publications()
        with atomic(self.db):
            row = self.db.execute("""
                SELECT e.* FROM evaluations e JOIN run r ON r.protocol=e.protocol
                WHERE e.id=? AND e.birth=? AND e.status='interrupted' AND e.result IS NULL
            """, (trial, birth)).fetchone()
            if row is None:
                raise AdapterError("Only an interrupted trial without a result can be retried under the same protocol.")
            worker = self.db.execute("SELECT pid FROM trial_workers WHERE trial=?", (trial,)).fetchone()
            if worker is not None:
                try:
                    os.kill(worker["pid"], 0)
                except ProcessLookupError:
                    pass
                else:
                    raise AdapterError(f"Simulation process {worker['pid']} for trial {trial} is still running.")
            number = self.db.execute("SELECT count(*)+1 FROM evaluation_retries WHERE trial=?", (trial,)).fetchone()[0]
            output = self.directory / "evaluations" / f"{trial:04d}"
            if (output / "result.json").exists():
                raise AdapterError("Recover the saved result before retrying this interrupted trial.")
            saved = self.directory / "interrupted-evaluations" / f"{trial:04d}" / f"attempt-{number:04d}"
            binding = {"kind": "retry", "trial": trial, "birth": birth,
                       "protocol": row["protocol"], "number": number}
            self._publication(binding).apply()
            self.db.execute("""
                INSERT INTO evaluation_retries(trial,error,started,interrupted,archived_output,restarted)
                VALUES (?,?,?,?,?,?)
            """, (trial, row["error"], row["started"], row["completed"],
                  str(saved.relative_to(self.directory)), now()))
            updated = self.db.execute("""
                UPDATE evaluations SET status='running',error=NULL,started=?,completed=NULL
                WHERE id=? AND birth=? AND protocol=? AND status='interrupted' AND result IS NULL
            """, (now(), trial, birth, row["protocol"]))
            if updated.rowcount != 1:
                raise AdapterError("Only an interrupted trial without a result can be retried under the same protocol.")
            self.db.execute("DELETE FROM trial_workers WHERE trial=?", (trial,))
            if self.db.execute("SELECT 1 FROM sqlite_master WHERE name='simulation_attempts'").fetchone():
                self.db.execute("""
                    UPDATE simulation_attempts SET status='promoted' WHERE trial=? AND status='interrupted'
                """, (trial,))
                self.db.execute("""
                    UPDATE simulation_attempts SET pid=NULL,error=NULL,completed=NULL WHERE trial=?
                """, (trial,))
            claim = claim_work(self.db, "trial", trial, coordinator_pid=coordinator_pid)
        self._claims[("trial", trial)] = claim
        self.complete_publications()
        return trial

    def _publication_plan(self, binding):
        if not isinstance(binding, dict) or binding.get("kind") not in ("promotion", "retry"):
            raise AdapterError("Unsupported archive publication binding.")
        expected = {"kind", "trial", "birth", "protocol",
                    "attempt" if binding["kind"] == "promotion" else "number"}
        if set(binding) != expected:
            raise AdapterError("Incomplete archive publication binding.")
        for name in expected - {"kind", "protocol"}:
            require_identifier(binding[name], name)
        protocol = ProtocolIdentity(binding["protocol"])
        row = self.db.execute("SELECT birth,protocol FROM evaluations WHERE id=?", (binding["trial"],)).fetchone()
        if row is None or row["birth"] != binding["birth"] or row["protocol"] != protocol.value:
            raise AdapterError("Publication belongs to another trial, birth or protocol.")
        output = Path("evaluations") / f"{binding['trial']:04d}"
        if binding["kind"] == "promotion":
            attempt = self.db.execute("SELECT birth,trial FROM simulation_attempts WHERE id=?",
                                      (binding["attempt"],)).fetchone()
            if attempt is None or (attempt["birth"], attempt["trial"]) != (binding["birth"], binding["trial"]):
                raise AdapterError("Publication attempt and trial ownership disagree.")
            source = Path("simulation-attempts") / f"{binding['attempt']:04d}"
            return [(source, output), (source.with_suffix(".log"), output.with_suffix(".log"))]
        saved = Path("interrupted-evaluations") / f"{binding['trial']:04d}" / f"attempt-{binding['number']:04d}"
        return [(output, saved / output.name), (output.with_suffix(".log"), saved / output.with_suffix(".log").name)]

    def _publication(self, binding):
        from .publication import Publication

        return Publication.prepare(self.directory, binding, self._publication_plan(binding))

    def publish_attempt(self, trial, attempt, *, claim):
        with atomic(self.db):
            require_claim(self.db, claim, "trial", trial)
            row = self.db.execute("SELECT birth,protocol,status FROM evaluations WHERE id=?", (trial,)).fetchone()
            if row is None or row["status"] not in ("running", "interrupted"):
                raise AdapterError("Only unfinished owned work can publish simulation output.")
            binding = {"kind": "promotion", "trial": trial, "birth": row["birth"],
                       "protocol": row["protocol"], "attempt": attempt}
            self._publication(binding).apply()
            log = Path("evaluations") / f"{trial:04d}.log"
            if (self.directory / log).exists():
                self.db.execute("UPDATE simulation_attempts SET log=? WHERE id=?", (log.as_posix(), attempt))
                self.db.execute("UPDATE trial_workers SET log=? WHERE trial=?", (log.as_posix(), trial))

    def complete_publications(self):
        """Acknowledge committed moves; an enclosing transaction defers acknowledgement."""
        from .publication import pending

        if self.db.in_transaction:
            return False
        with atomic(self.db):
            for publication in pending(self.directory):
                binding = publication.record["binding"]
                moves = self._publication_plan(binding)
                if [(entry["source"], entry["target"]) for entry in publication.record["moves"]] != [
                        (source.as_posix(), target.as_posix()) for source, target in moves]:
                    raise AdapterError("Publication journal paths differ from the archive-owned plan.")
                if binding["kind"] == "retry":
                    saved = str(moves[0][1].parent)
                    committed = self.db.execute(
                        "SELECT 1 FROM evaluation_retries WHERE trial=? AND archived_output=?",
                        (binding["trial"], saved)).fetchone()
                else:
                    committed = self.db.execute("""
                        SELECT 1 FROM evaluations e JOIN simulation_attempts a ON a.trial=e.id
                        WHERE e.id=? AND a.id=? AND e.status!='running' AND a.status=e.status
                    """, (binding["trial"], binding["attempt"])).fetchone()
                if committed:
                    if publication.record["phase"] != "moved":
                        publication.apply()
                    publication.acknowledge()
        return True

    def recover(self):
        self.complete_publications()
        with atomic(self.db):
            self._recover_locked()
        self.complete_publications()

    def _recover_locked(self):
        attempts = self.db.execute("SELECT 1 FROM sqlite_master WHERE name='simulation_attempts'").fetchone()
        if attempts:
            for attempt in self.db.execute(
                    "SELECT * FROM simulation_attempts WHERE status='running' AND trial IS NULL").fetchall():
                self._require_abandoned("attempt", attempt["id"])
                if attempt["pid"] is not None:
                    try:
                        os.kill(attempt["pid"], 0)
                    except ProcessLookupError:
                        pass
                    else:
                        raise AdapterError(f"Cheap simulation attempt {attempt['id']} is still running; wait before resuming.")
                message = "Cheap simulation attempt interrupted; no full-simulation slot was consumed."
                claim = claim_work(self.db, "attempt", attempt["id"])
                self.finish_attempt(attempt["id"], message, "interrupted", claim=claim)
                write_json(self.directory / "simulation-attempts" / f"{attempt['id']:04d}" / "error.json",
                           {"status": "interrupted", "error": message})
        for row in self.db.execute("""
            SELECT id,birth,status FROM evaluations
            WHERE status='running' OR (status='interrupted' AND result IS NULL)
        """).fetchall():
            output = self.directory / "evaluations" / f"{row['id']:04d}"
            if row["status"] == "interrupted" and not (output / "result.json").exists():
                continue
            self._require_abandoned("trial", row["id"])
            child = self.db.execute("SELECT pid FROM trial_workers WHERE trial=?", (row["id"],)).fetchone()
            if child is None and attempts:
                child = self.db.execute("SELECT pid FROM simulation_attempts WHERE trial=?", (row["id"],)).fetchone()
            if child is not None and child["pid"] is not None:
                try:
                    os.kill(child["pid"], 0)
                except ProcessLookupError:
                    pass
                else:
                    raise AdapterError(f"Simulation process {child['pid']} for trial {row['id']} is still running; "
                                       "wait for it to exit before resuming the dispatcher.")
            claim = claim_work(self.db, "trial", row["id"])
            output = self.directory / "evaluations" / f"{row['id']:04d}"
            if attempts:
                attempt = self.db.execute("SELECT id FROM simulation_attempts WHERE trial=?", (row["id"],)).fetchone()
                if attempt:
                    self.publish_attempt(row["id"], attempt["id"], claim=claim)
            result_file = output / "result.json"
            if result_file.exists():
                try:
                    result = json.loads(result_file.read_text())
                except json.JSONDecodeError as error:
                    message = f"Interrupted trial left incomplete result JSON: {error}"
                    if row["status"] == "running":
                        self.finish(row["id"], error=message, status="interrupted", claim=claim)
                    partial = output / "result-partial.json"
                    if partial.exists():
                        partial = output / f"result-partial-{uuid.uuid4().hex}.json"
                    if partial.exists():
                        raise AdapterError("Partial-result retention destination already exists.")
                    result_file.rename(partial)
                    write_json(output / "error.json", {"status": "interrupted", "error": message})
                    print(f"ERROR: {message}; reserved trial will restart on resume without another charge.", file=sys.stderr)
                    continue
                birth = self.db.execute("""
                    SELECT b.design,d.genome FROM births b JOIN designs d ON d.id=b.design WHERE b.id=?
                """, (row["birth"],)).fetchone()
                manifest = json.loads((self.directory / "designs" / birth["design"] / "candidate" / "manifest.json").read_text())
                if result["compatibility"]["ldrawSha256"] != manifest["ldrawSha256"]:
                    raise AdapterError("Interrupted evaluation has a mismatched result checksum.")
                if row["status"] == "running":
                    self.finish(row["id"], result, claim=claim)
                else:
                    from .completed_observation import check_completion, require_observation

                    with atomic(self.db):
                        checked = check_completion(self, row["id"], result, claim=claim, interrupted=True)
                        measured = require_observation(self, checked, "trial", row["id"], claim=claim)
                        self.db.execute("""
                            UPDATE evaluations SET status='complete',result=?,error=NULL,completed=?
                            WHERE id=? AND status='interrupted' AND result IS NULL
                        """, (measured, now(), row["id"]))
                        self._sync_attempt(row["id"])
            else:
                error = "Interrupted after budget reservation; retry on resume uses the same slot without another charge."
                self.finish(row["id"], error=error, status="interrupted", claim=claim)
                write_json(output / "error.json", {"status": "interrupted", "error": error})
        if attempts:
            with atomic(self.db):
                self.db.execute("""
                    UPDATE simulation_attempts SET status=(SELECT status FROM evaluations WHERE id=trial),
                    completed=(SELECT completed FROM evaluations WHERE id=trial),
                    error=(SELECT error FROM evaluations WHERE id=trial)
                    WHERE trial IS NOT NULL AND status='promoted'
                    AND (SELECT status FROM evaluations WHERE id=trial) != 'running'
                """)
                self.db.execute("""
                    UPDATE simulation_gate_rounds SET status='interrupted' WHERE status='running'
                    AND NOT EXISTS(SELECT 1 FROM simulation_attempts
                                   WHERE round=simulation_gate_rounds.id AND status IN ('running','promoted'))
                """)

    def _require_abandoned(self, kind, identifier):
        row = self.db.execute(
            "SELECT coordinator_pid FROM work_claims WHERE kind=? AND identifier=?", (kind, identifier)).fetchone()
        if row is not None and row[0] is not None:
            try:
                os.kill(row[0], 0)
            except ProcessLookupError:
                pass
            else:
                raise AdapterError(f"Simulation coordinator {row[0]} for {kind} {identifier} is still running.")

    def set_status(self, status):
        with self.db:
            self.db.execute("UPDATE run SET status=?,updated=? WHERE id=1", (status, now()))


@contextlib.contextmanager
def locked(directory):
    import fcntl

    directory.mkdir(parents=True, exist_ok=True)
    with (directory / ".runner.lock").open("a") as handle:
        try:
            fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            raise AdapterError("Another evolution runner owns this archive.") from error
        try:
            yield
        finally:
            fcntl.flock(handle, fcntl.LOCK_UN)
