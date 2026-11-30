"""Presentation-only candidate stages and bounded live pipeline snapshots."""

from collections import Counter
from contextlib import contextmanager
from datetime import datetime, timezone
from dataclasses import dataclass, replace
from enum import Enum
import json
import os
import sys

from .errors import AdapterError
from .selection import is_qualified
from .screening_reports import rejection_detail, rejections, screening_progress
from .media_artifacts import animation_directory, artifact_provenance

STAGES = {
    "planning": "Planning / selecting edits",
    "building": "Building / realization attempts",
    "generating": "Generating",
    "queued": "Pending / awaiting screening",
    "screening": "Screening",
    "screened": "Screened / awaiting preflight",
    "preflight": "Final preflight",
    "ready": "Ready for simulation",
    "gating": "Cheap simulation gate",
    "simulating": "Simulating",
    "paused": "Paused",
    "user-parent": "User-contributed parent (unmeasured)",
}


class PipelineStage(str, Enum):
    QUEUED = "queued"
    PLANNING = "planning"
    BUILDING = "building"
    GENERATING = "generating"
    SCREENING = "screening"
    SCREENED = "screened"
    PREFLIGHT = "preflight"
    READY = "ready"
    GATING = "gating"
    SIMULATING = "simulating"
    PAUSED = "paused"
    USER_PARENT = "user-parent"
    COMPLETE = "complete"
    REJECTED = "rejected"
    FAILED = "failed"
    INTERRUPTED = "interrupted"
    DUPLICATE = "duplicate"
    CARRIED_FORWARD = "motion-carried-forward"


class CandidateLifecycle(str, Enum):
    PENDING = "pending"
    CONSTRUCTING = "constructing"
    ADMISSION = "admission"
    READY = "ready"
    EVALUATING = "evaluating"
    COMPLETE = "complete"
    REJECTED = "rejected"
    FAILED = "failed"
    INTERRUPTED = "interrupted"
    DUPLICATE = "duplicate"
    CARRIED_FORWARD = "motion-carried-forward"
    UNMEASURED_PARENT = "unmeasured-parent"


class ActivityKind(str, Enum):
    CONSTRUCTION = "construction"
    SCREENING = "screening"
    PREFIX = "simulation-prefix"
    SIMULATION = "simulation"
    PREVIEW = "assembly-preview"
    ANIMATION = "animation"


class ActivityStatus(str, Enum):
    QUEUED = "queued"
    RUNNING = "running"
    PAUSED = "paused"
    COMPLETE = "complete"
    FAILED = "failed"


@dataclass(frozen=True)
class PipelineActivity:
    kind: ActivityKind
    status: ActivityStatus
    error: str | None = None

    @property
    def item(self):
        return {"kind": self.kind.value, "status": self.status.value, "error": self.error}


class GeometryRole(str, Enum):
    CURRENT_PROOF = "current-proof"
    RETAINED_PROOF = "retained-proof"
    COUNTERFACTUAL = "counterfactual"
    UNBOUND = "unbound"


@dataclass(frozen=True)
class GeometryCheckpoint:
    role: GeometryRole
    request: str | None
    node: str | None
    updated: str | None

    def __post_init__(self):
        if self.role is not GeometryRole.UNBOUND and any(
                not isinstance(value, str) or len(value) != 64 for value in (self.request, self.node)):
            raise AdapterError("Bound construction geometry requires request and proof-node identities.")

    @property
    def item(self):
        return {"role": self.role.value, "requestId": self.request, "node": self.node, "updated": self.updated}


def lifecycle(stage: PipelineStage) -> CandidateLifecycle:
    return {
        PipelineStage.QUEUED: CandidateLifecycle.PENDING,
        PipelineStage.PLANNING: CandidateLifecycle.CONSTRUCTING,
        PipelineStage.BUILDING: CandidateLifecycle.CONSTRUCTING,
        PipelineStage.GENERATING: CandidateLifecycle.CONSTRUCTING,
        PipelineStage.SCREENING: CandidateLifecycle.ADMISSION,
        PipelineStage.SCREENED: CandidateLifecycle.ADMISSION,
        PipelineStage.PREFLIGHT: CandidateLifecycle.ADMISSION,
        PipelineStage.READY: CandidateLifecycle.READY,
        PipelineStage.GATING: CandidateLifecycle.EVALUATING,
        PipelineStage.SIMULATING: CandidateLifecycle.EVALUATING,
        PipelineStage.PAUSED: CandidateLifecycle.INTERRUPTED,
        PipelineStage.USER_PARENT: CandidateLifecycle.UNMEASURED_PARENT,
        PipelineStage.COMPLETE: CandidateLifecycle.COMPLETE,
        PipelineStage.REJECTED: CandidateLifecycle.REJECTED,
        PipelineStage.FAILED: CandidateLifecycle.FAILED,
        PipelineStage.INTERRUPTED: CandidateLifecycle.INTERRUPTED,
        PipelineStage.DUPLICATE: CandidateLifecycle.DUPLICATE,
        PipelineStage.CARRIED_FORWARD: CandidateLifecycle.CARRIED_FORWARD,
    }[stage]


def parse_stage(status):
    aliases = {name: PipelineStage.REJECTED for name in (
        "generation-rejected", "construction-rejected", "screening-rejected",
        "compatibility-rejected", "mass-layout-rejected", "evaluation-envelope-rejected",
        "simulation-rejected")}
    aliases.update({name: PipelineStage.INTERRUPTED for name in (
        "construction-interrupted", "simulation-interrupted")})
    aliases["evaluated"] = PipelineStage.COMPLETE
    try:
        return aliases[status] if status in aliases else PipelineStage(status)
    except ValueError as error:
        raise AdapterError(f"Unknown pipeline lifecycle state: {status}.") from error


def activities(item, stage, running):
    work = {
        PipelineStage.PLANNING: ActivityKind.CONSTRUCTION,
        PipelineStage.BUILDING: ActivityKind.CONSTRUCTION,
        PipelineStage.GENERATING: ActivityKind.CONSTRUCTION,
        PipelineStage.SCREENING: ActivityKind.SCREENING,
        PipelineStage.PREFLIGHT: ActivityKind.SCREENING,
        PipelineStage.GATING: ActivityKind.PREFIX,
        PipelineStage.SIMULATING: ActivityKind.SIMULATION,
    }
    result = []
    if stage in work:
        result.append(PipelineActivity(work[stage], ActivityStatus.RUNNING if running else ActivityStatus.PAUSED))
    for kind, status, error in (
        (ActivityKind.PREVIEW, item.get("previewStatus"), item.get("previewError")),
        (ActivityKind.ANIMATION, (item.get("animation") or {}).get("status"),
         (item.get("animation") or {}).get("error")),
    ):
        if status is not None:
            try:
                state = ActivityStatus.RUNNING if status == "rendering" else ActivityStatus(status)
            except ValueError as error:
                raise AdapterError(f"Unknown {kind.value} activity state: {status}.") from error
            result.append(PipelineActivity(kind, state, error))
    return tuple(result)


def candidate_stages(status, *, event=None, trial=None, prefix=None, running=True):
    stage = event or "queued"
    if trial is not None:
        stage = "simulating" if trial == "running" else trial
    elif prefix is not None:
        stage = "gating" if prefix == "running" else prefix
    elif status != "generated":
        stage = status
    recorded = stage
    if (status == "generated" and trial is None and prefix is None and not running
            and stage in ("screening", "screened", "preflight", "ready")):
        stage = "paused"
    return recorded, stage


def geometry_provenance(item):
    live = (item.get("construction") or {}).get("live") or {}
    inspection = live.get("inspection")
    previous = live.get("previousInspection")
    checkpoint = None
    if inspection is not None or previous is not None:
        current = inspection is not None
        node = live.get("node") if current else previous.get("node")
        kind = GeometryRole.CURRENT_PROOF if current else GeometryRole.RETAINED_PROOF
        selected = inspection if current else previous["inspection"]
        if selected.get("goal") == "conflict-reduction":
            kind = GeometryRole.COUNTERFACTUAL
        if not node or not live.get("requestId"):
            kind = GeometryRole.UNBOUND
        checkpoint = GeometryCheckpoint(
            kind, live.get("requestId"), node,
            live.get("inspectionUpdated") if current else previous.get("updated")).item
    return {
        "preview": {**(item.get("previewArtifact") or {}),
                    "role": "parent" if item.get("parentPreview") else "saved-candidate",
                    "design": item.get("design")},
        "animation": item.get("animationArtifact"),
        "checkpoint": checkpoint,
        "admissionEvidence": False,
    }


@dataclass(frozen=True)
class PipelineEntry:
    key: str
    stage: PipelineStage
    details: dict
    lifecycle: CandidateLifecycle
    activities: tuple[PipelineActivity, ...]

    def __post_init__(self):
        if not isinstance(self.stage, PipelineStage):
            raise AdapterError("Pipeline entries require a typed lifecycle stage.")

    @property
    def item(self):
        return {**self.details, "key": self.key, "stage": self.stage.value,
                "lifecycle": self.lifecycle.value, "activities": [activity.item for activity in self.activities]}

    @classmethod
    def from_item(cls, item, *, running=True):
        status = item["stage"]
        stage = parse_stage(status)
        recorded = parse_stage(item.get("recordedStage", status))
        details = {key: value for key, value in item.items() if key not in ("key", "stage")}
        return cls(item["key"], stage, {**details, "status": status, "geometry": geometry_provenance(item)},
                   lifecycle(recorded), activities(item, recorded, running))


def construction_progress(directory, proposal, summary):
    path = directory / "proposals" / f"{proposal:06d}" / "construction-progress.json"
    events = []
    if path.is_file():
        try:
            document = json.loads(path.read_text())
        except json.JSONDecodeError as error:
            raise AdapterError(f"Invalid construction progress for proposal {proposal}: {error}") from error
        if not isinstance(document, dict):
            raise AdapterError(f"Invalid construction progress for proposal {proposal}.")
        events = document.get("events")
        if document.get("schemaVersion") != 1 or not isinstance(events, list) or not events:
            raise AdapterError(f"Invalid construction progress for proposal {proposal}.")
        for event in events:
            if (not isinstance(event, dict) or event.get("stage") not in ("planning", "building")
                    or event.get("status") not in ("running", "complete", "rejected", "duplicate")
                    or type(event.get("attempt")) is not int or event["attempt"] < 0
                    or not isinstance(event.get("detail"), str)):
                raise AdapterError(f"Invalid construction event for proposal {proposal}.")
    report = directory / "proposals" / f"{proposal:06d}" / "candidates.json"
    tracked = bool(events)
    if not tracked:
        events = [{"stage": "saved realization", "status": "rejected", "attempt": rejected["attempt"],
                   "detail": json.dumps(rejected["decision"])} for rejected in summary.get("rejected", [])
                  if "attempt" in rejected and "decision" in rejected]
    return {"tracked": tracked, "events": events[-24:], "operation": summary.get("operation"),
            "counts": summary.get("counts"), "report": str(report.relative_to(directory)) if report.is_file()
            else str(path.relative_to(directory)) if tracked else None}


def motion_construction_progress(directory, root, *, running):
    snapshots = sorted(root.glob("attempt-*/construction-live.json"))
    if not snapshots:
        return None
    path = snapshots[-1]
    try:
        live = json.loads(path.read_text())
        if (live["schemaVersion"] != 1 or live["dynamicTrials"] != 0
                or not isinstance(live["requestId"], str) or len(live["requestId"]) != 64
                or not isinstance(live["status"], str)
                or not isinstance(live["proof"]["goals"], list) or not isinstance(live["proof"]["steps"], list)
                or not isinstance(live["search"]["visited"], int)):
            raise ValueError("Invalid construction snapshot contract.")
        datetime.fromisoformat(live["updated"])
    except (KeyError, TypeError, ValueError) as error:
        raise AdapterError(f"Invalid live construction snapshot: {path}: {error}") from error
    live["workerRunning"] = running and live["status"] == "searching"
    result_path = root / "result.json"
    attempts = json.loads(result_path.read_text())["attempts"] if result_path.is_file() else []
    return {
        "tracked": True, "events": [], "operation": "motion-first-construction", "counts": None,
        "report": str(result_path.relative_to(directory)) if result_path.is_file() else None,
        "live": live, "liveReport": str(path.relative_to(directory)),
        "eventLog": str(path.with_name("construction-events.jsonl").relative_to(directory)),
        "attempts": attempts,
    }


def ensure_schema(db):
    db.execute("""CREATE TABLE IF NOT EXISTS pipeline_events(
        id INTEGER PRIMARY KEY, birth INTEGER NOT NULL REFERENCES births(id),
        stage TEXT NOT NULL, detail TEXT NOT NULL, created TEXT NOT NULL)""")
    db.execute("CREATE INDEX IF NOT EXISTS pipeline_birth ON pipeline_events(birth,id)")
    db.execute("""CREATE TABLE IF NOT EXISTS screening_workers(
        birth INTEGER PRIMARY KEY REFERENCES births(id),pid INTEGER NOT NULL,log TEXT NOT NULL,status TEXT NOT NULL)""")
    db.execute("""CREATE TABLE IF NOT EXISTS pipeline_startup(
        id INTEGER PRIMARY KEY, batch INTEGER NOT NULL, task TEXT NOT NULL,
        kind TEXT NOT NULL, label TEXT NOT NULL, status TEXT NOT NULL, detail TEXT NOT NULL,
        birth INTEGER REFERENCES births(id), pid INTEGER NOT NULL, log TEXT,
        started TEXT, completed TEXT, UNIQUE(batch,task))""")
    db.commit()


def begin_startup(archive):
    ensure_schema(archive.db)
    batch = archive.db.execute("SELECT coalesce(max(batch),0)+1 FROM pipeline_startup").fetchone()[0]
    queue_startup(archive, batch, [
        ("candidates", "startup", "Preparing immutable candidates"),
        ("observations", "startup", "Restoring retained measurements"),
        ("contributions", "startup", "Queuing user contributions"),
        ("recovery", "startup", "Recovering interrupted candidate work"),
    ])
    return batch


def queue_startup(archive, batch, tasks):
    log = None
    if archive.db.execute("SELECT 1 FROM sqlite_master WHERE name='episodes'").fetchone():
        episode = archive.db.execute("SELECT log FROM episodes ORDER BY id DESC LIMIT 1").fetchone()
        log = episode["log"] if episode else None
    with archive.db:
        archive.db.executemany("""
            INSERT INTO pipeline_startup(batch,task,kind,label,status,detail,pid,log)
            VALUES (?,?,?,?,'queued','',?,?)
        """, [(batch, task, kind, label, os.getpid(), log) for task, kind, label in tasks])


def update_startup(archive, batch, task, status, detail="", birth=None):
    if status not in ("running", "complete", "rejected", "failed", "interrupted"):
        raise AdapterError(f"Invalid startup outcome: {status}.")
    timestamp = datetime.now(timezone.utc).isoformat()
    with archive.db:
        row = archive.db.execute("SELECT status FROM pipeline_startup WHERE batch=? AND task=?",
                                 (batch, task)).fetchone()
        expected = "queued" if status == "running" else "running"
        if row is None or row["status"] != expected:
            raise AdapterError(f"Startup task {task} cannot transition to {status}.")
        archive.db.execute("""
            UPDATE pipeline_startup SET status=?,detail=?,birth=?,
                started=coalesce(started,?),completed=? WHERE batch=? AND task=?
        """, (status, detail, birth, timestamp, None if status == "running" else timestamp, batch, task))


def startup_detail(archive, batch, task, detail):
    with archive.db:
        row = archive.db.execute("""
            UPDATE pipeline_startup SET detail=? WHERE batch=? AND task=? AND status='running'
        """, (detail, batch, task))
        if row.rowcount != 1:
            raise AdapterError(f"Startup task {task} is not running; cannot report progress.")


@contextmanager
def startup_step(archive, batch, task):
    update_startup(archive, batch, task, "running")
    outcome = {"status": "complete", "detail": "", "birth": None}
    completed = False
    try:
        yield outcome
        completed = True
    finally:
        error = None if completed else sys.exc_info()[1]
        update_startup(archive, batch, task, "failed" if error is not None else outcome["status"],
                       str(error) if error is not None else outcome["detail"], outcome["birth"])


def startup_snapshot(db, running, directory=None, *, admissions=False):
    if not db.execute("SELECT 1 FROM sqlite_master WHERE name='pipeline_startup'").fetchone():
        return {"tracked": False, "items": [], "counts": {}}
    condition = """kind='admission' AND id=(SELECT max(id) FROM pipeline_startup other
        WHERE other.kind='admission' AND other.task=pipeline_startup.task)""" if admissions else \
        "batch=(SELECT max(batch) FROM pipeline_startup)"
    rows = db.execute(f"SELECT * FROM pipeline_startup WHERE {condition} ORDER BY id").fetchall()
    latest_batch = db.execute("SELECT max(batch) FROM pipeline_startup").fetchone()[0]
    current = datetime.now(timezone.utc)
    items, counts = [], Counter()
    for row in rows:
        status = row["status"]
        if status in ("queued", "running") and (not running or row["batch"] != latest_batch):
            status = "interrupted"
        elapsed = None
        if row["started"] and (row["completed"] or status == "running"):
            end = datetime.fromisoformat(row["completed"]) if row["completed"] else current
            elapsed = max(0, (end-datetime.fromisoformat(row["started"])).total_seconds())
        counts[status] += 1
        items.append({
            "key": f"startup-{row['batch']}-{row['task']}", "label": row["label"], "kind": row["kind"],
            "status": status, "detail": row["detail"], "birth": row["birth"],
            "history": f"history/{row['birth']:04d}.html" if row["birth"] is not None else None,
            "pid": row["pid"], "log": row["log"], "started": row["started"],
            "completed": row["completed"], "elapsedSeconds": elapsed,
        })
        if directory is not None and row["kind"] == "admission":
            items[-1]["screening"] = screening_progress(
                directory / "user-admissions" / row["task"], running=running and status == "running")
            birth = db.execute("SELECT design FROM births WHERE id=?", (row["birth"],)).fetchone()
            items[-1]["visuals"] = visuals(directory, birth["design"]) if birth else {}
            items[-1]["construction"] = motion_construction_progress(
                directory, directory / "user-motion-builds" / row["task"],
                running=running and status == "running" and row["detail"].partition(":")[0] in ("planning", "building"))
    return {"tracked": bool(rows), "items": items, "counts": dict(counts)}


def record(archive, birth, stage, detail=""):
    if stage not in {*STAGES, "rejected"}:
        raise AdapterError(f"Unknown pipeline stage: {stage}.")
    with archive.db:
        archive.db.execute("INSERT INTO pipeline_events(birth,stage,detail,created) VALUES (?,?,?,?)",
                           (birth, stage, detail, datetime.now(timezone.utc).isoformat()))


def screening_observer(archive):
    def observe(design, report=None):
        row = archive.db.execute("""
            SELECT b.id FROM births b WHERE b.design=? AND b.status='generated'
            AND NOT EXISTS(SELECT 1 FROM evaluations e WHERE e.birth=b.id)
            AND NOT EXISTS(SELECT 1 FROM reused_evaluations r WHERE r.birth=b.id)
            ORDER BY b.id DESC LIMIT 1""", (design,)).fetchone()
        if row is None:
            return
        if report is None:
            record(archive, row["id"], "screening", "Load-only reconstruction and initial-contact checks.")
        else:
            status = report.get("previousStatus", report["status"])
            outcomes = {"ready-for-dynamics": "screened", "deferred": "queued",
                        "reconstructed-not-loaded": "queued", "rejected": "rejected"}
            if status not in outcomes:
                raise AdapterError(f"Unknown screening outcome: {status}.")
            stage = outcomes[status]
            record(archive, row["id"], stage, rejection_detail(report) if stage == "rejected"
                   else report.get("error", status))
    return observe


def visuals(directory, design):
    from .gallery import media_directory, relative

    root = directory / "designs" / design
    image = media_directory(root) / "walker-v2.png"
    diagram = root / "candidate/cycle.svg"
    page = directory / "index.html"
    return {
        "assembly": relative(image, page) if image.is_file() else None,
        "diagram": relative(diagram, page) if diagram.is_file() else None,
    }


def preview_artifact(directory, design):
    from .gallery import media_directory

    root = directory / "designs" / design
    return artifact_provenance(root, media_directory(root))


def qualified_walkers(db, directory, *, prefix="", version=None):
    from .gallery import display_result, relative

    jobs = ("render_jobs" if db.execute(
        "SELECT 1 FROM sqlite_master WHERE name='render_jobs'").fetchone()
        else "(SELECT NULL AS evaluation,NULL AS status,NULL AS error WHERE 0)")
    items = []
    for row in db.execute(f"""
        SELECT e.id AS trial,e.birth,e.result,e.completed,b.design,d.category,d.genome,p.definition,
               j.status AS animation_status,j.error AS animation_error
        FROM evaluations e JOIN births b ON b.id=e.birth JOIN designs d ON d.id=b.design
        JOIN protocols p ON p.id=e.protocol JOIN run r ON r.protocol=e.protocol
        LEFT JOIN {jobs} j ON j.evaluation=e.id
        WHERE e.status='complete' ORDER BY e.id DESC
    """):
        result = display_result(row, json.loads(row["definition"]))
        if not is_qualified(result):
            continue
        animation = animation_directory(directory, row["design"], row["trial"])
        video = animation / "walker-v2-anchored.mp4"
        item = {
            "key": f"qualified-{version or 'local'}-{row['birth']}", "birth": row["birth"],
            "trial": row["trial"], "design": row["design"], "category": row["category"],
            "stage": "qualified", "history": f"history/{row['birth']:04d}.html",
            "visuals": visuals(directory, row["design"]), "prefix": prefix, "version": version,
            "previewArtifact": preview_artifact(directory, row["design"]),
            "animationArtifact": artifact_provenance(directory / "designs" / row["design"], animation),
            "updated": row["completed"],
            "qualification": {"qualified": True, "rejectionReasons": []},
            "speedMmPerSecond": 1000 * result["metrics"]["speedMetersPerSecond"],
            "forwardMeters": result["metrics"].get("directedForwardMeters", result["metrics"]["forwardMeters"]),
            "forwardConvention": result.get("forwardConvention"),
            "video": relative(video, directory / "index.html") if video.is_file() else None,
            "animation": {"status": row["animation_status"], "error": row["animation_error"]}
                         if row["animation_status"] is not None else None,
        }
        item.update(lifecycle=CandidateLifecycle.COMPLETE.value,
                    activities=[activity.item for activity in activities(item, PipelineStage.COMPLETE, False)],
                    geometry=geometry_provenance(item))
        items.append(item)
    return items


def recent_qualified(items, limit=12):
    by_design = {}
    for item in sorted(items, key=lambda item: (item["updated"] or "", item["birth"]), reverse=True):
        by_design.setdefault(item["design"], item)
    return {"count": len(by_design), "items": list(by_design.values())[:limit]}


def compact_walker(item, names):
    return {
        **{key: item[key] for key in ("key", "birth", "history", "stage", "visuals")},
        "name": (f"Proposal {item['proposal']} (parent B{item['birth']})" if item.get("proposal")
                 else item.get("name") or names.get(item["birth"], f"Birth {item['birth']}")),
        "parentPreview": bool(item.get("parentPreview")),
        "qualification": item.get("qualification"),
        "contributions": item.get("contributions", []),
        "animation": item.get("animation"),
        "lifecycle": item.get("lifecycle"),
        "activities": item.get("activities", []),
        "geometry": item.get("geometry"),
    }


def snapshot(db, directory, *, running, tracked, limit=8):
    if db.in_transaction:
        return _snapshot(db, directory, running=running, tracked=tracked, limit=limit)
    db.execute("BEGIN")
    try:
        return _snapshot(db, directory, running=running, tracked=tracked, limit=limit)
    finally:
        db.rollback()


def _snapshot(db, directory, *, running, tracked, limit):
    from .gallery import display_result

    rejected = rejections(directory)
    protocol = json.loads(db.execute("""
        SELECT p.definition FROM protocols p JOIN run r ON r.protocol=p.id WHERE r.id=1""").fetchone()[0])
    attempts = ("simulation_attempts" if db.execute(
        "SELECT 1 FROM sqlite_master WHERE name='simulation_attempts'").fetchone()
        else "(SELECT NULL AS id,NULL AS birth,NULL AS status,NULL AS error,NULL AS pid,NULL AS log WHERE 0)")
    rows = db.execute(f"""
        SELECT b.id,b.design,b.status,b.parent,b.error,b.created,d.category,d.genome,
               e.id AS trial,e.status AS trial_status,e.error AS trial_error,e.result AS trial_result,
               coalesce(w.pid,a.pid,CASE WHEN s.status='running' THEN s.pid END) AS pid,
               coalesce(w.log,a.log,s.log) AS log,p.stage AS pipeline_stage,p.detail AS pipeline_detail,
               a.id AS gate_attempt,a.status AS gate_status,a.error AS gate_error,
               j.status AS preview_status,j.error AS preview_error,
               r.status AS animation_status,r.error AS animation_error,
               e.completed AS measured_at,p.created AS stage_at
        FROM births b JOIN designs d ON d.id=b.design
        LEFT JOIN evaluations e ON e.birth=b.id
        LEFT JOIN {attempts} a ON a.birth=b.id
        LEFT JOIN trial_workers w ON w.trial=e.id
        LEFT JOIN screening_workers s ON s.birth=b.id
        LEFT JOIN pipeline_events p ON p.id=(SELECT max(id) FROM pipeline_events WHERE birth=b.id)
        LEFT JOIN assembly_previews j ON j.design=b.design
        LEFT JOIN render_jobs r ON r.evaluation=e.id
        WHERE NOT EXISTS(SELECT 1 FROM reused_evaluations o WHERE o.birth=b.id)
        ORDER BY b.id DESC""").fetchall()
    entries = {}

    def add(item):
        if item.get("design"):
            item["previewArtifact"] = preview_artifact(directory, item["design"])
            if item.get("trial"):
                item["animationArtifact"] = artifact_provenance(
                    directory / "designs" / item["design"],
                    animation_directory(directory, item["design"], item["trial"]))
        entry = PipelineEntry.from_item(item, running=running)
        if entry.key in entries:
            raise AdapterError(f"Duplicate pipeline identity: {entry.key}.")
        entries[entry.key] = entry
    names = {}
    contribution_births, contributions = {}, {}
    contribution_records = {}
    if db.execute("SELECT 1 FROM sqlite_master WHERE name='user_pool_entries'").fetchone():
        for row in db.execute("SELECT * FROM user_pool_entries ORDER BY contribution"):
            contribution_records[row["contribution"]] = dict(row)
            if row["birth"] is None:
                continue
            contribution_births[row["contribution"]] = row["birth"]
            contributions.setdefault(row["birth"], []).append(row["contribution"])
            label = json.loads(row["provenance"])["label"]
            names[row["birth"]] = f"{names[row['birth']]} / {label}" if row["birth"] in names else label
    repairs = {}
    for child in db.execute("""
        SELECT id,parent,status FROM births
        WHERE operation='repair-realization' AND parent IS NOT NULL ORDER BY id
    """):
        repairs.setdefault(child["parent"], []).append({
            "birth": child["id"], "status": child["status"],
            "history": f"history/{child['id']:04d}.html",
        })
    proposals, by_design = {}, {}
    for proposal in db.execute("SELECT id,parent,status,summary,error FROM native_proposals ORDER BY id DESC LIMIT 64"):
        summary = json.loads(proposal["summary"]) if proposal["summary"] else {}
        progress = construction_progress(directory, proposal["id"], summary)
        proposals[proposal["id"]] = (proposal, progress)
        for generated in summary.get("generated", []):
            by_design.setdefault((proposal["parent"], generated["genotypeId"]), progress)
    for row in rows:
        recorded_stage, stage = candidate_stages(
            row["status"], event=row["pipeline_stage"], trial=row["trial_status"],
            prefix=row["gate_status"], running=running)
        detail = row["pipeline_detail"] if stage == row["pipeline_stage"] else {
            "simulating": "Simulation running.",
            "gating": "Cheap prefix running; no full-simulation slot reserved.",
            "complete": "Simulation completed.",
            "paused": "Pipeline paused.",
        }.get(stage, "")
        item = {
            "key": f"birth-{row['id']}", "birth": row["id"], "design": row["design"],
            "category": row["category"], "stage": stage, "trial": row["trial"],
            "recordedStage": recorded_stage,
            "pid": row["pid"], "log": row["log"],
            "detail": row["trial_error"] or row["gate_error"] or row["error"] or detail or "",
            "gateAttempt": row["gate_attempt"],
            "visuals": visuals(directory, row["design"]),
            "previewStatus": row["preview_status"],
            "previewError": row["preview_error"],
            "animation": {"status": row["animation_status"], "error": row["animation_error"]}
                         if row["animation_status"] is not None else None,
            "history": f"history/{row['id']:04d}.html",
            "updated": row["measured_at"] or row["stage_at"] or row["created"],
            "qualification": None,
            "construction": motion_construction_progress(
                directory, directory / "motion-builds" / f"{row['id']:06d}",
                running=running and stage == "building") or by_design.get((row["parent"], row["design"])),
            "contributions": contributions.get(row["id"], []),
            "name": names.get(row["id"]),
            "repairs": repairs.get(row["id"], []),
        }
        for folder in (directory / "preflight-isolated" / f"{row['id']:06d}", directory / "preflight"):
            progress = screening_progress(folder, genotype=row["design"],
                                          running=running and stage in ("screening", "preflight"))
            if progress["checks"]:
                item["screening"] = progress
                break
        if row["trial_status"] == "complete":
            if row["trial_result"] is None:
                raise AdapterError(f"Completed trial {row['trial']} has no recorded result.")
            result = display_result({"result": row["trial_result"], "genome": row["genome"]}, protocol)
            item["qualification"] = {
                "qualified": is_qualified(result),
                "rejectionReasons": result["metrics"]["rankingRejectionReasons"],
            }
        elif row["gate_status"] == "rejected":
            path = directory / "simulation-attempts" / f"{row['gate_attempt']:04d}" / "simulation-gate.json"
            report = json.loads(path.read_text())
            reasons = report.get("reasons")
            if report.get("status") != "rejected" or not isinstance(reasons, list) or not reasons:
                raise AdapterError(f"Cheap attempt {row['gate_attempt']} has no valid rejection evidence.")
            item["qualification"] = {"qualified": False, "rejectionReasons": reasons}
            item["report"] = str(path.relative_to(directory))
        if row["status"] == "screening-rejected" or (stage == "rejected" and row["gate_status"] != "rejected"):
            if info := rejected.get(row["design"]):
                item["detail"] = info["detail"]
                item["report"] = info["report"]
        add(item)
    for row in db.execute("""
        SELECT p.id,p.parent,p.summary,p.status,p.error,p.created,d.id AS design,d.category FROM native_proposals p
        JOIN births b ON b.id=p.parent JOIN designs d ON d.id=b.design
        ORDER BY p.id DESC LIMIT 64"""):
        summary = json.loads(row["summary"]) if row["summary"] else {}
        if row["status"] != "running" and summary.get("generated"):
            continue
        progress = proposals[row["id"]][1]
        recorded_stage = progress["events"][-1]["stage"] if progress["tracked"] else "generating"
        stage = recorded_stage if running else "paused"
        if row["status"] != "running":
            stage = recorded_stage = row["status"]
        item = {
            "key": f"proposal-{row['id']}", "proposal": row["id"], "birth": row["parent"],
            "design": row["design"], "category": row["category"], "stage": stage,
            "recordedStage": recorded_stage,
            "detail": row["error"] or (progress["events"][-1]["detail"] if progress["tracked"]
                                      else summary.get("operation", "Selecting and realizing a mutation.")),
            "visuals": visuals(directory, row["design"]), "parentPreview": True,
            "history": f"forest.html#proposal-{row['id']}", "log": None, "pid": None,
            "previewStatus": None, "previewError": None,
            "construction": progress, "updated": row["created"],
        }
        add(item)
    startup = startup_snapshot(db, running, directory)
    admissions = startup_snapshot(db, running, directory, admissions=True)["items"]
    owned_births = {entry.item["birth"] for entry in entries.values() if not entry.item.get("proposal")}
    represented = set()
    for admission in admissions:
        task = admission["key"].split("-", 2)[2]
        represented.add(task)
        birth = contribution_births.get(task, admission["birth"])
        if birth in owned_births:
            owner = next(entry for entry in entries.values()
                         if entry.item["birth"] == birth and not entry.item.get("proposal"))
            linked = owner.details.get("contributions", [])
            if task not in linked:
                entries[owner.key] = replace(owner, details={
                    **owner.details, "contributions": [*linked, task],
                    "name": owner.details.get("name") or admission["label"],
                })
            continue
        if admission["status"] == "running":
            stage = admission["detail"].partition(":")[0]
            if stage not in ("planning", "building", "screening"):
                stage = "planning"
        else:
            stage = {"queued": "queued", "complete": "user-parent", "interrupted": "paused"}.get(
                admission["status"], admission["status"])
        item = {
            "key": f"contribution-{task}", "birth": birth, "history": admission["history"], "stage": stage,
            "name": admission["label"], "category": "Contribution admission",
            "pid": admission["pid"], "log": admission["log"], "detail": admission["detail"],
            "visuals": admission.get("visuals", {}), "screening": admission.get("screening"),
            "qualification": None, "trial": None, "contributions": [task],
            "construction": admission.get("construction"),
            "updated": admission["completed"] or admission["started"] or "",
        }
        add(item)
    for contribution, row in contribution_records.items():
        if contribution in represented or row["birth"] in owned_births:
            continue
        birth = row["birth"]
        design = db.execute("SELECT design FROM births WHERE id=?", (birth,)).fetchone()
        stage = {"eligible": "user-parent", "interrupted": "paused"}.get(row["status"], row["status"])
        add({
            "key": f"contribution-{contribution}", "birth": birth, "stage": stage,
            "name": json.loads(row["provenance"])["label"], "category": "Contribution admission",
            "history": f"history/{birth:04d}.html" if birth is not None else None,
            "detail": row["error"] or "Retained contribution admission.", "updated": "",
            "visuals": visuals(directory, design["design"]) if design else {}, "contributions": [contribution],
            "pid": None, "log": None, "trial": None, "qualification": None,
        })
    groups = {stage: [] for stage in STAGES}
    recent, counts, owners = [], Counter(), {}
    for entry in entries.values():
        counts[entry.stage.value] += 1
        if entry.stage.value in groups:
            groups[entry.stage.value].append(entry.item)
        else:
            recent.append(entry.item)
        for contribution in entry.item.get("contributions", []):
            if contribution in owners:
                raise AdapterError(f"Contribution {contribution} has multiple pipeline owners.")
            owners[contribution] = entry.key
    if set(owners) != set(contribution_records) | represented:
        raise AdapterError("The pipeline projection omitted a known contribution identity.")
    recent.sort(key=lambda item: item["updated"], reverse=True)
    def order(item):
        return item["birth"] is None, item["birth"] or 0, item["key"]
    return {
        "tracked": tracked,
        "ownershipVersion": 1,
        "entries": [entry.item for entry in entries.values()],
        "qualified": recent_qualified(qualified_walkers(db, directory)),
        "startup": startup,
        "stages": [{"id": stage, "label": label, "count": counts[stage],
                    "items": sorted(groups[stage], key=order)[:limit],
                    "walkers": [compact_walker(item, names) for item in
                                sorted(groups[stage], key=order)]}
                   for stage, label in STAGES.items()],
        "recent": recent[:limit],
        "finished": {"count": len(recent), "walkers": [compact_walker(item, names) for item in recent]},
    }
