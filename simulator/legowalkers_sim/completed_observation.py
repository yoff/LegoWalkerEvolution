"""Owned completed measurements, distinct from admission and qualification.

Capabilities bind validated evidence under the declared protocol. They do not
prove simulator truth, hostile-filesystem safety or linear ownership in Python.
"""

from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path
import re
import weakref

from .errors import AdapterError
from .trial_accounting import require_claim


FIELD = "completedObservation"
VERSION = "checked-completed-observation-v1"


@dataclass(frozen=True, init=False)
class CheckedObservation:
    kind: str
    identifier: int
    birth: int
    design: str
    protocol: str
    claim: str | None
    result_json: str
    evidence: tuple
    source: tuple | None

    def __init__(self):
        raise AdapterError("Checked observations can only be issued by observation validation.")


_issued = weakref.WeakKeyDictionary()


def _json(value):
    try:
        return json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False)
    except (TypeError, ValueError) as error:
        raise AdapterError("Completed observation must contain finite JSON data.") from error


def _read(path):
    try:
        return json.loads(Path(path).read_text())
    except (OSError, ValueError) as error:
        raise AdapterError(f"Cannot read completed-observation evidence: {path}") from error


def _fingerprints(paths):
    try:
        return tuple((str(Path(path).resolve()), hashlib.sha256(Path(path).read_bytes()).hexdigest())
                     for path in paths)
    except OSError as error:
        raise AdapterError(f"Cannot fingerprint completed-observation evidence: {error}") from error


def _strict(protocol):
    if FIELD in protocol and protocol[FIELD] != VERSION:
        raise AdapterError("Unsupported completed-observation contract.")
    return FIELD in protocol


def _result(result):
    encoded = _json(result)
    if not isinstance(result, dict) or result.get("status") not in ("evaluated", "interference"):
        raise AdapterError("A completed observation requires an evaluated measurement, not a worker status.")
    metrics, collision = result.get("metrics"), result.get("collision")
    if not isinstance(metrics, dict) or not isinstance(collision, dict):
        raise AdapterError("Completed observation omitted measured metrics or collision evidence.")
    if (any(type(metrics.get(name)) is not bool
            for name in ("eligibleForRanking", "fallen", "closureWithinTolerance"))
            or type(collision.get("fullMotorCycle")) is not bool):
        raise AdapterError("Completed observation contains incomplete measurement decisions.")
    for values, name in ((metrics, "speedMetersPerSecond"), (metrics, "absoluteMechanicalWorkJoules"),
                         (collision, "maxSelfPenetrationMeters")):
        if type(values.get(name)) not in (int, float):
            raise AdapterError(f"Completed observation omitted numeric {name}.")
    if metrics["absoluteMechanicalWorkJoules"] < 0 or collision["maxSelfPenetrationMeters"] < 0:
        raise AdapterError("Completed observation contains negative work or penetration evidence.")
    turns = metrics.get("motorTurns")
    if not isinstance(turns, list) or not turns or any(type(value) not in (int, float) for value in turns):
        raise AdapterError("Completed observation requires measured motor turns.")
    gate = result.get("simulationGate")
    if gate is not None and not isinstance(gate, dict):
        raise AdapterError("Completed observation has invalid simulation-prefix evidence.")
    if gate is not None and gate.get("status") != "passed":
        raise AdapterError("A short-gate rejection or unfinished prefix is not a complete reusable measurement.")
    return encoded


def _binding(archive, birth):
    row = archive.db.execute("""
        SELECT b.design,r.protocol FROM births b CROSS JOIN run r WHERE b.id=?
    """, (birth,)).fetchone()
    if row is None:
        raise AdapterError("Completed observation has no registered birth and protocol.")
    return row["design"], row["protocol"]


def _physical(result, candidate):
    from .bridge import load_manifest

    candidate = Path(candidate)
    manifest = load_manifest(candidate / "manifest.json")
    compatibility = result.get("compatibility")
    if not isinstance(compatibility, dict) or compatibility.get("ldrawSha256") != manifest["ldrawSha256"]:
        raise AdapterError("Completed observation has a mismatched physical assembly checksum.")
    model = (candidate / manifest["modelFile"]).resolve()
    return manifest, [candidate / "manifest.json", model]


def _current(result, protocol, manifest):
    from dataclasses import asdict
    from .bridge import logical_foot_count
    from .cycles import planned_options
    from .evaluation import EvaluationOptions
    from .qualification import GaitEvidence, QualificationEvidence, VERSION as qualification_version, qualify

    if (type(result.get("schemaVersion")) is not int or result["schemaVersion"] != 1
            or protocol.get("qualification", {}).get("policyVersion") != qualification_version):
        raise AdapterError("Unsupported completed measurement or qualification policy.")
    try:
        selected, _ = planned_options(manifest, EvaluationOptions(**protocol["evaluation"]))
        selected.validate()
        if not isinstance(result["options"], dict) or not isinstance(result["versions"], dict):
            raise AdapterError("Completed observation requires evaluation options and runtime versions.")
        options = dict(result["options"])
        options["payload_profile"] = None
        expected = asdict(selected)
        expected["payload_profile"] = None
        if _json(options) != _json(expected) or result["payloadProfile"] != protocol["payloadProfile"]:
            raise AdapterError("Completed observation differs from its protocol's evaluation conditions.")
        if any(result["versions"].get(name) != protocol["versions"][name]
               for name in ("mujoco", "numpy", "lego-technic-sim", "legowalkers-sim")):
            raise AdapterError("Completed observation differs from its protocol's runtime package versions.")
        metrics = result["metrics"]
        if (type(metrics["logicalFootCount"]) is not int
                or metrics["logicalFootCount"] != logical_foot_count(manifest)):
            raise AdapterError("Completed observation differs from its physical logical-foot count.")
        if (type(metrics["measurementSeconds"]) not in (int, float)
                or not math.isclose(metrics["measurementSeconds"], selected.duration - selected.settle,
                                    rel_tol=0, abs_tol=1e-8)):
            raise AdapterError("Completed observation has an inconsistent measurement duration.")
        ground = result["groundContact"]["forbiddenContactDetected"]
        if type(ground) is not bool:
            raise AdapterError("Completed observation requires a ground-contact decision.")
        gait = result.get("gait")
        if selected.cycle_aware and not isinstance(gait, dict):
            raise AdapterError("Completed observation omitted cycle-aware measurement evidence.")
        if selected.short_gate and result.get("simulationGate", {}).get("status") != "passed":
            raise AdapterError("Completed observation omitted its successful simulation prefix.")
        evidence = QualificationEvidence(
            full_motor_cycle=result["collision"]["fullMotorCycle"], interference=result["status"] == "interference",
            fallen=metrics["fallen"], closure_ok=metrics["closureWithinTolerance"],
            directed_forward_meters=metrics["directedForwardMeters"], logical_feet=metrics["logicalFootCount"],
            forbidden_ground=ground,
            rigid_towing=manifest["genome"].get("towWagon", False) and manifest["grammarVersion"] != "technic-fourbar-v5",
            gait=GaitEvidence(gait["completeCycles"], gait["requiredCycles"], gait["repeatableForwardMotion"])
            if gait is not None else None)
        decision = qualify(selected, evidence)
        if (metrics["eligibleForRanking"] != decision.eligible
                or metrics["rankingRejectionReasons"] != list(decision.rejection_reasons)):
            raise AdapterError("Completed observation disagrees with its qualification evidence.")
    except (KeyError, TypeError, ValueError) as error:
        if isinstance(error, AdapterError):
            raise
        raise AdapterError(f"Incomplete completed-observation evidence: {error}") from error


def _issue(archive, kind, identifier, birth, result, paths, *, claim=None, source=None):
    design, protocol = _binding(archive, birth)
    value = object.__new__(CheckedObservation)
    for name, item in (
            ("kind", kind), ("identifier", identifier), ("birth", birth), ("design", design),
            ("protocol", protocol), ("claim", claim.token if claim else None),
            ("result_json", _result(result)), ("evidence", _fingerprints(paths)), ("source", source)):
        object.__setattr__(value, name, item)
    _issued.setdefault(archive, weakref.WeakValueDictionary())[id(value)] = value
    return value


def check_completion(archive, evaluation, result, *, claim, interrupted=False):
    """Validate an owned fresh/recovered result before any completion transition."""
    require_claim(archive.db, claim, "trial", evaluation)
    row = archive.db.execute("SELECT birth,protocol,status FROM evaluations WHERE id=?", (evaluation,)).fetchone()
    if row is None or row["status"] not in (("running", "interrupted") if interrupted else ("running",)):
        raise AdapterError("Only an owned unfinished trial can produce a completed observation; existing outcomes are immutable.")
    design, protocol_id = _binding(archive, row["birth"])
    if row["protocol"] != protocol_id:
        raise AdapterError("Completed observation belongs to another evaluation protocol.")
    _result(result)
    protocol = archive.protocol()
    paths = []
    if _strict(protocol):
        candidate = archive.directory / "designs" / design / "candidate"
        manifest, paths = _physical(result, candidate)
        from .motion_carry import require_construction
        from types import SimpleNamespace

        require_construction(archive, row["birth"], SimpleNamespace(manifest=manifest))
        proof = candidate.parent / "compatibility.json"
        if _json(_read(proof)) != _json(result["compatibility"]):
            raise AdapterError("Completed observation differs from its checked preflight model.")
        dependencies = result["compatibility"].get("partsDependencySha256")
        if not isinstance(dependencies, str) or re.fullmatch(r"[0-9a-f]{64}", dependencies) is None:
            raise AdapterError("Completed observation omitted its checked part dependencies.")
        measured = archive.directory / "evaluations" / f"{evaluation:04d}" / "result.json"
        if _json(_read(measured)) != _json(result):
            raise AdapterError("Completed observation differs from its saved measurement.")
        _current(result, protocol, manifest)
        paths.extend((proof, measured))
    return _issue(archive, "trial", evaluation, row["birth"], result, paths, claim=claim)


def check_reuse(archive, birth, row, source, library, *, target_source=None):
    """Validate retained evidence independently of the source's completed status."""
    from .bridge import library_fingerprint, load_manifest
    from .leg_family_migration import verify_metadata_only
    from .observations import compatible_evaluation

    source = Path(source).resolve()
    design, _ = _binding(archive, birth)
    original = source / "designs" / row["design"] / "candidate"
    candidate = archive.directory / "designs" / design / "candidate"
    before, after = load_manifest(original / "manifest.json"), load_manifest(candidate / "manifest.json")
    paths = [original / "manifest.json", candidate / "manifest.json"]
    if design != row["design"]:
        verify_metadata_only(before, after)
        if ((original / "program.json").read_bytes() != (candidate / "program.json").read_bytes()
                or (original / before["modelFile"]).read_bytes() != (candidate / after["modelFile"]).read_bytes()):
            raise AdapterError("Converted observation inputs changed motion or LDraw geometry.")
        paths.extend((original / "program.json", candidate / "program.json"))
    elif _json(before) != _json(after):
        raise AdapterError("Reused observations require an identical complete physical/evaluation manifest.")
    original_protocol = json.loads(row["definition"])
    if not compatible_evaluation(original_protocol, archive.protocol(), source, manifest=after,
                                 target_source=target_source):
        raise AdapterError("Archived measurement uses different physics or evaluation conditions.")
    result = json.loads(row["result"])
    _result(result)
    _, physical = _physical(result, original)
    paths.extend(physical)
    paths.extend(_physical(result, candidate)[1])
    measured = source / "evaluations" / f"{row['id']:04d}" / "result.json"
    if not measured.exists() or _json(_read(measured)) != _json(result):
        raise AdapterError("Source measurement differs from its archived result file.")
    dependencies = library_fingerprint(Path(library).resolve(), [part["part"] for part in after["parts"]])
    if result.get("compatibility", {}).get("partsDependencySha256") != dependencies:
        raise AdapterError("Reused measurement has missing or changed recursive part dependencies.")
    if _strict(original_protocol) or _strict(archive.protocol()):
        _current(result, original_protocol, before)
    _strict(archive.protocol())
    paths.append(measured)
    return _issue(archive, "reuse", birth, birth, result, paths,
                  source=(str(source), row["id"], row["protocol"], dependencies,
                          str(Path(library).resolve()), tuple(part["part"] for part in after["parts"])))


def require_observation(archive, value, kind, identifier, *, claim=None):
    """Consume only this archive's issued, unchanged evidence inside its transaction."""
    if (not isinstance(value, CheckedObservation)
            or _issued.get(archive, {}).get(id(value)) is not value
            or (value.kind, value.identifier) != (kind, identifier)):
        raise AdapterError("Completion requires this archive's checked observation capability.")
    if _binding(archive, value.birth) != (value.design, value.protocol):
        raise AdapterError("Checked observation belongs to another design or protocol.")
    if kind == "trial":
        require_claim(archive.db, claim, "trial", identifier)
        if value.claim != claim.token:
            raise AdapterError("Checked observation belongs to a stale worker generation.")
    elif archive.db.execute("""
            SELECT 1 FROM evaluations WHERE birth=? UNION ALL
            SELECT 1 FROM reused_evaluations WHERE birth=?
    """, (value.birth, value.birth)).fetchone():
        raise AdapterError("A checked reused observation cannot overwrite existing evaluation evidence.")
    if _fingerprints(path for path, _ in value.evidence) != value.evidence:
        raise AdapterError("Checked observation evidence changed after validation.")
    if value.source is not None:
        from .archive_read import database

        from .bridge import library_fingerprint

        source, trial, protocol, dependencies, library, parts = value.source
        with database(source) as db:
            row = db.execute("SELECT status,protocol,result FROM evaluations WHERE id=?", (trial,)).fetchone()
        if (row is None or row["status"] != "complete" or row["protocol"] != protocol
                or _json(json.loads(row["result"])) != value.result_json):
            raise AdapterError("Checked source observation changed after validation.")
        if library_fingerprint(Path(library), parts) != dependencies:
            raise AdapterError("Checked observation part dependencies changed after validation.")
    return value.result_json
