"""Owned admission evidence, separate from serialized screening/status DTOs.

This is an application boundary, not a sandbox against hostile Python code.
Load-only evidence records what the existing validator observed; neither a
frozen value nor a process handoff proves the simulator or gives linear ownership.
"""

from dataclasses import dataclass, fields, is_dataclass
from contextlib import closing
from enum import Enum
import hashlib
import json
import math
from pathlib import Path
import sqlite3
import struct
import weakref

import numpy as np

from .bridge import AdapterError, library_fingerprint, load_manifest


def _json(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False)


def _files(candidate):
    from .native_episode import _candidate_file_names

    candidate = Path(candidate).resolve()
    manifest = load_manifest(candidate / "manifest.json")
    names = _candidate_file_names(candidate, manifest)
    paths = [(name, (candidate / name).resolve()) for name in sorted(names)]
    if any(path.parent != candidate for _, path in paths):
        raise AdapterError("Admission files must remain inside their candidate directory.")
    return tuple((name, hashlib.sha256(path.read_bytes()).hexdigest()) for name, path in paths)


def _model(checked):
    memo, active = {}, set()

    def framed(kind, chunks=()):
        digest = hashlib.sha256(kind.encode("ascii") + b"\0")
        for chunk in chunks:
            digest.update(len(chunk).to_bytes(8, "big"))
            digest.update(chunk)
        return digest.digest()

    def contents(value):
        kind = type(value)
        if value is None:
            return framed("none")
        if kind is bool:
            return framed("bool", (b"1" if value else b"0",))
        if kind is int:
            return framed("int", (str(value).encode("ascii"),))
        if kind is float:
            return framed("float", (struct.pack("!d", value),))
        if kind is str:
            return framed("str", (value.encode("utf-8", "surrogatepass"),))
        if kind is bytes:
            return framed("bytes", (value,))
        identifier = id(value)
        if identifier in active:
            raise AdapterError("Cyclic admission model contents are unsupported.")
        if identifier in memo:
            return memo[identifier][1]
        active.add(identifier)
        try:
            if isinstance(value, Enum):
                result = framed("enum", (
                    f"{kind.__module__}.{kind.__qualname__}".encode(),
                    contents(value.name), contents(value.value)))
            elif isinstance(value, np.dtype):
                if value.hasobject:
                    raise AdapterError("Object-containing NumPy dtypes are unsupported in admission models.")
                result = framed("dtype", (
                    contents(value.str), contents(value.itemsize), contents(value.isalignedstruct),
                    contents(value.subdtype),
                    contents(tuple((name, value.fields[name]) for name in value.names)
                             if value.fields is not None else None),
                    contents(dict(value.metadata) if value.metadata is not None else None)))
            elif kind is np.ndarray or isinstance(value, np.generic):
                components = [contents(value.dtype), framed(
                    "shape", (str(size).encode("ascii") for size in value.shape))]
                if value.dtype.fields is not None:
                    components.extend(contents(value[name]) for name in value.dtype.names)
                else:
                    components.append(value.tobytes(order="C"))
                result = framed("array" if kind is np.ndarray else "numpy-scalar", components)
            elif is_dataclass(value) and not isinstance(value, type):
                def members():
                    yield f"{kind.__module__}.{kind.__qualname__}".encode()
                    for field in fields(value):
                        yield framed("field", (field.name.encode(), contents(getattr(value, field.name))))
                result = framed("dataclass", members())
            elif kind is dict:
                entries = sorted((contents(key), contents(item)) for key, item in value.items())
                result = framed("dict", (framed("entry", entry) for entry in entries))
            elif kind in (list, tuple):
                result = framed(kind.__name__, (contents(item) for item in value))
            elif kind in (set, frozenset):
                result = framed(kind.__name__, sorted(contents(item) for item in value))
            else:
                raise AdapterError(
                    f"Unsupported admission model value: {kind.__module__}.{kind.__qualname__}.")
        finally:
            active.remove(identifier)
        # Retain objects only for this traversal: aliases reuse content digests,
        # while copies with identical contents produce the same digest.
        memo[identifier] = (value, result)
        return result

    names = ("manifest", "report", "scene", "body_indices", "joint_indices", "build")
    try:
        return framed("checked-model-contents-v1", (
            contents(tuple((name, getattr(checked, name)) for name in names if hasattr(checked, name))),)).hex()
    finally:
        memo.clear()


def _options(options):
    from .evaluation import EvaluationOptions

    return _json({field.name: getattr(options, field.name, field.default) for field in fields(EvaluationOptions)})


def required(archive):
    from .motion_carry import POLICY

    protocol = archive.protocol()
    return (protocol.get("nativeDiscovery", {}).get("motionCarryForward") == POLICY
            and not protocol.get("requalificationCandidates"))


@dataclass(frozen=True, slots=True)
class _ExactCheck:
    files: tuple
    library: str
    dependencies: str
    protocol: str
    database: str
    screening_id: str
    report: str


@dataclass(frozen=True, slots=True)
class _IndependentCheck:
    exact: _ExactCheck | None
    files: tuple
    model: str
    options: str


@dataclass(frozen=True, slots=True, init=False)
class CheckedAdmission:
    birth: int
    design: str
    protocol: str
    candidate: str
    files: tuple
    independent: _IndependentCheck

    def __init__(self):
        raise AdapterError("Checked admission can only be issued by admission validation.")


_exact_checks = {}
_issued = weakref.WeakKeyDictionary()


def _validate_exact(report, candidate):
    loaded = report.get("loadOnly")
    if not isinstance(loaded, dict):
        raise AdapterError("Admission requires concrete exact load-only evidence, not a ready status.")
    closure = loaded.get("maxClosureErrorMeters")
    if (loaded.get("simulationSeconds") != 0 or loaded.get("dynamicTrials") != 0
            or type(closure) not in (int, float) or not math.isfinite(closure) or not 0 <= closure <= .002
            or loaded.get("initialSelfInterference") != []
            or any(gate.get("outcome") == "reject" for gate in report.get("gates", []))):
        raise AdapterError("Exact admission evidence contains an incomplete or rejected load-only check.")
    gates = report.get("gates", [])
    if not any(gate.get("gate") == "simulator-reconstruction" and gate.get("outcome") == "pass"
               and gate.get("code") == "reconstructed-and-loaded-at-time-zero" for gate in gates):
        raise AdapterError("Exact admission evidence omitted successful model reconstruction.")
    if (Path(candidate) / "motion-phases.json").is_file():
        phase = report.get("phaseClearance", {})
        if (phase.get("status") != "clear-at-sampled-phases"
                or type(phase.get("sampledPoses")) is not int or phase["sampledPoses"] < 1
                or phase.get("contacts") != []
                or not any(gate.get("gate") == "full-phase-clearance" and gate.get("outcome") == "pass"
                           for gate in gates)):
            raise AdapterError("Exact admission evidence omitted prescribed-phase clearance.")


def _remember_exact(candidate, library, protocol, database, screening_id, report, dependencies):
    """Called by the screening owner, including its validated cache-hit path."""
    if not protocol["loadModel"]:
        return
    manifest = load_manifest(Path(candidate) / "manifest.json")
    if manifest["grammarVersion"] != "technic-motion-v3":
        return
    _validate_exact(report, candidate)
    files = _files(candidate)
    _exact_checks.setdefault((files, str(Path(library).resolve())), {})[_json(protocol)] = _ExactCheck(
        files, str(Path(library).resolve()),
        dependencies,
        _json(protocol), str(Path(database).resolve()), screening_id, _json(report))


def _seal_preflight(checked, candidate, library, options):
    """Called only after the native preflight owner has completed its checks."""
    files = _files(candidate)
    exact = None
    if library is not None:
        candidates = _exact_checks.get((files, str(Path(library).resolve())), {})
        if candidates:
            from .screening import _selected_protocol
            exact = candidates.get(_json(_selected_protocol(True, options.payload_profile)))
    checked._independent_admission = _IndependentCheck(exact, files, _model(checked), _options(options))


def _binding(archive, birth):
    from .motion_carry import current_pending

    row = archive.db.execute(
        "SELECT c.*,b.design FROM native_candidates c JOIN births b ON b.id=c.birth WHERE c.birth=?",
        (birth,)).fetchone()
    if row is None:
        raise AdapterError("Admission requires an immutable native construction binding.")
    pending = current_pending(archive, row)
    return row["design"], archive.directory / pending["batch"] / pending["directory"]


def _validate_independent(independent, candidate):
    from .screening import _selected_protocol

    if not isinstance(independent, _IndependentCheck) or not isinstance(independent.exact, _ExactCheck):
        raise AdapterError("Ordinary trial requires independently checked admission, not a ready status.")
    exact = independent.exact
    if _files(candidate) != independent.files or independent.files != exact.files:
        raise AdapterError("Admission inputs changed after independent checking.")
    manifest = load_manifest(Path(candidate) / "manifest.json")
    options = json.loads(independent.options)
    protocol = _selected_protocol(True, options["payload_profile"])
    if _json(protocol) != exact.protocol:
        raise AdapterError("Exact admission protocol changed after independent checking.")
    dependencies = library_fingerprint(Path(exact.library), [part["part"] for part in manifest["parts"]])
    if dependencies != exact.dependencies:
        raise AdapterError("Admission library dependencies changed after independent checking.")
    with closing(sqlite3.connect(f"{Path(exact.database).as_uri()}?mode=ro", uri=True)) as db:
        saved_protocol = db.execute("SELECT json FROM protocol WHERE id=1").fetchone()
        saved_report = db.execute(
            "SELECT report FROM assemblies WHERE screening_id=?", (exact.screening_id,)).fetchone()
    if (saved_protocol is None or _json(json.loads(saved_protocol[0])) != exact.protocol
            or saved_report is None or _json(json.loads(saved_report[0])) != exact.report):
        raise AdapterError("Exact admission evidence changed after independent checking.")
    report = json.loads(exact.report)
    if report.get("assemblyId") != manifest["motion"]["assemblyId"]:
        raise AdapterError("Exact admission evidence belongs to another assembly.")
    _validate_exact(report, candidate)


def admit(archive, birth, checked, options):
    """Validate transferred evidence and issue this archive's reservation capability."""
    from .motion_carry import require_construction

    require_construction(archive, birth, checked)
    if not required(archive):
        return None
    independent = getattr(checked, "_independent_admission", None)
    if not isinstance(independent, _IndependentCheck):
        raise AdapterError("Ordinary trial requires independently checked admission, not a ready status.")
    design, candidate = _binding(archive, birth)
    if (independent.exact is not None
            and not Path(independent.exact.database).resolve().is_relative_to(archive.directory)):
        raise AdapterError("Exact admission evidence must belong to this archive.")
    _validate_independent(independent, candidate)
    from .payload import load_profile

    frozen_protocol = archive.protocol()
    selected_options = json.loads(independent.options)
    if any(selected_options.get(key) != value
           for key, value in frozen_protocol.get("evaluation", {}).items() if key != "payload_profile"):
        raise AdapterError("Independent admission evaluation options differ from the immutable protocol.")
    if ("payloadProfile" in frozen_protocol
            and load_profile(selected_options["payload_profile"]) != frozen_protocol["payloadProfile"]):
        raise AdapterError("Independent admission payload content differs from the immutable protocol.")
    if (_model(checked) != independent.model or _options(options) != independent.options
            or _json(checked.manifest) != _json(load_manifest(candidate / "manifest.json"))
            or checked.manifest["motion"]["genotypeId"] != design):
        raise AdapterError("Checked model or evaluation options changed after independent admission.")
    protocol = archive.db.execute("SELECT protocol FROM run WHERE id=1").fetchone()[0]
    value = object.__new__(CheckedAdmission)
    for key, item in (("birth", birth), ("design", design), ("protocol", protocol),
                      ("candidate", str(candidate.resolve())), ("files", independent.files),
                      ("independent", independent)):
        object.__setattr__(value, key, item)
    _issued.setdefault(archive, {})[id(value)] = value
    return value


def require_admission(archive, birth, admission=None):
    """Reservation guard. Invoke inside the archive's accounting transaction."""
    if not required(archive) and admission is None:
        return
    if (not isinstance(admission, CheckedAdmission)
            or _issued.get(archive, {}).get(id(admission)) is not admission or admission.birth != birth):
        raise AdapterError("Ordinary trial reservation requires this archive's checked admission capability.")
    protocol = archive.db.execute("SELECT protocol FROM run WHERE id=1").fetchone()[0]
    design, candidate = _binding(archive, birth)
    if (protocol != admission.protocol or design != admission.design
            or str(candidate.resolve()) != admission.candidate):
        raise AdapterError("Checked admission belongs to another construction, genotype or protocol.")
    from .motion_carry import require_construction
    from types import SimpleNamespace

    require_construction(archive, birth, SimpleNamespace(manifest=load_manifest(candidate / "manifest.json")))
    _validate_independent(admission.independent, candidate)
