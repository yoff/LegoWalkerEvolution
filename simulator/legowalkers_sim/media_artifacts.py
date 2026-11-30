"""Source bindings for saved assembly images and saved-pose animations, not admission evidence."""

import hashlib
import json

from .errors import AdapterError


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def candidate_source(candidate):
    manifest = candidate / "manifest.json"
    content = manifest.read_bytes()
    try:
        document = json.loads(content)
    except ValueError as error:
        raise AdapterError("Media preparation requires a readable candidate manifest.") from error
    model = document.get("modelFile", "model.ldr") if isinstance(document, dict) else None
    if not isinstance(model, str) or not (candidate / model).resolve().is_relative_to(candidate.resolve()):
        raise AdapterError("Media preparation requires a model inside the saved candidate.")
    return {"manifestSha256": hashlib.sha256(content).hexdigest(), "modelSha256": digest(candidate / model)}


def evaluation_source(directory, trial):
    evaluation = directory / "evaluations" / f"{trial:04d}"
    return {"trial": trial, "posesSha256": digest(evaluation / "poses.json"),
            "resultSha256": digest(evaluation / "result.json")}


def artifact_provenance(design, media):
    """Missing/legacy bindings remain explicitly unknown; file presence is not authority."""
    info = media / ("preview-info.json" if media.name == "assembly-render" else "render-info.json")
    source, evaluation, matches = None, None, None
    try:
        saved = json.loads(info.read_text())
        binding = saved["source"]
        if (isinstance(binding, dict) and set(binding) == {"manifestSha256", "modelSha256"}
                and all(isinstance(value, str) and len(value) == 64
                        and all(char in "0123456789abcdef" for char in value) for value in binding.values())):
            source = binding
            matches = source == candidate_source(design / "candidate")
        trace = saved.get("evaluation")
        if (isinstance(trace, dict) and set(trace) == {"trial", "posesSha256", "resultSha256"}
                and type(trace["trial"]) is int and trace["trial"] > 0
                and all(isinstance(trace[key], str) and len(trace[key]) == 64
                        and all(char in "0123456789abcdef" for char in trace[key])
                        for key in ("posesSha256", "resultSha256"))):
            evaluation = trace
    except (AdapterError, OSError, ValueError, KeyError, TypeError, AttributeError):
        pass
    return {"source": source, "matchesCandidate": matches, "evaluation": evaluation,
            "admissionEvidence": False}


def animation_directory(directory, design, trial):
    root = directory / "designs" / design
    bound = root / "renders" / f"{trial:04d}"
    return bound if bound.is_dir() else root / "render"


def animation_matches(directory, design, trial):
    root = directory / "designs" / design
    target = animation_directory(directory, design, trial)
    if not all((target / name).is_file() for name in ("walker-v2.png", "walker-v2-anchored.mp4")):
        return False
    provenance = artifact_provenance(root, target)
    try:
        return (provenance["matchesCandidate"] is True
                and provenance["evaluation"] == evaluation_source(directory, trial))
    except (AdapterError, OSError, ValueError, TypeError, AttributeError):
        return False


def require_unchanged(candidate, source):
    if candidate_source(candidate) != source:
        raise AdapterError("Candidate changed during media preparation; the previous preview was retained.")
