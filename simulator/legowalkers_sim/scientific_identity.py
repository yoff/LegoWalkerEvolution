"""Versioned physics/scoring compatibility, independent of archive and simulation."""

import ast
import hashlib
import json
from pathlib import Path
import re
import sys


VERSION = "walking-scientific-compatibility-v1"
SCOPE = "legowalkers/physics-scoring/v1"
PROTOCOL_FIELD = "scientificCompatibility"

# Conservative scientific closure: optional physics and measurement branches are
# frozen even when a particular assembly does not exercise them.
SCIENTIFIC_SOURCES = tuple(
    f"simulator/legowalkers_sim/{name}"
    for name in (
        "__init__.py", "scientific_identity.py", "errors.py", "bridge.py", "collision.py",
        "evaluation.py", "motor.py", "payload.py", "payloads.json", "ground.py",
        "schema.py", "mass_layout.py", "joint_tree.py", "spatial_gears.py",
        "cycles.py", "qualification.py", "support_surfaces.py", "stance_support.py",
        "simulation_gate.py",
    )
)
_RUNTIME_IMPORTS = {
    "mujoco": "mujoco", "numpy": "numpy", "lego_technic_sim": "lego-technic-sim",
    "legowalkers_sim": "legowalkers-sim", "jsonschema": "jsonschema",
}
RUNTIME_PACKAGES = tuple(_RUNTIME_IMPORTS.values())
_CONDITIONS = ("simulatorRevision", "versions", "evaluation",
               "payloadProfile", "qualification", "controller")

# This unrelated search entry point shares a file with measured stance evidence.
# Its bytes remain fingerprinted, but its orchestration imports are out of scope.
_SEARCH_ENTRY_POINTS = {("stance_support.py", "repair_mass_layout")}


class ScientificContractError(ValueError):
    """Untrusted protocol metadata or source evidence cannot establish identity."""


def scientific_contract():
    """Fresh JSON metadata to register only when creating a new protocol."""
    return {"version": VERSION, "scope": SCOPE,
            "sources": list(SCIENTIFIC_SOURCES), "runtimePackages": list(RUNTIME_PACKAGES)}


def _validated_sources(protocol):
    if protocol.get(PROTOCOL_FIELD) != scientific_contract():
        raise ScientificContractError("Unsupported or incomplete scientific compatibility manifest.")
    if any(key not in protocol for key in _CONDITIONS):
        raise ScientificContractError("Cannot establish scientific identity without a complete evaluation protocol.")
    if not isinstance(protocol["evaluation"], dict):
        raise ScientificContractError("Scientific evaluation conditions must be an object.")
    versions = protocol["versions"]
    if (not isinstance(versions, dict)
            or any(not isinstance(versions.get(name), str) or not versions[name] for name in RUNTIME_PACKAGES)):
        raise ScientificContractError("Scientific identity requires all runtime package versions.")
    sources = protocol.get("sourceSha256")
    if (not isinstance(sources, dict) or any(
            not isinstance(sources.get(name), str)
            or re.fullmatch(r"[0-9a-f]{64}", sources[name]) is None
            for name in SCIENTIFIC_SOURCES)):
        raise ScientificContractError("Scientific identity requires all scientific implementation fingerprints.")
    return {name: sources[name] for name in SCIENTIFIC_SOURCES}


def scientific_signature(protocol):
    """Identity of complete measurements, not admission, search or scheduling."""
    sources = _validated_sources(protocol)
    conditions = {key: protocol[key] for key in _CONDITIONS}
    conditions["evaluation"] = {
        key: value for key, value in protocol["evaluation"].items() if key != "short_gate"
    }
    value = {"scope": SCOPE, "contract": protocol[PROTOCOL_FIELD],
             "conditions": conditions, "sources": sources}
    try:
        encoded = json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()
    except (TypeError, ValueError) as error:
        raise ScientificContractError("Scientific conditions must be finite JSON data.") from error
    return hashlib.sha256(encoded).hexdigest()


def _verify_local_imports(name, content):
    """Fail closed if a new scientific import escapes the registered closure."""
    try:
        tree = ast.parse(content)
    except (SyntaxError, ValueError) as error:
        raise ScientificContractError(f"Invalid scientific source: {name}") from error
    filename = Path(name).name

    def visit(node):
        if (isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef))
                and (filename, node.name) in _SEARCH_ENTRY_POINTS):
            return
        dependencies = []
        imports = []
        if isinstance(node, ast.ImportFrom):
            if node.level:
                if node.level != 1:
                    raise ScientificContractError(f"Scientific import escapes package: {name}")
                dependencies = [node.module] if node.module else [alias.name for alias in node.names]
            elif node.module and node.module.startswith("legowalkers_sim."):
                dependencies = [node.module.removeprefix("legowalkers_sim.")]
            elif node.module == "legowalkers_sim":
                dependencies = [alias.name for alias in node.names]
            elif node.module:
                imports = [node.module]
        elif isinstance(node, ast.Import):
            dependencies = [alias.name.removeprefix("legowalkers_sim.")
                            for alias in node.names if alias.name.startswith("legowalkers_sim.")]
            imports = [alias.name for alias in node.names]
        for module in imports:
            package = module.split(".")[0]
            if package not in sys.stdlib_module_names and package not in _RUNTIME_IMPORTS:
                raise ScientificContractError(f"Unregistered scientific runtime dependency: {module} in {name}")
        for dependency in dependencies:
            path = f"simulator/legowalkers_sim/{dependency.replace('.', '/')}.py"
            if path not in SCIENTIFIC_SOURCES:
                raise ScientificContractError(f"Unregistered scientific dependency: {path} in {name}")
        for child in ast.iter_child_nodes(node):
            visit(child)

    visit(tree)


def verify_scientific_sources(protocol, root):
    """Verify every declared byte and local scientific import in a frozen tree."""
    for name, expected in _validated_sources(protocol).items():
        try:
            content = (Path(root) / name).read_bytes()
        except OSError as error:
            raise ScientificContractError(f"Missing scientific-source snapshot: {name} in {root}") from error
        if hashlib.sha256(content).hexdigest() != expected:
            raise ScientificContractError(f"Scientific-source snapshot changed: {name} in {root}")
        if name.endswith(".py"):
            _verify_local_imports(name, content)
