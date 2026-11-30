"""Versioned physics/scoring compatibility, independent of archive and simulation."""

import ast
import hashlib
import importlib.metadata
import importlib.util
import json
import os
from pathlib import Path
import platform
import re
import sys
from urllib.parse import unquote, urlsplit


VERSION = "walking-scientific-compatibility-v1"
SCOPE = "legowalkers/physics-scoring/v1"
PROTOCOL_FIELD = "scientificCompatibility"
RUNTIME_FIELD = "scientificRuntime"
V2_VERSION = "walking-scientific-compatibility-v2"
V2_SCOPE = "legowalkers/physics-scoring/v2"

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


def scientific_contract(version=1, *, source_revision=1):
    """Fresh metadata; v2 also needs captured runtime evidence and source additions.

    The default deliberately remains v1: callers must explicitly opt in rather
    than relabel historical, version-only runtime identities.
    Source revision 2 explicitly registers the shared atomic JSON writer;
    revision 1 retains the original manifest and signature semantics.
    Merge scientific_runtime_sources(protocol) into sourceSha256 before freezing.
    """
    if version not in (1, 2) or source_revision not in (1, 2):
        raise ScientificContractError("Unsupported scientific compatibility version.")
    contract = {"version": VERSION if version == 1 else V2_VERSION,
                "scope": SCOPE if version == 1 else V2_SCOPE,
                "sources": list(SCIENTIFIC_SOURCES), "runtimePackages": list(RUNTIME_PACKAGES)}
    if source_revision == 2:
        contract["sourceClosureVersion"] = 2
        contract["sources"].append("simulator/legowalkers_sim/storage.py")
    return contract


def _contract_version(protocol):
    for version in (1, 2):
        for revision in (1, 2):
            if protocol.get(PROTOCOL_FIELD) == scientific_contract(version, source_revision=revision):
                return version
    raise ScientificContractError("Unsupported or incomplete scientific compatibility manifest.")


def _validated_sources(protocol):
    _contract_version(protocol)
    if any(key not in protocol for key in _CONDITIONS):
        raise ScientificContractError("Cannot establish scientific identity without a complete evaluation protocol.")
    if not isinstance(protocol["evaluation"], dict):
        raise ScientificContractError("Scientific evaluation conditions must be an object.")
    versions = protocol["versions"]
    if (not isinstance(versions, dict)
            or any(not isinstance(versions.get(name), str) or not versions[name] for name in RUNTIME_PACKAGES)):
        raise ScientificContractError("Scientific identity requires all runtime package versions.")
    registered = protocol[PROTOCOL_FIELD]["sources"]
    sources = protocol.get("sourceSha256")
    if (not isinstance(sources, dict) or any(
            not isinstance(sources.get(name), str)
            or re.fullmatch(r"[0-9a-f]{64}", sources[name]) is None
            for name in registered)):
        raise ScientificContractError("Scientific identity requires all scientific implementation fingerprints.")
    return {name: sources[name] for name in registered}


def scientific_signature(protocol):
    """Measurement identity; v2 conservatively binds entire runtime package trees."""
    sources = _validated_sources(protocol)
    conditions = {key: protocol[key] for key in _CONDITIONS}
    conditions["evaluation"] = {
        key: value for key, value in protocol["evaluation"].items() if key != "short_gate"
    }
    value = {"scope": protocol[PROTOCOL_FIELD]["scope"], "contract": protocol[PROTOCOL_FIELD],
             "conditions": conditions, "sources": sources}
    if _contract_version(protocol) == 2:
        value[RUNTIME_FIELD] = _validated_runtime(protocol)
    try:
        encoded = json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()
    except (TypeError, ValueError) as error:
        raise ScientificContractError("Scientific conditions must be finite JSON data.") from error
    return hashlib.sha256(encoded).hexdigest()


def _verify_local_imports(name, content, registered):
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
            if path not in registered:
                raise ScientificContractError(f"Unregistered scientific dependency: {path} in {name}")
        for child in ast.iter_child_nodes(node):
            visit(child)

    visit(tree)


def verify_scientific_snapshot(protocol, root):
    """Validate frozen bytes/imports and the claimed closure, never the live install.

    V2 external-package claims are checked for structure and dependency closure,
    not against today's package bytes: those distributions are not archived.
    This permits comparing intact historical snapshots after scientific updates.
    Snapshot validation alone never authorizes reuse; an equal identity still
    requires verify_scientific_sources() against the current installed closure.
    """
    sources = _validated_sources(protocol)
    runtime_sources = scientific_runtime_sources(protocol)
    for name, expected in {**sources, **runtime_sources}.items():
        try:
            content = (Path(root) / name).read_bytes()
        except OSError as error:
            raise ScientificContractError(f"Missing scientific-source snapshot: {name} in {root}") from error
        if hashlib.sha256(content).hexdigest() != expected:
            raise ScientificContractError(f"Scientific-source snapshot changed: {name} in {root}")
        if name in sources and name.endswith(".py"):
            _verify_local_imports(name, content, sources)
    if _contract_version(protocol) == 2:
        package = Path(root) / "simulator/legowalkers_sim"
        actual = {f"simulator/legowalkers_sim/{path.relative_to(package).as_posix()}"
                  for path in _tree_files(package)}
        if actual != set(runtime_sources):
            raise ScientificContractError("Scientific runtime source tree changed.")


def verify_scientific_sources(protocol, root):
    """Verify the snapshot and, for v2, the current installed runtime closure.

    Compare identities only after verifying both snapshots; genuinely different
    identities need not match today's install. Equal identities can authorize
    reuse only after this full check. V1 checks and errors remain snapshot-only.
    """
    verify_scientific_snapshot(protocol, root)
    if _contract_version(protocol) == 2:
        expected = _validated_runtime(protocol)
        if capture_scientific_runtime() != expected:
            raise ScientificContractError("Scientific runtime package evidence changed.")


_NAME = r"[A-Za-z0-9](?:[A-Za-z0-9._-]*[A-Za-z0-9])?"
_DIGEST = re.compile(r"[0-9a-f]{64}")
_RUNTIME_VERSION = "installed-scientific-runtime-v2"
_PROJECT_DISTRIBUTION = "legowalkers-sim"
_PROJECT_SOURCE_PREFIX = "source/legowalkers_sim/"


def _project_sources(evidence):
    files = evidence["distributions"][_PROJECT_DISTRIBUTION]["files"]
    sources = {}
    for name, digest in files.items():
        if not name.startswith(_PROJECT_SOURCE_PREFIX):
            continue
        relative = name.removeprefix(_PROJECT_SOURCE_PREFIX)
        path = Path(relative)
        if not relative or path.is_absolute() or ".." in path.parts or path.as_posix() != relative:
            raise ScientificContractError("Invalid scientific runtime source path.")
        sources[f"simulator/legowalkers_sim/{relative}"] = digest
    if not set(SCIENTIFIC_SOURCES) <= set(sources):
        raise ScientificContractError("Incomplete active scientific runtime source inventory.")
    return sources


def scientific_runtime_sources(protocol):
    """Relative source checksums to merge into a new v2 protocol's sourceSha256.

    The existing freezer and pinned reader already copy/check sourceSha256.
    Registering this entire active package tree there preserves data/assets and
    makes that path work identically in checkout and standalone frozen workers.
    V1 returns no additions and retains its exact historical source manifest.
    """
    if _contract_version(protocol) == 1:
        return {}
    _validated_sources(protocol)
    return _project_sources(_validated_runtime(protocol))


def _normalized_name(name):
    return re.sub(r"[-_.]+", "-", name).lower()


def _marker_environment():
    implementation = sys.implementation.version
    implementation_version = ".".join(map(str, implementation[:3]))
    if implementation.releaselevel != "final":
        suffix = "rc" if implementation.releaselevel == "candidate" else implementation.releaselevel[0]
        implementation_version += suffix + str(implementation.serial)
    return {
        "implementation_name": sys.implementation.name,
        "implementation_version": implementation_version,
        "os_name": os.name,
        "platform_machine": platform.machine(),
        "platform_release": platform.release(),
        "platform_system": platform.system(),
        "platform_version": platform.version(),
        "platform_python_implementation": platform.python_implementation(),
        "python_full_version": platform.python_version(),
        "python_version": ".".join(platform.python_version_tuple()[:2]),
        "sys_platform": sys.platform,
    }


def _marker_applies(marker, environment, extras):
    """A deliberately bounded PEP 508 marker evaluator; unknown syntax fails closed.

    Ordinary boolean/string comparisons and numeric release comparisons are
    supported. Unsupported version forms/operators are rejected, including in
    inactive branches, rather than silently dropping a possible dependency.
    """
    if not marker:
        return True
    try:
        tree = ast.parse(marker.strip(), mode="eval").body
    except (SyntaxError, ValueError) as error:
        raise ScientificContractError(f"Unsupported runtime dependency marker: {marker}") from error

    def evaluate(node, extra):
        if isinstance(node, ast.BoolOp) and isinstance(node.op, (ast.And, ast.Or)):
            values = [evaluate(value, extra) for value in node.values]
            if any(type(value) is not bool for value in values):
                raise ScientificContractError(f"Unsupported runtime dependency marker: {marker}")
            return all(values) if isinstance(node.op, ast.And) else any(values)
        if isinstance(node, ast.Constant) and isinstance(node.value, str):
            return node.value
        if isinstance(node, ast.Name) and node.id in {*environment, "extra"}:
            return extra if node.id == "extra" else environment[node.id]
        if isinstance(node, ast.Compare) and len(node.ops) == 1:
            left, right = evaluate(node.left, extra), evaluate(node.comparators[0], extra)
            if not isinstance(left, str) or not isinstance(right, str):
                raise ScientificContractError(f"Unsupported runtime dependency marker: {marker}")
            op = node.ops[0]
            operands = (node.left, node.comparators[0])
            if any(isinstance(value, ast.Name) and value.id == "extra" for value in operands):
                left, right = _normalized_name(left), _normalized_name(right)
            if isinstance(op, (ast.In, ast.NotIn)):
                return (left in right) if isinstance(op, ast.In) else (left not in right)
            version_operand = any(
                isinstance(value, ast.Name)
                and value.id in {"python_version", "python_full_version", "implementation_version"}
                for value in operands)
            numeric = all(re.fullmatch(r"\d+(?:\.\d+)*", value) for value in (left, right))
            if version_operand or numeric:
                if not numeric:
                    raise ScientificContractError(f"Unsupported runtime version marker: {marker}")
                left, right = tuple(map(int, left.split("."))), tuple(map(int, right.split(".")))
                size = max(len(left), len(right))
                left, right = left + (0,) * (size - len(left)), right + (0,) * (size - len(right))
            comparisons = {ast.Eq: lambda: left == right, ast.NotEq: lambda: left != right,
                           ast.Lt: lambda: left < right, ast.LtE: lambda: left <= right,
                           ast.Gt: lambda: left > right, ast.GtE: lambda: left >= right}
            if type(op) in comparisons:
                return comparisons[type(op)]()
        raise ScientificContractError(f"Unsupported runtime dependency marker: {marker}")

    values = [evaluate(tree, extra) for extra in ("", *sorted(extras))]
    if any(type(value) is not bool for value in values):
        raise ScientificContractError(f"Unsupported runtime dependency marker: {marker}")
    return any(values)


def _requirement(requirement):
    # This is an identity inventory, not a dependency solver. Constraints/URLs
    # are preserved verbatim in `requires`; only names, extras and markers drive
    # traversal. Installation provenance and actual versions are fingerprinted.
    if not isinstance(requirement, str):
        raise ScientificContractError("Invalid runtime dependency requirement.")
    specification, separator, marker = requirement.partition(";")
    match = re.fullmatch(rf"\s*({_NAME})(?:\[([^\]]+)\])?\s*(.*?)\s*", specification)
    if match is None or (separator and not marker.strip()):
        raise ScientificContractError(f"Unsupported runtime dependency requirement: {requirement}")
    name, requested, constraint = match.groups()
    extras = [] if requested is None else [value.strip() for value in requested.split(",")]
    if any(re.fullmatch(_NAME, value) is None for value in extras):
        raise ScientificContractError(f"Invalid runtime dependency extras: {requirement}")
    if constraint and not (
            re.fullmatch(r"@\s*\S+", constraint)
            or re.fullmatch(
                r"\(?\s*(?:===|~=|==|!=|<=|>=|<|>)\s*[\w.*+!-]+"
                r"(?:\s*,\s*(?:===|~=|==|!=|<=|>=|<|>)\s*[\w.*+!-]+)*\s*\)?",
                constraint)):
        raise ScientificContractError(f"Unsupported runtime dependency requirement: {requirement}")
    return _normalized_name(name), {_normalized_name(value) for value in extras}, marker.strip()


def _runtime_closure(get_distribution, environment):
    selected = {_normalized_name(name): set() for name in RUNTIME_PACKAGES}
    entries, processed = {}, {}
    pending = list(selected)
    while pending:
        name = pending.pop()
        extras = selected[name]
        if name in processed and processed[name] == extras:
            continue
        if name not in entries:
            entries[name] = get_distribution(name)
        entry = entries[name]
        if not extras <= set(entry["providesExtras"]):
            raise ScientificContractError(f"Undeclared runtime dependency extras: {name}")
        processed[name] = extras.copy()
        for requirement in entry["requires"]:
            dependency, requested, marker = _requirement(requirement)
            if _marker_applies(marker, environment, extras):
                if dependency not in selected:
                    selected[dependency] = set()
                    pending.append(dependency)
                if not requested <= selected[dependency]:
                    selected[dependency].update(requested)
                    pending.append(dependency)
    return {name: {**entries[name], "selectedExtras": sorted(selected[name])}
            for name in sorted(entries)}


def _file_digest(path):
    digest = hashlib.sha256()
    try:
        if not path.is_file():
            raise OSError("Not a regular package file.")
        with path.open("rb") as stream:
            for block in iter(lambda: stream.read(1024 * 1024), b""):
                digest.update(block)
    except OSError as error:
        raise ScientificContractError(f"Missing or unreadable runtime package file: {path}") from error
    return digest.hexdigest()


def _generated_bytecode(path):
    return ("__pycache__" in path.parts
            or (path.suffix in {".pyc", ".pyo"} and path.with_suffix(".py").is_file()))


def _tree_files(root):
    def unreadable(error):
        raise ScientificContractError(f"Unreadable runtime package tree: {root}") from error

    for directory, children, files in os.walk(root, onerror=unreadable):
        parent = Path(directory)
        children[:] = sorted(child for child in children if not _generated_bytecode(parent / child))
        for child in children:
            path = parent / child
            if path.is_symlink():
                raise ScientificContractError(f"Unsupported runtime package directory symlink: {path}")
        for filename in sorted(files):
            path = parent / filename
            if not _generated_bytecode(path):
                yield path


def _installed_distribution(name):
    try:
        distribution = importlib.metadata.distribution(name)
        if _normalized_name(distribution.metadata["Name"] or "") != name:
            raise ScientificContractError(f"Runtime distribution name mismatch: {name}")
        version = distribution.version
        if not isinstance(version, str) or not version:
            raise ScientificContractError(f"Missing runtime package version: {name}")
        requirements = distribution.requires or []
        provided = distribution.metadata.get_all("Provides-Extra") or []
        recorded = distribution.files
        if not recorded:
            raise ScientificContractError(f"Missing runtime package file inventory: {name}")
        files, trees, implementation = {}, {}, False
        if name == _PROJECT_DISTRIBUTION:
            spec = importlib.util.find_spec("legowalkers_sim")
            package = Path(__file__).resolve().parent
            if (spec is None or not spec.origin
                    or Path(spec.origin).resolve() != package / "__init__.py"
                    or spec.submodule_search_locations is None
                    or [Path(value).resolve() for value in spec.submodule_search_locations] != [package]):
                raise ScientificContractError("Unresolved active scientific runtime package.")
            # The active project may be a relocated protocol-source overlay.
            # Bind its complete bytes, not its original editable checkout path.
            trees[_PROJECT_SOURCE_PREFIX.rstrip("/")] = package
        for item in recorded:
            relative = Path(str(item))
            path = Path(distribution.locate_file(item))
            if _generated_bytecode(path):
                continue
            files[f"record/{relative.as_posix()}"] = _file_digest(path)
            first = relative.parts[0]
            if (first not in {".", ".."} and not first.endswith((".dist-info", ".egg-info", ".data"))
                    and len(relative.parts) > 1):
                trees[f"record/{first}"] = Path(distribution.locate_file(first))
            if first not in {".", ".."} and len(relative.parts) == 1:
                implementation |= path.suffix in {".py", ".pyc", ".pyo", ".so", ".pyd", ".dylib", ".dll"}
        if not all(any(key.endswith(f".dist-info/{filename}") for key in files)
                   for filename in ("METADATA", "RECORD")):
            raise ScientificContractError(f"Incomplete runtime package metadata inventory: {name}")
        direct = distribution.read_text("direct_url.json")
        if direct:
            if not any(key.endswith(".dist-info/direct_url.json") for key in files):
                raise ScientificContractError(f"Incomplete runtime package provenance inventory: {name}")
            provenance = json.loads(direct)
            if provenance.get("dir_info", {}).get("editable", False):
                url = urlsplit(provenance["url"])
                if url.scheme != "file" or url.netloc not in ("", "localhost"):
                    raise ScientificContractError(f"Unsupported editable runtime location: {name}")
                project = Path(unquote(url.path)).resolve()
                top_levels = (distribution.read_text("top_level.txt") or "").split()
                if (not top_levels
                        or not any(key.endswith(".dist-info/top_level.txt") for key in files)):
                    raise ScientificContractError(f"Missing editable runtime module inventory: {name}")
                for module in top_levels:
                    if re.fullmatch(r"[A-Za-z_]\w*", module) is None:
                        raise ScientificContractError(f"Invalid editable runtime module: {module}")
                    if name == _PROJECT_DISTRIBUTION and module == "legowalkers_sim":
                        continue
                    spec = importlib.util.find_spec(module)
                    if spec is None or not spec.origin:
                        raise ScientificContractError(f"Unresolved editable runtime module: {module}")
                    origin = Path(spec.origin).resolve()
                    if not origin.is_relative_to(project):
                        raise ScientificContractError(f"Shadowed editable runtime module: {module}")
                    if spec.submodule_search_locations is not None:
                        locations = [Path(value).resolve() for value in spec.submodule_search_locations]
                        if locations != [origin.parent]:
                            raise ScientificContractError(f"Unsupported editable namespace package: {module}")
                        trees[f"editable/{module}"] = origin.parent
                    else:
                        files[f"editable/{module}/{origin.name}"] = _file_digest(origin)
                        implementation = True
        for prefix, root in sorted(trees.items()):
            for path in _tree_files(root):
                key = f"{prefix}/{path.relative_to(root).as_posix()}"
                if key not in files:
                    files[key] = _file_digest(path)
        if not trees and not implementation:
            raise ScientificContractError(f"Missing runtime package implementation inventory: {name}")
        return {"version": version, "requires": sorted(set(requirements)),
                "providesExtras": sorted({_normalized_name(value) for value in provided}),
                "files": dict(sorted(files.items()))}
    except ScientificContractError:
        raise
    except (OSError, ValueError, TypeError, KeyError, IndexError, AttributeError, ImportError) as error:
        raise ScientificContractError(f"Cannot fingerprint installed runtime distribution: {name}") from error


def capture_scientific_runtime():
    """Fresh installed-source/native-binary closure for explicit v2 registration.

    Modern RECORD installs plus package-tree scans bind metadata, provenance,
    native libraries, data and unrecorded package files. Editable installs need
    top_level.txt and resolvable local modules; their entire module trees are
    hashed, not a VCS revision. No result or file digest is cached.
    Whole package/namespace trees (including this project's active modules)
    are conservative: unrelated orchestration edits can invalidate v2 evidence.
    The active project tree may be a byte-identical relocated frozen overlay;
    its installed RECORD/provenance remain independently bound. Other editable
    distributions must still resolve within their declared local project root.
    Roots request base dependencies only; extras are followed when a transitive
    requirement explicitly requests them, not inferred from installed packages.

    Exclusions/trust: __pycache__ and source-backed bytecode, inactive/unrequested extras,
    interpreter/stdlib, externally loaded native/system libraries, and files
    outside recorded package/module trees. Installer metadata, normal import
    resolution, and source-validating Python bytecode caches remain trusted.
    Verification requires a quiescent installation, not an atomic filesystem snapshot.
    This inventories installed identities; it does not solve version constraints.
    """
    environment = _marker_environment()
    evidence = {"version": _RUNTIME_VERSION, "environment": environment,
                "distributions": _runtime_closure(_installed_distribution, environment)}
    _project_sources(evidence)
    return evidence


def _validated_runtime(protocol):
    evidence = protocol.get(RUNTIME_FIELD)
    if (not isinstance(evidence, dict) or set(evidence) != {"version", "environment", "distributions"}
            or evidence["version"] != _RUNTIME_VERSION):
        raise ScientificContractError("Missing or unsupported scientific runtime package evidence.")
    environment, distributions = evidence["environment"], evidence["distributions"]
    if (not isinstance(environment, dict) or set(environment) != set(_marker_environment())
            or any(not isinstance(value, str) for value in environment.values())
            or not isinstance(distributions, dict)):
        raise ScientificContractError("Incomplete scientific runtime package evidence.")
    fields = {"version", "requires", "providesExtras", "selectedExtras", "files"}
    for name, entry in distributions.items():
        if (not isinstance(name, str) or re.fullmatch(_NAME, name) is None
                or _normalized_name(name) != name or not isinstance(entry, dict) or set(entry) != fields
                or not isinstance(entry["version"], str) or not entry["version"]):
            raise ScientificContractError("Invalid scientific runtime distribution evidence.")
        for field in ("requires", "providesExtras", "selectedExtras"):
            values = entry[field]
            if (not isinstance(values, list) or any(not isinstance(value, str) for value in values)
                    or values != sorted(set(values))):
                raise ScientificContractError("Invalid scientific runtime dependency evidence.")
        if any(re.fullmatch(_NAME, value) is None or _normalized_name(value) != value
               for value in entry["providesExtras"] + entry["selectedExtras"]):
            raise ScientificContractError("Invalid scientific runtime dependency extras.")
        files = entry["files"]
        if (not isinstance(files, dict) or not files
                or any(not isinstance(path, str) or not path or not isinstance(digest, str)
                       or _DIGEST.fullmatch(digest) is None for path, digest in files.items())):
            raise ScientificContractError("Incomplete scientific runtime file fingerprints.")

    def claimed(name):
        if name not in distributions:
            raise ScientificContractError(f"Missing required scientific runtime distribution: {name}")
        return distributions[name]

    if _runtime_closure(claimed, environment) != distributions:
        raise ScientificContractError("Incomplete or inconsistent scientific runtime dependency closure.")
    if any(distributions[_normalized_name(name)]["version"] != protocol["versions"][name]
           for name in RUNTIME_PACKAGES):
        raise ScientificContractError("Scientific runtime versions disagree with package evidence.")
    if any(protocol["sourceSha256"][name] != digest
           for name, digest in _project_sources(evidence).items() if name in protocol["sourceSha256"]):
        raise ScientificContractError("Scientific source and active runtime fingerprints disagree.")
    return evidence
