"""Checked archive ancestry, independent of orchestration and presentation."""

from dataclasses import dataclass
import json
from pathlib import Path
import re
from typing import Iterable, Mapping

from .errors import AdapterError


@dataclass(frozen=True)
class ArchiveBirth:
    archive: Path
    birth: int


@dataclass(frozen=True)
class PortableSeed:
    identifier: str
    label: str
    node: str


@dataclass(frozen=True)
class PreparedParent:
    seed: str
    source: ArchiveBirth
    source_design: str
    target_design: str
    founder: ArchiveBirth | None
    historical_measurement: bool
    portable_seed: PortableSeed | None


@dataclass(frozen=True)
class UpgradeProvenance:
    source_archive: Path
    parents: tuple[PreparedParent, ...]


@dataclass(frozen=True)
class CampaignCarry:
    parent: PreparedParent
    version: str


@dataclass(frozen=True)
class ImportedFounder:
    parent: PreparedParent
    seed: PortableSeed


def _text(value, field):
    if not isinstance(value, str) or not value.strip():
        raise AdapterError(f"Invalid upgrade provenance: {field} must be a nonempty string.")
    return value


def _path(value, field):
    text = _text(value, field)
    if "\0" in text:
        raise AdapterError(f"Invalid upgrade provenance: {field} contains a null character.")
    return Path(text).resolve()


def _birth(archive, birth, field):
    if type(birth) is not int or birth < 1:
        raise AdapterError(f"Invalid upgrade provenance: {field} must identify a positive birth.")
    return ArchiveBirth(_path(archive, field), birth)


def _design(value, field):
    if not isinstance(value, str) or re.fullmatch("[a-f0-9]{64}", value) is None:
        raise AdapterError(f"Invalid upgrade provenance: {field} must be a genotype SHA-256.")
    return value


def parse_upgrade(value: object) -> UpgradeProvenance:
    if not isinstance(value, dict) or type(value.get("schemaVersion")) is not int or value["schemaVersion"] != 1:
        raise AdapterError("Invalid upgrade provenance: unsupported schema.")
    source = _path(value.get("sourceArchive"), "sourceArchive")
    rows = value.get("parents")
    if not isinstance(rows, list):
        raise AdapterError("Invalid upgrade provenance: parents must be a list.")
    parents = []
    seeds, source_designs, target_designs = set(), set(), set()
    for row in rows:
        if not isinstance(row, dict):
            raise AdapterError("Invalid upgrade provenance: each parent must be an object.")
        seed = _text(row.get("seed"), "seed")
        source_design = _design(row.get("sourceDesign"), "sourceDesign")
        target_design = _design(row.get("targetDesign", source_design), "targetDesign")
        if seed in seeds or source_design in source_designs or target_design in target_designs:
            raise AdapterError("Invalid upgrade provenance: duplicate seed, source design or target design.")
        seeds.add(seed)
        source_designs.add(source_design)
        target_designs.add(target_design)
        origin = _birth(row.get("sourceArchive", str(source)), row.get("sourceBirth"), "source birth")
        founder = None
        if "founder" in row:
            pair = row["founder"]
            if not isinstance(pair, list) or len(pair) != 2:
                raise AdapterError("Invalid upgrade provenance: founder must be an archive/birth pair.")
            founder = _birth(pair[0], pair[1], "founder")
        historical = row.get("historicalMeasurement", True)
        if type(historical) is not bool:
            raise AdapterError("Invalid upgrade provenance: historicalMeasurement must be boolean.")
        portable = None
        if "portableSeed" in row:
            raw = row["portableSeed"]
            if not isinstance(raw, dict):
                raise AdapterError("Invalid upgrade provenance: portableSeed must be an object.")
            node = raw.get("node")
            if not isinstance(node, str) or re.fullmatch("[a-f0-9]{32}", node) is None:
                raise AdapterError("Invalid upgrade provenance: portableSeed requires an immutable workbench node.")
            portable = PortableSeed(_text(raw.get("id"), "portable seed id"),
                                    _text(raw.get("label"), "portable seed label"), node)
        parents.append(PreparedParent(seed, origin, source_design, target_design, founder, historical, portable))
    return UpgradeProvenance(source, tuple(parents))


def read_upgrade(directory: Path) -> UpgradeProvenance | None:
    path = Path(directory) / "upgrade.json"
    if not path.exists():
        return None
    try:
        value = json.loads(path.read_text())
    except (OSError, UnicodeError, json.JSONDecodeError) as error:
        raise AdapterError(f"Cannot read upgrade provenance {path}: {error}") from error
    return parse_upgrade(value)


def classify_parents(provenance: UpgradeProvenance, versions: Iterable[Mapping[str, object]]) -> tuple[CampaignCarry | ImportedFounder, ...]:
    registered = {}
    identifiers = set()
    for version in versions:
        archive = _path(version.get("archive"), "registered archive")
        identifier = _text(version.get("id"), "registered version")
        if archive in registered or identifier in identifiers:
            raise AdapterError(f"Upgrade provenance has an ambiguously registered archive or version: {archive}.")
        registered[archive] = identifier
        identifiers.add(identifier)
    result = []
    for parent in provenance.parents:
        if parent.source.archive in registered:
            result.append(CampaignCarry(parent, registered[parent.source.archive]))
        elif parent.portable_seed is not None:
            result.append(ImportedFounder(parent, parent.portable_seed))
        else:
            raise AdapterError(f"Population carry-forward source is not registered: {parent.source.archive}.")
    return tuple(result)
