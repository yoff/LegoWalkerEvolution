"""Replayable filesystem moves; database owners decide when to acknowledge them."""

import hashlib
import json
from pathlib import Path

from .errors import AdapterError
from .storage import sync_directory, write_json


def _identity(binding):
    return hashlib.sha256(json.dumps(binding, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()).hexdigest()


def _path(root, relative):
    path = Path(relative)
    if (path.is_absolute() or not path.parts or path.as_posix() != relative
            or any(part in (".", "..") for part in path.parts)):
        raise AdapterError("Publication paths must be nonempty archive-relative paths.")
    target = root / path
    for ancestor in [target, *target.parents]:
        if ancestor == root:
            break
        if ancestor.is_symlink():
            raise AdapterError("Publication paths cannot contain symbolic links.")
    if not target.resolve().is_relative_to(root):
        raise AdapterError("Publication paths cannot escape their archive.")
    return target


def _snapshot(path):
    if path.is_symlink():
        raise AdapterError("Publication cannot move a symbolic link.")
    if path.is_file():
        return {"kind": "file", "files": {"": hashlib.sha256(path.read_bytes()).hexdigest()}}
    if not path.exists():
        return None
    if not path.is_dir():
        raise AdapterError("Publication requires a regular file or directory.")
    files = {}
    for entry in sorted(path.rglob("*")):
        if entry.is_symlink() or not (entry.is_file() or entry.is_dir()):
            raise AdapterError("Publication output contains a symbolic link or special file.")
        if entry.is_file():
            files[entry.relative_to(path).as_posix()] = hashlib.sha256(entry.read_bytes()).hexdigest()
    return {"kind": "directory", "files": files}


class Publication:
    def __init__(self, root, path, record):
        self.root, self.path, self.record = root, path, record

    @classmethod
    def prepare(cls, root, binding, moves):
        root = Path(root).resolve()
        directory = root / ".publication-journal"
        if directory.is_symlink():
            raise AdapterError("Publication journal directory cannot be a symbolic link.")
        directory.mkdir(exist_ok=True)
        sync_directory(root)
        path = directory / f"{_identity(binding)}.json"
        planned = [(source.as_posix(), target.as_posix()) for source, target in moves]
        if path.exists():
            publication = cls.load(root, path)
            actual = [(entry["source"], entry["target"]) for entry in publication.record["moves"]]
            if publication.record["binding"] != binding or actual != planned:
                raise AdapterError("Publication intent differs from its retained operation.")
            return publication
        entries = []
        for source, target in planned:
            origin, destination = _path(root, source), _path(root, target)
            snapshot = _snapshot(origin)
            if snapshot is not None and destination.exists():
                raise AdapterError(f"Publication destination already exists; retaining both outputs: {target}")
            entries.append({"source": source, "target": target, "snapshot": snapshot})
        record = {"version": 1, "binding": binding, "moves": entries, "phase": "prepared"}
        write_json(path, record)
        return cls(root, path, record)

    @classmethod
    def load(cls, root, path):
        root, path = Path(root).resolve(), Path(path)
        if path.is_symlink() or path.parent != root / ".publication-journal":
            raise AdapterError("Publication journal must remain inside its archive.")
        try:
            record = json.loads(path.read_text())
        except json.JSONDecodeError as error:
            raise AdapterError(f"Unreadable publication journal: {path.name}") from error
        if (not isinstance(record, dict) or set(record) != {"version", "binding", "moves", "phase"}
                or type(record["version"]) is not int or record["version"] != 1
                or record["phase"] not in ("prepared", "moved")
                or not isinstance(record["binding"], dict) or not isinstance(record["moves"], list)
                or path.name != f"{_identity(record['binding'])}.json"):
            raise AdapterError("Unsupported or mismatched publication journal.")
        seen = set()
        for entry in record["moves"]:
            if not isinstance(entry, dict) or set(entry) != {"source", "target", "snapshot"}:
                raise AdapterError("Malformed publication move.")
            for name in ("source", "target"):
                if not isinstance(entry[name], str) or entry[name] in seen:
                    raise AdapterError("Publication paths must be distinct strings.")
                _path(root, entry[name])
                seen.add(entry[name])
            snapshot = entry["snapshot"]
            if snapshot is not None:
                if (not isinstance(snapshot, dict) or set(snapshot) != {"kind", "files"}
                        or snapshot["kind"] not in ("file", "directory")
                        or not isinstance(snapshot["files"], dict)
                        or any(not isinstance(name, str) or not isinstance(digest, str)
                               or len(digest) != 64 or any(char not in "0123456789abcdef" for char in digest)
                               for name, digest in snapshot["files"].items())):
                    raise AdapterError("Malformed publication file inventory.")
        return cls(root, path, record)

    def apply(self):
        moved = self.record["phase"] == "moved"
        for entry in self.record["moves"]:
            source, target = (_path(self.root, entry[name]) for name in ("source", "target"))
            expected = entry["snapshot"]
            if expected is None:
                if source.exists():
                    raise AdapterError("Output appeared after its publication intent was recorded.")
                continue
            if source.exists():
                if moved or target.exists() or _snapshot(source) != expected:
                    raise AdapterError("Publication output changed or collides with retained output.")
                target.parent.mkdir(parents=True, exist_ok=True)
                source.rename(target)
                sync_directory(source.parent)
                sync_directory(target.parent)
            elif not target.exists() or (not moved and _snapshot(target) != expected):
                raise AdapterError("Publication output is missing or differs from its recorded inventory.")
        if not moved:
            self.record = {**self.record, "phase": "moved"}
            write_json(self.path, self.record)

    def acknowledge(self):
        if self.record["phase"] != "moved":
            raise AdapterError("Cannot acknowledge an unfinished publication.")
        self.path.unlink()
        sync_directory(self.path.parent)


def pending(root):
    root = Path(root).resolve()
    directory = root / ".publication-journal"
    if directory.is_symlink():
        raise AdapterError("Publication journal directory cannot be a symbolic link.")
    return [Publication.load(root, path) for path in sorted(directory.glob("*.json"))]
