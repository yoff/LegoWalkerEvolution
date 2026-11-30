"""Budgeted, resumable evolutionary trials; F# owns every genome proposal."""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import platform
import shutil
import subprocess
import sys
from dataclasses import asdict
from pathlib import Path

from .bridge import AdapterError, SIMULATOR_REVISION, check, library_fingerprint, load_manifest, logical_foot_count, write_json
from .evaluation import EvaluationOptions, evaluate
from .payload import load_profile
from .selection import CATEGORIES, GRAMMAR, LEGACY_CATEGORIES, ROOT, SEARCH_POLICY, canonical, categories_for, category, category_descriptors, category_genome, design_identity, evidence_invalidation, fitness, foot_count_categories, identity, is_qualified, now, trusted_result, validate_search_candidate, validate_search_manifest
from .archive import Archive, locked
from .schema import MIN_WALKER_FEET, MAX_FEET


def construction_solver(generator):
    directory = Path(generator.command[1]).parent
    executable = directory / "z3"
    if not executable.is_file() and directory.parent.name != "protocol-source":
        executable = Path(sys.executable).with_name("z3")
    if not executable.is_file() or not os.access(executable, os.X_OK):
        raise AdapterError("Current campaign construction requires Z3; install the solver extra "
                           "(python -m pip install -e '.[solver]') and prepare the runtime.")
    return executable.resolve()


class Generator:
    def __init__(self, dotnet, dll):
        self.command = [str(dotnet), str(dll)]

    def invoke(self, *arguments):
        result = subprocess.run([*self.command, *map(str, arguments)], capture_output=True, text=True)
        if result.returncode:
            raise AdapterError(f"F# generator failed ({result.returncode}): {result.stderr.strip()}")
        return result.stdout

    def manual_edits(self, parent):
        value = json.loads(self.invoke("walker-edits", "--parent", parent))
        if value.get("dynamicTrials") != 0 or not isinstance(value.get("edits"), list):
            raise AdapterError("Native edit catalog is invalid.")
        return value

    def apply_edit(self, parent, output, edit, limit=2):
        if limit not in (1, 2):
            raise AdapterError("Manual edits allow one or two physical realizations.")
        result = subprocess.run([*self.command, "propose-walker", "--parent", str(parent),
                                 "--output", str(output), "--seed", "0", "--edit", edit, "--limit", str(limit)],
                                capture_output=True, text=True, timeout=180)
        path = output / "candidates.json"
        if result.returncode not in (0, 1) or not path.is_file():
            raise AdapterError(f"Native manual edit failed ({result.returncode}): {result.stderr.strip()}")
        summary = json.loads(path.read_text())
        manifest = load_manifest(parent / "manifest.json")
        if (summary.get("selectedEdit") != edit or summary.get("counts", {}).get("dynamicTrials") != 0
                or summary.get("parentGenotypeId") != manifest["motion"]["genotypeId"]
                or not isinstance(summary.get("generated"), list)
                or len(summary["generated"]) > limit or bool(summary["generated"]) != (result.returncode == 0)):
            raise AdapterError("Manual edit returned inconsistent provenance or results.")
        summary["manualRuntime"] = {
            "generator": str(Path(self.command[1]).resolve()),
            "binaries": {name: hashlib.sha256(Path(self.command[1]).with_name(name).read_bytes()).hexdigest()
                         for name in ("LegoWalkers.Cli.dll", "LegoWalkers.Core.dll")}}
        return summary

    def propose(self, pairs, remote, towing, seed, attempt, parent):
        args = ["propose", "--pairs", pairs, "--variant", "remote" if remote else "wired",
                "--towing", "yes" if towing else "no",
                "--seed", seed, "--attempt", attempt]
        if parent is not None:
            args += ["--parent", parent]
        return json.loads(self.invoke(*args))

    def propose_native(self, parent, output, seed, attempt, limit):
        from .discovery import POLICY
        command = ["propose-walker", "--parent", parent, "--output", output, "--seed", seed,
                   "--attempt", attempt, "--limit", limit]
        result = subprocess.run([*self.command, *map(str, command)], capture_output=True, text=True)
        summary_file = output / "candidates.json"
        if result.returncode not in (0, 1) or not summary_file.exists():
            raise AdapterError(f"Native F# proposal failed ({result.returncode}): {result.stderr.strip()}")
        try:
            summary = json.loads(summary_file.read_text())
        except json.JSONDecodeError as error:
            raise AdapterError(f"Native F# proposal left invalid summary JSON: {error}") from error
        if (not isinstance(summary, dict) or not isinstance(summary.get("counts"), dict)
                or not isinstance(summary.get("generated"), list) or not isinstance(summary.get("rejected"), list)
                or not isinstance(summary.get("gates"), list)
                or any(not isinstance(gate, dict) for gate in summary["gates"])
                or summary["counts"].get("exported") != len(summary["generated"])
                or len(summary["generated"]) > limit):
            raise AdapterError("Native F# proposal returned an invalid bounded realization batch.")
        if (not isinstance(summary, dict) or summary.get("mutationVersion") != POLICY["mutationVersion"]
                or summary.get("seed") != seed or summary.get("attempt") != attempt
                or not isinstance(summary.get("changed"), list) or not summary["changed"]
                or not isinstance(summary.get("generated"), list)
                or summary.get("counts", {}).get("dynamicTrials") != 0
                or bool(summary["generated"]) != (result.returncode == 0)
                or (result.returncode == 1 and not (summary.get("rejected") or any(
                    gate.get("outcome") == "reject" for gate in summary.get("gates", []))))):
            raise AdapterError("Native F# proposal returned an inconsistent mutation/rejection summary.")
        return summary

    def build_native(self, parent, output, *, layers=1, placements=None, seen_requests=(), balance_model=None):
        from .motion_carry import POLICY

        command = ["build-walker", "--parent", str(parent), "--output", str(output),
                   "--limit", "1", "--steps", str(POLICY["samples"]),
                   "--foot-policy", "paired-plates", "--foot-layers", str(layers),
                   "--ground-clearance-ldu", str(POLICY["groundClearanceLdu"]),
                   "--constraint-solver", str(construction_solver(self))]
        if placements is not None:
            command += ["--target-placements", str(placements)]
        if seen_requests:
            command += ["--seen-requests", json.dumps(list(seen_requests))]
        if balance_model is not None:
            command += ["--balance-model", str(balance_model)]
        result = subprocess.run([*self.command, *command], capture_output=True, text=True, timeout=600)
        summary_file = output / "candidates.json"
        if result.returncode not in (0, 1) or not summary_file.is_file():
            raise AdapterError(f"Motion-first construction failed ({result.returncode}): {result.stderr.strip()}")
        summary = json.loads(summary_file.read_text())
        original = load_manifest(parent / "manifest.json")
        if (summary.get("parentGenotypeId") != original["motion"]["genotypeId"]
                or summary.get("counts", {}).get("dynamicTrials") != 0
                or summary.get("counts", {}).get("exported") != len(summary.get("generated", []))
                or len(summary.get("generated", [])) > 1
                or bool(summary.get("generated")) != (result.returncode == 0)
                or (result.returncode == 1 and not summary.get("rejected"))
                or summary.get("motionFirst", {}).get("packagingVersion") != POLICY["packagingVersion"]
                or summary.get("motionFirst", {}).get("theoryVersion") != POLICY["theoryVersion"]):
            raise AdapterError("Motion-first construction returned inconsistent provenance, bounds or results.")
        request = json.loads((output / "request.json").read_text())
        program = json.loads((parent / "program.json").read_text())["program"]
        if (request["reference"] != program or request["drive"]["motorClockScale"] != 1
                or request["groundClearance"]["minimumNonFootClearanceLdu"] != POLICY["groundClearanceLdu"]):
            raise AdapterError("Motion-first construction changed its reference intent, input clock or ground requirement.")
        if balance_model is not None and request.get("balance") != json.loads(Path(balance_model).read_text()):
            raise AdapterError("Motion-first construction changed or omitted the requested balance estimate.")
        source = json.loads((parent / "realization.json").read_text())
        for entry in summary["generated"]:
            candidate = output / entry["directory"]
            genome = json.loads((candidate / "realization.json").read_text())
            if any(genome.get(key) != source.get(key) for key in ("speed", "maxTorque", "remote", "towWagon")):
                raise AdapterError("Motion-first construction changed electrical control or payload mode.")
            if not all((candidate / name).is_file() for name in ("ground-plan.json", "construction-proof.json")):
                raise AdapterError("Motion-first construction omitted its ground plan or construction proof.")
        return summary

    def repair_native(self, parent, output, feedback, limit):
        from .discovery import POLICY
        hints = json.loads(feedback.read_text())
        if hints.get("kind") == "stance-support-mass-layout":
            from .stance_support import repair_mass_layout
            return repair_mass_layout(self, parent, output, feedback, hints, limit)
        conflicts = None
        if hints.get("kind") in ("initial-self-interference", "motion-self-interference") and "pairs" in hints:
            pairs = hints["pairs"]
            if (not isinstance(pairs, list) or not pairs
                    or any(not isinstance(pair, list) or len(pair) != 2 or pair[0] == pair[1]
                           or any(not isinstance(part, str) or not part.strip() for part in pair)
                           for pair in pairs)):
                raise AdapterError("Connection grammar repair requires nonempty pairs of distinct part IDs.")
            conflicts = feedback.with_name(feedback.stem + "-conflicts.json")
            write_json(conflicts, {"pairs": pairs})
            selected = feedback.with_name(feedback.stem + "-targets.json")
            write_json(selected, {key: value for key, value in hints.items() if key != "pairs"})
            feedback = selected
        command = ["construct-walker", "--parent", parent, "--output", output,
                   "--feedback", feedback, "--limit", limit]
        if conflicts is not None:
            command += ["--conflicts", conflicts]
        result = subprocess.run([*self.command, *map(str, command)], capture_output=True, text=True)
        summary_file = output / "candidates.json"
        if result.returncode not in (0, 1) or not summary_file.is_file():
            raise AdapterError(f"Native F# construction repair failed ({result.returncode}): {result.stderr.strip()}")
        try:
            summary = json.loads(summary_file.read_text())
        except json.JSONDecodeError as error:
            raise AdapterError(f"Native F# repair left invalid summary JSON: {error}") from error
        manifest = load_manifest(parent / "manifest.json")
        if (not isinstance(summary, dict) or not isinstance(summary.get("counts"), dict)
                or summary.get("constructionVersion") != POLICY["construction"]["version"]
                or (conflicts is not None
                    and summary.get("grammarVersion") != POLICY["construction"]["grammar"]["version"])
                or summary.get("parentGenotypeId") != manifest["motion"]["genotypeId"]
                or summary.get("mechanismId") != manifest["motion"]["mechanismId"]
                or summary.get("operation") != "repair-realization"
                or not isinstance(summary.get("changed"), list) or not summary["changed"]
                or not isinstance(summary.get("generated"), list) or len(summary["generated"]) > limit
                or summary.get("counts", {}).get("dynamicTrials") != 0
                or type(summary["counts"].get("realizationAttempts")) is not int
                or not 0 <= summary["counts"]["realizationAttempts"] <= limit
                or summary["counts"].get("exported") != len(summary["generated"])
                or bool(summary["generated"]) != (result.returncode == 0)
                or (not summary["generated"] and not any(gate.get("outcome") == "reject"
                                                       for gate in summary.get("gates", [])))):
            raise AdapterError("Native F# repair returned an inconsistent bounded construction summary.")
        return summary


def protocol_definition(generator, library, options, profile):
    from .completed_observation import FIELD as observation_field, VERSION as observation_version
    from .motor import definition as motor_definition
    from .motion_carry import POLICY as construction_policy
    from .scientific_identity import (RUNTIME_FIELD, RUNTIME_PACKAGES, SCIENTIFIC_SOURCES,
                                      capture_scientific_runtime, scientific_contract,
                                      scientific_runtime_sources)
    options.validate()
    try:
        compiled = json.loads(generator.invoke("construction-policy"))
    except (AdapterError, json.JSONDecodeError) as error:
        raise AdapterError("Compiler construction policy is invalid; rebuild the CLI before preparing runtime.") from error
    if (not isinstance(compiled, dict)
            or any(compiled.get(name) != construction_policy[name] for name in ("theoryVersion", "packagingVersion"))):
        raise AdapterError("Compiler construction policy differs from current source; rebuild the CLI before preparing runtime.")
    catalog = [line.split()[0] for line in generator.invoke("catalog").splitlines()]
    sources = [*sorted((ROOT / "src/LegoWalkers.Core").glob("*.fs")),
               *[Path(__file__).with_name(name) for name in
                 ("bridge.py", "collision.py", "evaluation.py", "joint_tree.py", "spatial_gears.py", "stance_support.py", "motion_carry.py", "motor.py", "payload.py", "ground.py", "schema.py", "evolution.py",
                  "native_episode.py", "discovery.py", "leg_family_migration.py", "population.py", "parallel.py", "trial_accounting.py", "prescreen.py", "pipeline.py", "media_artifacts.py", "screening.py", "screening_reports.py", "observations.py", "completed_observation.py", "cycles.py", "qualification.py", "mass_layout.py", "phase_clearance.py", "campaign.py", "preparation.py", "upgrades.py", "provenance.py", "archive_read.py", "archive.py", "selection.py", "storage.py", "publication.py", "admission.py", "simulation_gate.py", "support_surfaces.py", "user_pool.py")],
               ROOT / "src/LegoWalkers.Cli/Program.fs"]
    sources = sorted(set(sources) | {ROOT / name for name in SCIENTIFIC_SOURCES})
    settings = asdict(options)
    settings["payload_profile"] = None
    from .cycles import FORWARD_CONVENTION_VERSION
    from .qualification import VERSION as qualification_version
    runtime = capture_scientific_runtime()
    protocol = {
        "schemaVersion": 1, "grammarVersion": GRAMMAR, "simulatorRevision": SIMULATOR_REVISION,
        "categories": [category_genome(*item) for item in CATEGORIES],
        "searchPolicy": SEARCH_POLICY,
        "partsDependencySha256": library_fingerprint(library, catalog),
        "sourceSha256": {str(path.relative_to(ROOT)): hashlib.sha256(path.read_bytes()).hexdigest()
                         for path in sources},
        "generatorBinarySha256": {
            **{name: hashlib.sha256(Path(generator.command[1]).with_name(name).read_bytes()).hexdigest()
               for name in ("LegoWalkers.Cli.dll", "LegoWalkers.Core.dll")},
            "z3": hashlib.sha256(construction_solver(generator).read_bytes()).hexdigest(),
        },
        "versions": {name: runtime["distributions"][name]["version"] for name in RUNTIME_PACKAGES},
        "scientificCompatibility": scientific_contract(version=2, source_revision=2),
        observation_field: observation_version,
        RUNTIME_FIELD: runtime,
        "evaluation": settings, "payloadProfile": profile,
        "qualification": {"policyVersion": qualification_version,
                          "maxTiltDegrees": 60, "maxClosureErrorMeters": .002,
                          "minimumLogicalFeet": MIN_WALKER_FEET, "maximumLogicalFeet": MAX_FEET,
                          "maxSelfPenetrationMeters": .0001, "minimumMotorTurns": 1,
                          "positiveForwardMotion": True, "selfCollision": True, "freeChassis": True,
                          "forwardConvention": FORWARD_CONVENTION_VERSION,
                          "allowedGroundContacts": "designated-foot-regions-only",
                          "groundContactDistanceThresholdMeters": 0.0, "maximumFootRegionRadiusMeters": .004},
        "selection": "Qualified: speed, then lower work. Prototypes: collision/closure/upright/allowed-ground/cycle gates, turns, speed.",
        "controller": motor_definition(options.motor_model, options.speed, options.torque),
        "power": "Remote only: onboard 8881 AA + 8884 with actual payload masses and ideal electrical supply.",
        "schedule": "Balanced foot-count bins; alternate within-bin and global elite parents. Foot count does not restrict ancestry.",
        "wagon": "Excluded from active search; historical towing results and export recipes are preserved.",
    }
    protocol["sourceSha256"].update(scientific_runtime_sources(protocol))
    return protocol


def freeze_runtime(archive, protocol, generator):
    destination = archive.directory / "protocol-source"
    sources = {ROOT / name for name in protocol["sourceSha256"]}
    sources.update(Path(__file__).parent.glob("*.py"))
    sources.update((ROOT / "src").glob("*/*.fsproj"))
    sources.update((ROOT / "src").glob("*/*.html"))
    sources.update(ROOT / name for name in ("global.json", "pyproject.toml", "scripts/preview.py",
                                           "scripts/render_preview.py", "simulator/legowalkers_sim/payloads.json"))
    for path in sources:
        target = destination / path.relative_to(ROOT)
        if not target.exists():
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(path, target)
    binary = Path(generator.command[1]).parent
    solvers = [construction_solver(generator)] if "z3" in protocol["generatorBinarySha256"] else []
    for path in [*binary.glob("*.dll"), *binary.glob("*.json"), *solvers]:
        target = destination / "generator" / path.name
        if not target.exists():
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(path, target)
    for name, expected in protocol["sourceSha256"].items():
        if hashlib.sha256((destination / name).read_bytes()).hexdigest() != expected:
            raise AdapterError(f"Frozen protocol source checksum mismatch: {name}")
    for name, expected in protocol["generatorBinarySha256"].items():
        if hashlib.sha256((destination / "generator" / name).read_bytes()).hexdigest() != expected:
            raise AdapterError(f"Frozen compiler checksum mismatch: {name}")
    provenance = archive.directory / "provenance.json"
    if not provenance.exists():
        write_json(provenance, {"python": sys.version, "platform": platform.platform(),
                               "protocol": identity(protocol), "sourceSnapshot": "protocol-source",
                               "note": "Original hash-verified implementation and compiler; do not edit."})
    generator.command[1] = str(destination / "generator" / Path(generator.command[1]).name)


def render_representative(archive, row, blender):
    from .rendering import render_representative as render

    return render(archive, row, blender)


def search(archive, generator, library, options, blender=None):
    from .gallery import publish

    protocol = archive.protocol()
    if protocol.get("execution", {}).get("simulationGateAccounting"):
        raise AdapterError("Replacement simulation accounting requires the native queue dispatcher, not legacy paired search.")
    archive.library = library
    archive.recover()
    archive.set_status("running")
    publish(archive)
    run = archive.db.execute("SELECT * FROM run").fetchone()
    categories = categories_for(protocol)
    foot_only = foot_count_categories(protocol)
    per_category = run["budget"] // len(categories)
    try:
        from .parallel import TrialPool
        with TrialPool(archive, 1, evaluate, blender) as retries:
            retries.retry_interrupted(library, options)
        for round_index in range(per_category):
            for index, (pairs, remote, towing) in enumerate(categories):
                kind = category(category_genome(pairs, remote, towing), foot_only=foot_only)
                count = archive.db.execute("""
                    SELECT count(*) FROM evaluations e JOIN births b ON b.id=e.birth
                    JOIN designs d ON d.id=b.design WHERE d.category=?
                """, (kind,)).fetchone()[0]
                if count > round_index:
                    continue
                if sum(archive.counts().values()) >= run["budget"]:
                    break
                best = archive.best(kind)
                if foot_only and (best is None or round_index % 2 == 0):
                    best = archive.best()
                if best is None:
                    parent_row = archive.db.execute("""
                        SELECT b.id,b.design FROM births b JOIN designs d ON b.design=d.id
                        WHERE d.category=? AND b.status='generated' ORDER BY b.id DESC LIMIT 1
                    """, (kind,)).fetchone()
                    if parent_row is None and foot_only:
                        parent_row = archive.db.execute("""
                            SELECT b.id,b.design FROM births b WHERE b.status='generated'
                            ORDER BY b.id DESC LIMIT 1
                        """).fetchone()
                    if parent_row is None and not foot_only and (remote or towing):
                        parent_row = archive.db.execute("""
                            SELECT b.id,b.design FROM births b JOIN designs d ON b.design=d.id
                            WHERE d.category=? AND b.status='generated' ORDER BY b.id LIMIT 1
                        """, (category(category_genome(pairs, remote if towing else False, False)),)).fetchone()
                    parent = parent_row["id"] if parent_row else None
                    parent_design = parent_row["design"] if parent_row else None
                else:
                    parent, parent_design = best["birth"], best["design"]
                parent_file = (archive.directory / "designs" / parent_design / "genome.json"
                               if parent_design else None)
                proposal_number = archive.db.execute("""
                    SELECT count(*) FROM births b JOIN designs d ON d.id=b.design WHERE d.category=?
                """, (kind,)).fetchone()[0]
                seed = (run["seed"] + round_index * 1009 + index * 7919) % 2147483647
                for attempt in range(proposal_number, proposal_number + 64):
                    proposal = generator.propose(pairs, remote, towing, seed, attempt, parent_file)
                    genome = proposal["genome"]
                    identifier = design_identity(genome)
                    duplicate = archive.db.execute("SELECT 1 FROM designs WHERE id=?", (identifier,)).fetchone()
                    status = "duplicate" if duplicate else ("generated" if proposal["accepted"] else "generation-rejected")
                    errors = "; ".join(proposal["errors"]) or None
                    birth, identifier = archive.record_birth(
                        genome, parent, proposal["operation"], proposal["changed"], status, errors)
                    design = archive.directory / "designs" / identifier
                    if not duplicate:
                        write_json(design / "genome.json", genome)
                    if duplicate or not proposal["accepted"]:
                        publish(archive)
                        continue
                    candidate = design / "candidate"
                    try:
                        generator.invoke("generate", "--genome", design / "genome.json", "--output", candidate)
                        checked = check(candidate / "manifest.json", library)
                        if foot_only:
                            validate_search_candidate(checked, pairs*2)
                        write_json(design / "compatibility.json", checked.report)
                    except (AdapterError, OSError) as error:
                        print(f"ERROR [{kind} proposal {birth}]: {error}", file=sys.stderr, flush=True)
                        with archive.db:
                            archive.db.execute("UPDATE births SET status='compatibility-rejected',error=? WHERE id=?",
                                               (str(error), birth))
                        write_json(design / "error.json", {"status": "compatibility-rejected", "error": str(error)})
                        publish(archive)
                        continue
                    with TrialPool(archive, 1, evaluate) as simulations:
                        simulations.submit(birth, checked, options)
                    publish(archive)
                    representative = archive.best(kind)
                    if blender is not None and representative is not None:
                        render_representative(archive, representative, blender)
                        publish(archive)
                    break
                else:
                    raise AdapterError(f"Exhausted 64 proposals for {kind}; archive preserved. Expand grammar or start a new run.")
        archive.set_status("complete")
    except (AdapterError, OSError, KeyboardInterrupt):
        archive.set_status("paused")
        publish(archive)
        raise
    publish(archive)
    return {"status": "complete", "evaluations": archive.counts(), "page": str(archive.directory / "preview.html")}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--ldraw-library", type=Path, default=os.environ.get("LDRAW_LIBRARY"))
    parser.add_argument("--dotnet", type=Path, default=ROOT / ".tools/dotnet/dotnet")
    parser.add_argument("--generator", type=Path, default=ROOT / "src/LegoWalkers.Cli/bin/Debug/net10.0/LegoWalkers.Cli.dll")
    parser.add_argument("--budget", type=int, default=12)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--resume", action="store_true")
    parser.add_argument("--payload-profile", type=Path)
    parser.add_argument("--blender", type=Path)
    parser.add_argument("--publish-only", action="store_true")
    parser.add_argument("--candidate-batch", type=Path,
                        help="Evaluate an immutable whole-walker realization batch instead of legacy evolution")
    parser.add_argument("--discover", action="store_true", help="Evolve native motion programs after evaluating founders")
    parser.add_argument("--defer-construction", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--cycle-aware", action="store_true", help="Bound runtime from gearing and require repeatable complete gait cycles")
    parser.add_argument("--short-gate", type=float, default=2.0,
                        help="Early safety gate after settling, in driven seconds (default: 2; 0 disables)")
    parser.add_argument("--reuse-archive", type=Path, action="append", default=[], help="Reuse compatible founder measurements with original provenance")
    parser.add_argument("--simulation-workers", type=int, default=1,
                        help="Maximum concurrent native simulations; legacy paired evolution remains serial")
    parser.add_argument("--screening-workers", type=int, default=1,
                        help="Concurrent screening/preflight processes for native discovery")
    args = parser.parse_args(argv)
    try:
        if args.publish_only:
            from .gallery import publish
            if not (args.output / "archive.sqlite3").exists():
                raise AdapterError("No existing archive to publish.")
            archive = Archive(args.output)
            publish(archive)
            archive.db.close()
            return 0
        if args.discover and args.candidate_batch is None:
            raise AdapterError("--discover requires a complete native --candidate-batch.")
        from .trial_accounting import worker_count
        worker_count(args.simulation_workers)
        from .prescreen import validate_workers
        validate_workers(args.screening_workers)
        if args.screening_workers > 1 and not args.discover:
            raise AdapterError("Parallel screening requires native --discover.")
        if args.simulation_workers > 1 and args.candidate_batch is None:
            raise AdapterError("Parallel simulations require a native --candidate-batch.")
        if args.reuse_archive and not args.discover:
            raise AdapterError("--reuse-archive requires native --discover.")
        if args.budget <= 0 or (args.candidate_batch is None and args.budget % len(CATEGORIES)):
            raise AdapterError(f"Budget must be a positive multiple of {len(CATEGORIES)}, balanced across the remote-only foot-count bins.")
        if args.ldraw_library is None:
            raise AdapterError("Supply --ldraw-library or set LDRAW_LIBRARY.")
        args.ldraw_library = args.ldraw_library.expanduser().resolve()
        if not 0 <= args.seed < 2147483647:
            raise AdapterError("Seed must be between 0 and 2147483646.")
        options = EvaluationOptions(duration=20, timestep=.002, capture_poses=True,
                                    payload_profile=str(args.payload_profile.resolve()) if args.payload_profile else None,
                                    cycle_aware=args.cycle_aware, short_gate=args.short_gate)
        profile = load_profile(args.payload_profile)
        generator = Generator(args.dotnet, args.generator)
        protocol = protocol_definition(generator, args.ldraw_library, options, profile)
        if args.candidate_batch is not None:
            from .native_episode import native_protocol
            protocol = native_protocol(protocol, args.candidate_batch.resolve(), discover=args.discover,
                                       reuse_archives=args.reuse_archive, simulation_workers=args.simulation_workers,
                                       screening_workers=args.screening_workers, defer_construction=args.defer_construction)
        from .campaign import require_active
        require_active(args.output.resolve())
        with locked(args.output.resolve()):
            require_active(args.output.resolve())
            archive = Archive(args.output)
            archive.initialize(protocol, args.budget, args.seed, args.resume)
            freeze_runtime(archive, protocol, generator)
            # Freeze the actual mass inputs as well as their protocol identity.
            profile_file = archive.directory / "payload-profile.json"
            if not profile_file.exists():
                write_json(profile_file, profile)
            if load_profile(profile_file) != profile:
                raise AdapterError("Archived payload profile changed; refusing to mix mass assumptions.")
            options = EvaluationOptions(duration=20, timestep=.002, capture_poses=True,
                                        payload_profile=str(profile_file), cycle_aware=args.cycle_aware,
                                        short_gate=args.short_gate)
            try:
                if args.discover:
                    from .discovery import search_discovery
                    result = search_discovery(archive, generator, args.candidate_batch.resolve(),
                                              args.ldraw_library, options, args.blender, workers=args.simulation_workers)
                elif args.candidate_batch is not None:
                    from .native_episode import search_native
                    result = search_native(archive, args.candidate_batch.resolve(), args.ldraw_library, options,
                                           args.blender, workers=args.simulation_workers)
                else:
                    result = search(archive, generator, args.ldraw_library, options, args.blender)
            finally:
                archive.db.close()
        print(json.dumps(result, indent=2))
        return 1 if result.get("failures", 0) else 0
    except (AdapterError, OSError, json.JSONDecodeError, sqlite3.Error) as error:
        print(f"ERROR: {error}", file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        print("Evolution paused; resume uses the remaining budget, not repeated interrupted trials.", file=sys.stderr)
        return 130


if __name__ == "__main__":
    raise SystemExit(main())
