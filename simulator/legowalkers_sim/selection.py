"""Selection policy and nominal protocol identities, independent of archive mutation."""

import hashlib
import json
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path

from .errors import AdapterError
from .schema import MIN_WALKER_FEET, MAX_FEET, logical_foot_count


@dataclass(frozen=True)
class ProtocolIdentity:
    value: str

    def __post_init__(self):
        if (not isinstance(self.value, str) or len(self.value) != 64
                or any(character not in "0123456789abcdef" for character in self.value)):
            raise AdapterError("A protocol identity requires its canonical SHA-256.")

    @classmethod
    def from_record(cls, value, definition):
        identifier = cls(value)
        if identifier != cls(identity(definition)):
            raise AdapterError("Archive protocol identity does not match its immutable definition.")
        return identifier


ROOT = Path(__file__).resolve().parents[2]


GRAMMAR = "technic-fourbar-v5"


LEGACY_CATEGORIES = [(pairs, remote, towing) for pairs in (1, 2, 3)
                     for remote in (False, True) for towing in (False, True)]


CATEGORIES = [(pairs, True, False) for pairs in range(1, MAX_FEET//2+1)]


SEARCH_POLICY = {"categoryDescriptor": "logical-foot-count", "minimumFeet": MIN_WALKER_FEET, "maximumFeet": MAX_FEET,
                 "power": "remote", "towing": False, "lineage": "cross-category"}


def categories_for(protocol):
    if "categories" not in protocol:
        return [(pairs, remote, None) for remote in (False, True) for pairs in (1, 2, 3)]
    return [(item["pairs"], item["remote"], item["towWagon"]) for item in protocol["categories"]]


def category_descriptors(protocol):
    if protocol.get("grammarVersion") == "technic-motion-v3":
        return [(f"{item['footCount']}-feet", item["footCount"], True, False)
                for item in protocol["categories"]]
    return [(category(category_genome(pairs, remote, towing), foot_only=foot_count_categories(protocol)),
             pairs*2, remote, towing) for pairs, remote, towing in categories_for(protocol)]


def category_genome(pairs, remote, towing):
    return {"pairs": pairs, "remote": remote, **({"towWagon": towing} if towing is not None else {})}


def canonical(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False)


def identity(value):
    return hashlib.sha256(canonical(value).encode()).hexdigest()


def design_identity(genome):
    genes = {key: value for key, value in genome.items() if key != "seed"}
    return identity({"grammarVersion": GRAMMAR, "genome": genes})


def category(genome, *, foot_only=False):
    if foot_only:
        return f"{genome['pairs'] * 2}-feet"
    name = f"four-bar-{genome['pairs'] * 2}-{'remote' if genome['remote'] else 'wired'}"
    return name + ("-towing" if genome["towWagon"] else "-solo") if "towWagon" in genome else name


def foot_count_categories(protocol):
    return protocol.get("searchPolicy", {}).get("categoryDescriptor") == "logical-foot-count"


def validate_search_candidate(checked, expected_feet):
    count = validate_search_manifest(checked.manifest, expected_feet)
    checked.report["logicalFootCount"] = count


def validate_search_manifest(manifest, expected_feet):
    count = logical_foot_count(manifest)
    genome = manifest["genome"]
    if (not MIN_WALKER_FEET <= count <= MAX_FEET or count != expected_feet or genome.get("remote") is not True
            or genome.get("towWagon") is not False or manifest.get("groundWheels")):
        raise AdapterError("Realized design violates the remote/solo inferred-foot-count search policy.")
    return count


def now():
    return datetime.now(timezone.utc).isoformat()


def evidence_invalidation(protocol):
    if protocol.get("simulatorRevision") == "7db4596fe7f970fadc7b53893be32b4b93249d9e":
        return ("Invalidated mass-property evidence: reflected LDraw winding could produce invalid "
                "centres of mass and enormous rotational inertia. Corrected simulation is required.")
    return None


def trusted_result(result, protocol):
    reason = evidence_invalidation(protocol)
    if reason is None:
        return result
    metrics = result["metrics"]
    return {**result, "evidenceInvalidation": reason,
            "metrics": {**metrics, "eligibleForRanking": False,
                        "rankingRejectionReasons": list(dict.fromkeys([
                            *metrics.get("rankingRejectionReasons", []), "invalidated-mass-properties"]))}}


def is_qualified(result):
    if result.get("evidenceInvalidation"):
        return False
    ground_ok = "groundContact" not in result or not result["groundContact"]["forbiddenContactDetected"]
    metrics = result["metrics"]
    feet_ok = ("logicalFootCount" not in metrics
               or (type(metrics["logicalFootCount"]) is int
                   and MIN_WALKER_FEET <= metrics["logicalFootCount"] <= MAX_FEET))
    gait = result.get("gait")
    cycles_ok = gait is None or (gait["completeCycles"] >= gait["requiredCycles"]
                                and gait["repeatableForwardMotion"] is True)
    return result["status"] == "evaluated" and metrics["eligibleForRanking"] and ground_ok and feet_ok and cycles_ok


def fitness(result):
    if result.get("evidenceInvalidation"):
        return (-1,)
    m = result["metrics"]
    if is_qualified(result):
        return (1, m["speedMetersPerSecond"], -m["absoluteMechanicalWorkJoules"])
    return (0, result["status"] != "interference", m["closureWithinTolerance"],
            not m["fallen"], "groundContact" not in result or not result["groundContact"]["forbiddenContactDetected"],
            result["collision"]["fullMotorCycle"],
            result.get("gait", {}).get("cycleCoverage", min(abs(turns) for turns in m["motorTurns"])), m["speedMetersPerSecond"],
            -result["collision"]["maxSelfPenetrationMeters"])
