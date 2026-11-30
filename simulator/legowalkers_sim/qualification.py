"""Pure qualification policy; no simulation, archive or presentation dependencies."""

from dataclasses import dataclass
from typing import Protocol

from .schema import MIN_WALKER_FEET, MAX_FEET

VERSION = "walking-qualification-v1"


class EvaluationMode(Protocol):
    @property
    def self_collision(self) -> bool: ...

    @property
    def anchor(self) -> bool: ...

    @property
    def motor_model(self) -> str: ...


@dataclass(frozen=True)
class GaitEvidence:
    complete_cycles: int
    required_cycles: int
    repeatable_forward_motion: bool


@dataclass(frozen=True)
class QualificationEvidence:
    full_motor_cycle: bool
    interference: bool
    fallen: bool
    closure_ok: bool
    directed_forward_meters: float
    logical_feet: int | None
    forbidden_ground: bool = False
    rigid_towing: bool = False
    gait: GaitEvidence | None = None


@dataclass(frozen=True)
class QualificationDecision:
    rejection_reasons: tuple[str, ...]

    @property
    def eligible(self) -> bool:
        return not self.rejection_reasons


def qualify(mode: EvaluationMode, evidence: QualificationEvidence) -> QualificationDecision:
    reasons = [
        reason for invalid, reason in [
            (not mode.self_collision, "ground-only-preview"),
            (mode.anchor, "anchored-chassis"),
            (mode.motor_model == "ideal-servo", "ideal-motor-preview"),
            (evidence.interference, "self-interference"),
            (not evidence.full_motor_cycle, "incomplete-motor-cycle"),
            (evidence.fallen, "excessive-tilt"),
            (not evidence.closure_ok, "joint-closure-error"),
            (evidence.directed_forward_meters <= 0, "nonpositive-forward-motion"),
            (evidence.forbidden_ground, "forbidden-ground-contact"),
            (evidence.rigid_towing, "rigid-wagon-hitch"),
            (evidence.logical_feet is None, "unknown-logical-foot-count"),
            (evidence.logical_feet is not None and (type(evidence.logical_feet) is not int
                                                  or not MIN_WALKER_FEET <= evidence.logical_feet <= MAX_FEET),
             "logical-foot-count-out-of-range"),
        ] if invalid
    ]
    if evidence.gait is not None:
        if evidence.gait.complete_cycles < evidence.gait.required_cycles:
            reasons.append("incomplete-gait-cycles")
        if not evidence.gait.repeatable_forward_motion:
            reasons.append("nonrepeatable-forward-motion")
    return QualificationDecision(tuple(reasons))


def ranking_rejections(options: EvaluationMode, *, full_cycle: bool, interference: bool,
                       fallen: bool, closure_ok: bool, distance: float, logical_feet: int | None,
                       forbidden_ground: bool = False, rigid_towing: bool = False) -> list[str]:
    evidence = QualificationEvidence(
        full_motor_cycle=full_cycle, interference=interference, fallen=fallen, closure_ok=closure_ok,
        directed_forward_meters=distance, logical_feet=logical_feet,
        forbidden_ground=forbidden_ground, rigid_towing=rigid_towing)
    return list(qualify(options, evidence).rejection_reasons)
