# Validation status and known gaps

The initial source publication is not a claim that every regression or retained
seed passes. No powered trials were authorized for repository preparation.

## Verified

- The F# CLI builds without warnings or errors.
- The current Python non-integration covering run passes **1,342 tests**, with
  one optional-library skip and 35 deselections: 31 integration cases and the
  four named baseline failures below.
- The offline proof adapter compiles against the current types, and the symbolic
  Trudge construction example passes without running a dynamic trial.
- An earlier complete F# run passed **231 tests**. Current typing validation
  covers **271 passing tests outside `WalkerEvolutionTests`**; the three
  reproduced baseline SVG failures and unverified remainder are detailed below.
- The earlier focused Python seed, carry-forward, repair, native discovery, screening,
  parallel accounting, upgrade and Workbench suite passes:
  **210 passed, 6 skipped**.
- The reused-founder fairness regression passes with the current mock constructor
  and immutable construction bindings.
- All **eight portable sources** export with the current compiler and satisfy
  the existing multi-batch native seed-pool contract.
- Project-generated models and seeds contain no bundled LDraw part meshes.

### Archive ownership and filesystem recovery

The archive/publication regressions cover crashes after the first filesystem move,
database completion failure after publication, and interruption between database
commit and journal acknowledgement. Reopening/recovering retains the same trial
slot, finishes log publication and does not create another measurement or retry.
Retry rotation preserves archived evidence and rejects stale generation claims.
Conflicting destinations and changed unmoved evidence remain explicit errors;
repeated malformed results retain every partial document.

Atomic JSON checks verify that serialization/replacement failures preserve the
previous complete document and leave no temporary files. Integer compatibility
checks reject boolean/fractional/text identifiers without changing reservations.
An isolated interpreter verifies that initializing a writable archive, including
attempt tables, does not load simulation, campaign or presentation modules.
These checks do not claim a distributed transaction or universal power-loss
durability for external filesystem producers.

## Known baseline failures

Four pre-existing Python cases remain unresolved and are excluded by name from
the final covering regression run:

- The two `none` cases of
  `test_optional_parser_cache_proof_is_exact_and_preserves_snapshot_verification`
  in `tests/python/test_observations.py`: the compatibility proof returns false
  where those fixtures expect true. Do not loosen observation compatibility to
  force reuse without investigating the source-equivalence obligation.
- `test_guide_publishes_all_illustrated_rules_local_media_and_honest_limits`
  in `tests/python/test_builder_grammar.py`: the unrelated discovery source anchor
  `def backwards_only` is stale. Anchors into F# files changed by this batch were
  updated and checked.
- `test_whole_walker_loop_replays_and_reconstructs_without_stepping` in
  `tests/python/test_whole_walker_loop.py`: the offline F# witness subprocess
  exits with `No bounded whole-walker loop witness: []`, the same previously
  reproduced baseline cause. This is not a completed physical regression.

The full JavaScript suite reports **36 passed, 5 failed**. The unresolved cases are
the top-view alignment, coincident-foot depth separation, projection/playback
state, visibility recovery and solved-3D-coordinate cases in
`tests/javascript/motion-diagrams.test.cjs`. These expectations need separate
investigation; they are not suppressed or relabeled as passing tests.

The shared atomic JSON writer is explicitly registered by scientific
source-closure revision 2. Current protocols opt into that revision; original
manifests and the pinned original v1 signature remain unchanged. Tests cover
writer fingerprint changes/omissions, undeclared imports inside the writer,
historical source-closure verification and fresh frozen-process execution.

## Production geometry and identity typing boundaries

The compiled `Motion` endpoint equations and port evaluation use measured LDraw
points/displacements and body-local → instance-local transforms. Its compiled
body/site/solver-offset maps use opaque `BodyId`/`SiteId` keys. The numerical
Newton solver deliberately converts measured residual coordinates into its
mixed translation/angular scalar arrays; its arithmetic and iteration order
are unchanged.

Compiled `SpatialMotion` retains its nominal instance/template/body/output maps.
Both compiled motion paths now declare local points and transforms using fresh
opaque `RuntimeFrame` tokens. `OwnedTransform.compose` and `transformPoint`
reject unequal intermediate/point owners, including different bodies or
repeated template instances with identical geometry. Spatial compilation
allocates separate tokens for every instance and body; these tokens are private
compiled state, not serialized evidence or new DTO fields. Phantom categories
alone are not claimed to distinguish individual frames.

`Motion.solve`, `Motion.position` (and hence `footPositions`), and
`SpatialMotion.solve` also enforce the producing compiled graph's ownership of
previous/output frames. Ownership is reference-bound in a weak table, not a
persisted flag, public record field, structural-equality assertion, or guess from
matching body names. A record copy or JSON round trip intentionally loses that
capability. `Motion.revalidatePrevious` is the explicit import adapter: it checks
finite coordinates, exact body coverage, fixed grounded poses, all current
constraint residuals and Jacobian rank, then recomputes the stored residual.
`SpatialMotion.revalidatePrevious` additionally checks every local mechanism,
hierarchy-relative input and regenerated world pose/foot projection. A frame
from an independently compiled identical program is rejected by ordinary solve;
explicit geometric readmission can admit it without claiming historical
provenance. No persisted frame JSON fields change.

Production migrations also cover:

- `Motion.addDyad`/`addParallelogram` proposal geometry and `Kinematics` segment
  intersection, proximity and foot-path extents, with measured lengths and
  frame-aware dimensionless `Direction3` values.
- `WalkerLayout` battery, receiver and motor candidate coordinates, socket
  matching, reach/ranking predicates and relocation. Rotation columns remain
  dimensionless; raw placement/change records are explicit output adapters.
- Component balance relocation, center-of-mass accumulation, normalized
  balance/inertia scores, and scaffold mass-moment updates.
- Clearance nearest-segment/box calculations with measured lengths (including
  squared/fourth-power tolerances), part/body/instance transforms, rod reduction,
  joint trimming, broad-phase bounds, initial/swept envelopes and ground
  intrusion. Production calls the measured kernels directly, not the raw
  compatibility wrappers. `Bounds3` persists through packaging obstacle/risk
  lookups; cache keys explicitly project the previous raw bounds representation.
- `WalkerMotionSpace.Box`/`Obstacle` use measured centers/half-extents/bounds and
  frame-aware directions. Stock-box construction, separating-axis tests,
  prescribed placement, sole/stance height and support-center accumulation,
  conservative attitude projection and ground-clearance checks retain units.
  Its joint-part/body and ground-plan physical-part lookups are nominal.
- Realization body-depth/body-choice maps and concrete part lookups with nominal
  IDs; construction proof goal/part-producer maps, conflict/advisory binding
  lookups, finite-conflict reduction, solver goal/socket/domain lookups, and
  reconstruction part/producer/connectivity maps with nominal IDs.

`PartId` identifies a physical part instance, not a catalog filename;
`ChoiceId`, `GoalId`, and `SocketId` are distinct identity kinds. Explicit DTO
projections retain the existing strings before JSON serialization and evidence
hashing. No construction schema, evidence role, or policy version is changed.

Final covering validation: **271 F# tests passed** (every test outside
`WalkerEvolutionTests`), with a clean CLI build and clean patch-whitespace
check. Compiler-negative cases reject wrong measures, frames, point/vector/
direction/bounds usage, reversed composition, part/choice/socket/body/site
confusion, and reversed goal/choice lookup. Behavioral cases exercise runtime
owner mismatch, previous-frame graph mismatch/readmission/tampering, degenerate
clearance kernels, exact rotated balance arithmetic, nested spatial arithmetic,
strict JSON round trips, ground/SAT reservation and concrete construction replay.

The full-suite attempt reached three SVG snapshot mismatches in
`WalkerEvolutionTests` before being stopped during its longer evolution work:
`native motion mutation is an inspectable gallery snapshot`,
`catalog dyad insertion and removal change connectivity and reattach the foot`,
and `whole Walker1 seed is an inspectable gallery snapshot`. All three were
then reproduced against an isolated, untouched **c283051** checkout: the saved
SVG expects a circle where the renderer now emits a polyline. They are baseline
snapshot failures, not relabeled passing tests; the rest of the full evolution
suite is not claimed verified by this run.

The builder guide's frame source anchor now names
`resolve proof byGoal[GoalId.ofString "frame"]`. Its ten anchors into changed F#
files were checked successfully; the unrelated pre-existing discovery anchor
was intentionally left untouched.

### Exact remaining F# obligations

These are **interchange declarations**, not claims of checked calculation:

- `Domain.fs`: `Vec3`, `Rotation`, `PartInstance`, `Joint`, `Foot` and `Assembly`;
  `Motion.fs`: public pose/site/body/port/program/frame records;
  `SpatialMotion.fs`: public program/pose/body/frame records;
  `WalkerDesign.fs`: `WalkerPlacement` and genome records;
  `WalkerPackaging.fs`: public request/target/balance records;
  `WalkerMotionSpace.fs`: `Envelope`, `MotionGroundPhase`, `WalkerGroundPlan`;
  `ConstructionSearch.fs`/`ConstructionConstraints.fs`: public checkpoint,
  proof/bond/domain/joint-problem records. Their existing raw JSON and string
  shapes remain deliberate. Imported positions, dimensions and axes still
  require truthful LDraw declarations.
- Raw `Motion.transform`, `SpatialMotion.compose`/`transform`, public clearance
  segment wrappers, catalog dimensions/bounds and seed placement literals are
  explicit compatibility/data ingress. Strings exported for hashes, diagnostics,
  SMT symbols, change paths and JSON remain raw. This does **not** make arbitrary
  downstream string maps or geometric calculations unavoidable.
- Mixed Newton coordinates/Jacobian/linear-solver arrays in `Motion.fs` are an
  explicit numerical boundary, not a promise of homogeneous units.

These are **genuinely unmigrated checked production/proposal paths** (all paths
below are under `src/LegoWalkers.Core/`, not archive migration):

- `Realization.fs`: `groundDepth`, `candidatesForBody`, `validateFrame`,
  `upright`, placement portions of `compile`, and `corners`/
  `screenAssemblyGeometry` still calculate with raw positions/lengths.
- `WalkerRealization.fs`: physical shaft/mesh/socket/contact geometry inside
  `compile` remains raw; its hinge map is still keyed by strings.
- `WalkerStructural.fs`: `sockets`/`engagedPorts` alignment, projection and shaft
  interval checks; `footEdits`, `gearingEdits`, `branchEditsBase` and `extendDrive`
  mutation geometry are not measured/frame-owned.
- `WalkerConstruction.fs`: `span`/`midpoint`, `socketEnvelope`,
  `axleWallPoints`/`socketWallCovered`, `beamFits`, `fitBeams` socket signatures,
  `initialGroundRepairs` and `clearanceRisk`. Initial floor/intrusion quantities
  now remain measured through their ranking and improvement threshold.
- `WalkerPackaging.fs`: bearing-plane/span calculations, `ports`/`mountPorts`,
  `beam`, `pinAlong`, `motorMountOptions`, `contactCapacityDeficit`,
  `twoBeamSupportRoutes`/`routesWithCount`, `validateDrive`,
  `motorSupportPlane`/`motorOutputAllows`, and support/axle geometry within
  `build` remain raw. `WalkerScaffold.fs`: `sockets` and candidate routing in
  `candidateOptionsProgressObserved` likewise remain raw; balance is migrated.
- `WalkerConstructionTheory.fs`: plane/offset generation in
  `driveOptionsAtPlanes`, `targetOptions`, `motorDriveCandidates`,
  `motorLayoutOptionsProgressObserved` and
  `motionTargetCandidatesProgressObserved` remains partly raw. Balance and
  inertia, overlap ranking, replay placement/producer maps and rigid-path
  reachability are migrated.
- `WalkerConnectionGrammar.fs`: `pinVariants`/`derive`;
  `WalkerFootPlates.fs`: `addSelected`/`brickUnderPlate`/`prepareWithLayers`;
  `WalkerInnerFeet.fs`: `addSelected`/`ensure`;
  `WalkerLevelFeet.fs`: socket/support geometry, `graft` and
  `attemptsWithLimit` remain raw mutation/physical-fit kernels.
- Not every legacy body/part/hinge/foot/catalog/rule/family map or graph traversal
  is nominal: examples include the `WalkerFootPlates.brickUnderPlate`
  `Map<string,WalkerPlacement>`, realization hinge maps, constructor routing
  caches and DTO-list-based lookups. Individual part/frame ownership is not
  runtime-checked throughout these remaining routing/mutation kernels.

There is no identified SDK or representation blocker to continuing those
source migrations; they are remaining engineering scope, not excused DTOs.
Rewriting them all would expand this bounded change into the separate physical
part-routing and mutation kernels. Python protocol/archive identities remain
parent scope. This is not a claim that milestone 4 is complete.

## Saved-media ownership boundary

Static birth pages use the pipeline's lifecycle and reported-activity projection.
Workbench editing/contribution state remains separate from its persisted assembly
preview activity; a failed refresh does not reject a candidate or hide a retained
image. Queue discovery cannot clear an existing failure or complete a retry just
because an older picture exists.

New stills record exact manifest/model hashes in `assembly-render/preview-info.json`.
Animations are saved per trial in `designs/<design>/renders/<trial>/`, with
`render-info.json` binding those candidate files and the saved pose/result files.
The renderer requires recorded poses, rejects changed inputs and never replays
physics. A different trial cannot satisfy its cache from a design-level video.
Legacy media stays viewable but explicitly lacks a verified source binding;
neither a matching file binding nor a rendered picture grants construction-proof,
admission or qualification authority. Publication is not a crash-safe filesystem
transaction.

Focused regressions in `test_pipeline.py`, `test_rendering.py` and
`test_workbench.py` cover retained media, changed inputs, exact-trial caching and
unchanged experiment accounting. The pipeline construction/board and workbench
selection JavaScript tests cover the corresponding labels and usable controls.
These checks do not activate a frozen runtime or authorize campaign trials.

## Construction limits, separate from test results

- The longer four-bar source lowers through the current ground-aware constructor,
  but independent admission rejects a split crank/shaft rigid-body partition.
  Lowering success is not a simulator-ready model.
- Gallop's current centered-placement construction exceeded its 600-second
  per-attempt limit. Partial output is preserved and the failure is explicit;
  old hardware is not substituted.
- The balanced Trudge source's original plate stack did not meet the v0078
  8 LDU margin applied to every non-contact part. A complete-gait audit of the
  saved attempt-001 request finds a minimum of about 6.90 LDU beneath each ankle
  brick: the lower plates are correctly registered as contacts, but rocking
  projects their 8 LDU spacing to a smaller vertical gap. Adding a second layer
  transfers that violation to the upper plates rather than fixing it. Development
  ground plans now recognize the validated stock foot stack explicitly: upper
  stack parts must not penetrate ground, while other hardware retains the 8 LDU
  margin. With those rules and joint support planning, the saved ground-constrained
  request produced a complete construction witness in 219 states, about 64 seconds,
  with no rejected candidates. Its exact proof replay and whole-assembly ground
  audit also passed. No new physics trials were run. Frozen runtimes retain their
  original rules until explicitly upgraded; a newly built descendant must still
  qualify independently.

Those limitations are why the population is described as recommended **motion
starting points**, not universally qualified current assemblies.
