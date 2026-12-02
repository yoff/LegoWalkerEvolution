# Architecture and design decisions

## 1. Keep generation functional; make interchange explicit

F# owns discrete generation, constraint solving, part selection and serialization.
The motion language describes rigid bodies with local attachment sites, passive
hinges, one independent rotational input, signed transmission constraints and
designated foot outputs. Shared leg templates separate a leg's shape from its
mounting arrangement and phase.

`Motion.fs` and `WalkerDesign.fs` define different objects on purpose: an
abstract mechanism is not a physical LEGO assembly. A realization genome
records actual stock parts, placements, pivots, gears, mounts, feet and control.
This keeps kinematic exploration independent of any single leg topology while
retaining an inspectable physical construction.

The CLI emits a versioned program, realization, LDraw model and manifest. LDraw
library support is delegated to the simulator boundary rather than replacing
the F# generator with a mesh-processing language.

## 2. Carry motion, not obsolete hardware or fitness

`motion_carry.py` is the ordinary campaign boundary for imported parents,
contributions and generated offspring. It invokes the current F# `build-walker`
path, preserves the reference body's sampled motion and unit input clock, and
checks electrical speed/polarity, torque limit and payload mode.

The constructor retains useful moving stock and a scaffold; it is not unrestricted
fabrication from equations alone. It reconstructs transmission, payload mounting
and support obligations using bounded catalog-based alternatives. Ground and
motion-space reservations filter routes before exact admission.

`WalkerAxialStack` opens a `joint-axial-stack` production between motor-layout
selection and chassis planning. It jointly searches transverse layer offsets
for passive leg bodies (including feet) and their retained crank stock. Explicit
leg-family roles share signed offsets across their instances; unbound legs keep
independent domains. Ground interfaces, planar poses, linkage lengths, gearing
ratios, timing and controls remain fixed. Stance width may change: contact-depth
metadata follows the moved stock, support-width estimates are refreshed, and
ground/clearance/admission checks are rerun rather than inheriting old approvals.

The bounded layer domain is inherited or +/-20/40 LDU. Partial assignments must
separate intended socket walls and fit a real smooth pin's full span. Completed
layouts reuse the connection grammar's catalog pin/refacing/coverage productions,
with bounded backtracking against occupied shafts and full original socket-wall
coverage. Whole rigid bodies move together; rigid mounts are not detached to
manufacture a layer choice. Cranks can slide on their driven axes, but their final
axles must still cover every retained load. Foot stacks retain their construction
and shift as units.

Stack plans also try common gear planes at the foot-depth midpoint and +/-20 LDU,
plus inherited planes, and seat collars against gear or proposed bearing walls.
These collar recipes consequently change the derived bearing planes; this is
not arbitrary bearing-topology synthesis. Static stock-span/overlap scores rank
plans only. They are not swept-clearance certificates. The layer search permits
2,048 states and 24 completed layouts, with first-layer quotas to prevent one
crank layer from consuming the domain; each connector refinement permits 128
states and four variants per pivot. Twelve outer alternatives prioritize the exact
inherited request and retain representatives of distinct crank layers. Keeping the
inherited stack first preserves existing construction paths within the unchanged
outer search budget; the span/overlap score orders alternatives, not admission.
Quotas, empty
bounded domains and compiler rejections do not establish physical impossibility.
Each chosen stack gets its own fresh gait reservation, chassis planning and
downstream drive/support search. The carry-forward balance adapter captures
measured moving-link and pivot masses as well as frame/collar masses; these
construction-time estimates remain advisory, with final assembly mass and
stability admission independently authoritative.

`WalkerChassis` now owns a bounded plan/refine stage alongside relocation. A
plan requires a shared horizontal backbone and a support for every independent
fixed walking-interface component. It replaces inherited rails with catalog
stock, rather than translating their topology. Fixed pivot placements and moving
bodies stay unchanged. Interface extraction, free-socket discovery and complete
connector-wall checks are shared with the legacy scaffold path; passive hinge
pins do not establish structural connectivity between fixed components.

The initial family uses straight or diagonal stock supports, alternating-depth
lap-spliced members and bounded axial stair-step supports for distant interface
layers, with two real pins at each splice. Full stock lengths,
overhangs, connector capacities, occupied shafts, inter-support collisions and
the unchanged conservative gait/ground reservations constrain refinement.
Support domains also reuse the packaging owner's bounded two-to-five-beam
bent-route productions. Each retained socket can depart on either axial side,
20 or 40 LDU away; socket, departure plane, bend orientation and stock route are
selected together, rather than choosing an outward plane from mean foot depth.
Departure pins are checked before route enumeration. Individual partial stock
must clear the fixed frame, occupied connectors and the unchanged gait/ground
reservation; completed routes must additionally pass full connector-wall,
capacity and self-overlap checks. Selected drive axles also reserve their shaft
lines against support connectors, even though final drive stock is refined
downstream; their provisional stock envelopes do not freeze final axle lengths.
The eight-choice support domain interleaves
chain and bent families, reserving up to four slots for each when both are
available, so neither family can fill the bound before the other is considered.
Bent pools are traversed round-robin across bounded socket/plane/orientation
choices using the existing packaging search limits; previous support assignments
do not filter these cached domains.
`ConstructionSearch` selects support alternatives jointly and backtracks with
request/plan-scoped predicates when individually legal choices conflict. Empty
bounded domains are recorded as finite-domain failures, not global impossibility.

The bounds are eight row/depth plans, 128 states and 32 frontier entries per plan,
eight support routes per interface, four stock segments per member and two
planned frame candidates. Socket and anchor enumeration is also bounded.
Successful planned candidates rank ahead of legacy relocations before the shared
12-frame bound; the original source retains its reserved slot. Public refinement
results retain the plan, search state and candidate proof for inspection.

This is a fixed-walking-support/shared-spine planning slice, not unrestricted
chassis synthesis. Retained walking-interface stock is not itself redesigned.
Unrelated source mounting stock is retained for downstream checking, not silently
deleted to manufacture a valid frame. Motor, drive-bearing and payload mounting remain downstream
construction obligations. A complete friction-pin path is checked, but is not
a strength or rigidity certificate: candidate proofs explicitly leave independent
admission open. Exact complete-assembly reconstruction, rigidity/partition checks,
static admission and subsequent dynamic qualification are unchanged.

Scaffold relocation discovers every independent retained grounded pivot component,
including interfaces without an inherited backbone mount. Each component needs
a free round socket and a checked stock connection to the relocated backbone;
failure to route one component rejects that alternative. Exact pivot placements
and the inherited scaffold alternative are preserved. In addition to the local
offsets, a bounded upward relocation is derived from the complete swept envelope,
with clearance rounded outward onto the Technic grid.

The builder also enumerates axial collar seats at actual coaxial frame socket
walls, retaining the original stack and staying on the original side of each
gear. These are construction alternatives, not engagement certificates: stock
axles must still cover every retained load and bearing wall, and all later
connectivity and admission gates remain mandatory. Collar reservation envelopes
bound the circular rim independently of shaft phase; they do not rotate an
imaginary square with the shaft.

Packaging computes every driven shaft's required axial interval before selecting
motor mounts or axle stock. One shared measured requirement owns gear walls,
proposed bearing walls, retained coaxial load walls and root motor sockets; actual
stock refinement reuses that interval. If no catalog axle spans it, the diagnostic
names the contributing wall depths and learns a predicate scoped only to
motor-layout, axial-stack, frame, walking, target and drive choices. Earlier axle selections
and motor-mount alternatives cannot repair that fixed interval. This is early
feasibility pruning, not a new bearing topology or an engagement certificate;
stock centering, motor-channel checks, clearance and independent admission remain
mandatory.

Construction theory v45 resolves motor layout, axial stack, walking-stock repairs
and collar seats, hardware targets and final drive geometry before frame routing. Hardware planning
uses the immutable walking interfaces rather than the replaceable old backbone.
The chassis reservation includes the selected gears. Each driven shaft must first
have a motion-clear real stock axle covering its complete measured wall interval.
The planner does not reserve a provisional longest axle: every partial and complete
frame must leave at least one common stock option per shaft across its selected
members. Fully covered coaxial sockets may be legitimate bearing contacts; these
planning allowances do not certify bearing attachment or final connectivity.
Actual axle selection reuses the same stock-placement enumerator and rechecks all
shafts during physical replay, before motor mounts or earlier axle choices.

The standalone chassis APIs still expose walking-only geometric planning.
`WalkerScaffold.driveCandidateOptionsProgressObserved` is the coordinated path
used by construction. The unchanged inherited source remains an explicit legacy
candidate; it is not labeled drive-clear and still faces every downstream gate.
Chassis plan scopes include their reservation, so walking-only and drive-aware
refinements cannot exchange checked search evidence. The walking production owns retained moving stock and
the drive production owns gears; the subsequent frame production introduces support
and joint-preservation obligations for its actual selected source. Neither final
drive planes nor retained moving stock can change after chassis routing.

Axial-stack and drive ordering rank unsupported axle spans and initial axle
overlaps before inherited/legacy choices. Inheritance still precedes span
minimization: compactness alone must not starve existing complete constructions.
These scores reuse bounded static geometry advice; sampled motion-clear stock
domains remain authoritative. The existing domain and outer search caps are unchanged.

Chassis v4 can also change the orientation of retained support components, not
just their free support routes. If inherited interface stock fails clearance, it
tries quarter-turn swivels about an occupied socket, checks at most 128 partial
interface states and retains at most eight joint arrangements. Incompatible
partial arrangements are pruned before extending them. Every previously engaged retained socket must
remain at its original position, coaxial with its unchanged pin and fully covered
by real stock walls. Free sockets move with the component; moving links,
connection placements and feet do not. Combined arrangements must preserve the
selected drive's common axle options before backbone/support routing begins.
Existing per-arrangement routing and refinement caps remain unchanged. This
widens the chassis grammar without treating an anchored bracket as immovable or
certifying a complete walker from a connected frame alone.

Empty pre-frame axle domains learn only motor-layout, axial-stack, walking, targets
and drive bindings. During physical replay, frame bindings are added
when that choice determines the measured stock. Earlier axle selections and
motor mounts are not causes of an empty later-shaft domain.

Retained frame/walking interfaces are checked before motor mounts, axle selection
or support routes. A checked sampled stock-envelope overlap learns a local
predicate scoped to the selected layout, stack, targets, drive, frame and walking producers.
The diagnostic retains structured part/obstacle/phase witnesses and the reservation
version. It is not a mesh collision proof, a continuous-motion proof, or a claim
that a finite routing domain is globally impossible.

Paired brick soles and one/two layers of lower plates are prepared for supported
ankles. Non-brick foot forms are retained with explicit warnings. The ground
contract samples actual sole corners over the prescribed gait, treats only
declared lower sole contacts as feet, and checks other hardware against the
requested margin. Default roll/pitch allowances are zero: the default is a nominal
upright construction requirement, not a guarantee about tilted dynamic poses.

Placement search filters scaffold and pairwise target conflicts before truncating
the candidate set. First-order CoM centering uses estimated component masses and
fixed leg mounts; it does not guarantee an exact final CoM, lower CoM or an optimal
moment of inertia. Explicit layout mutations and repair preferences are preserved.
Measured collar masses participate in source-relocation CoM corrections as well
as grounded scaffold masses.

Constructor reports retain the exact `requestId` and add a theory-scoped
`effectiveRequestId` that ignores only display text in foot-gate diagnostics.
Gate identities/outcomes, physical stock, targets, ground requirements and oracle
scope remain significant. Carry-forward deduplicates effective identities while
retaining exact identities and warnings as provenance; legacy exact-ID reports
remain supported.

A failed or timed-out construction never licenses simulation of the old assembly.
Failures and partial output remain visible. Exact-screening repair limits continue
to apply. Explicit immutable targeted/requalification comparisons are separate
experiments, not ordinary legacy fallbacks.

## 3. Independent admission before expensive dynamics

There are deliberately several authorities:

1. **Motion gates** check graph structure, sampled closure and input behavior.
2. **Realization gates** check catalog placements and connector obligations.
3. **Reservation checks** cheaply constrain possible hardware routes.
4. **Simulator reconstruction** independently detects rigid groups, joints and
   transmissions from the exported parts.
5. **Exact static admission** checks initial loading and prescribed motion poses.
6. **Dynamic qualification** measures driven behavior with the declared protocol.

A construction proof or pretty foot trajectory is not walking fitness. Rebuilt
hardware can still fail rigid-body partitioning or collision admission. Prescribed
sampling is not continuous proof.

The adapter records part-local mass preparation, actual payload compounds and
estimated whole-layout inertia. Payload tensors are propagated into both
screening and evaluation diagnostics. Non-payload rigid-group inertia diagnostics
are approximate. LDraw uses Y downward; simulator coordinates map
`[x,y,z] -> [x,-z,-y]` at 0.0004 metres per LDU.

## 4. Make experiments reproducible and budgets explicit

Archive identities distinguish motion, physical assembly and controller/genotype.
Native input files and construction receipts are fingerprinted. A same-genotype
rebuild gets a separate immutable construction binding rather than overwriting
the original birth's source files. A changed genotype creates physical lineage
without inheriting incompatible fitness.

Protocols freeze relevant F#/Python sources, generator binaries, simulator revision,
parts dependencies, payload data and evaluation settings. Campaign updates create
new versions; old outcomes are not rewritten to pretend they used new rules.
Observation reuse requires compatibility.

Preparation is an explicitly requested background operation, separate from
episode authorization. It freezes runtime/settings and copies fingerprinted source
inputs, without exporting or constructing walkers. Only progress and atomic version
activation use the campaign control mutex. Resume requires preparation verified
against the current source stamp and never initiates runtime migration.
After Resume, episode workers perform expensive imports, construction and admission
with per-input progress in the existing pipeline. Construction rejection or timeout
is an individual recorded outcome, not a failed version migration. Historical
assemblies remain source advice; they cannot bypass current construction receipts
or admission. Partial attempts remain archived without automatic retries.

Contribution admission uses isolated processes in the same bounded pool as native
screening, not a serial startup barrier. The scheduler alternates available
contribution and ordinary candidate work, accepts finished admissions immediately,
and alone mutates archive and trial accounting. Unscheduled admissions wait for
another authorized episode once the trial allowance or cheap gate limit is reached;
already-running admissions finish without reserving trials. Interrupted admissions
retain their diagnostics and partial files rather than automatically rebuilding.
Ordinary import, mass estimation and construction use the same isolated worker
boundary. Children return saved construction receipts; the scheduler validates and
binds them before reserving exact screening checks. New mutation proposals wait for
an idle pipeline rather than blocking the coordinator while workers have results.

The SQLite archive records proposals, births, exact checks, cheap simulation
attempts and full trials separately. A short unsafe prefix can reject a candidate
without using a full-trial slot. Once a full trial is reserved, interruption is
still allocated work; recovery cannot turn it into free allowance. Resume retries
an interrupted simulation without a saved result in the same reservation, under
the same protocol, while retaining previous partial output and restart provenance.

Before any ordinary trial reservation, a guard requires a current, immutable
construction receipt and matching genotype. Parallel screening and simulation use
the constructed batch, not a stale canonical candidate with the same DNA.

## 5. Separate local exploration from portable source

The local dashboard owns the campaign registry, ancestry graph, diverse retained
parents and human Workbench contributions. Explicit episode authorization controls
simulation; opening the dashboard is not permission for unlimited compute.

Version control contains source, tests, reusable diagrams and portable seed JSON.
It excludes campaign databases, local graphs, saved trial frames, caches, downloaded
parts and personal photos. Recommended seeds are inputs with concise provenance,
not an archive of historic fitness or this project's development conversation.

The planar production path, experimental spatial composition and legacy four-bar
producer remain explicitly distinguished. Compatibility code does not imply
equivalent guarantees across those paths.

## 6. Compositional correctness and structural-hardening roadmap

The target argument for an ordinary qualified observation is:

1. Motion screening owns a consistent program, compiled graph and sampled frames.
2. Realization owns the correspondence between that motion, catalog parts and
   the physical/genotype identities.
3. Construction supplies a local witness without discharging independent oracle
   obligations. Search preferences are not physical evidence.
4. Admission independently reconstructs the exported assembly and checks the
   required gates for the bound inputs and protocol.
5. The coordinator reserves authorized budget for that admitted candidate.
6. Observation validation owns the protocol-bound completed measurement before
   persistence; qualification is a separate decision, not a consequence of
   successfully constructing or rendering a model.
7. Presentation projects these facts without manufacturing evidence or changing
   experiment authorization.

Each boundary should expose a small contract, explicit failure outcomes and
opaque validated values. Deserialized DTOs remain untrusted until their owning
validator creates a domain value. Runtime identity equality, numerical checks,
database transactions and independent simulator gates remain necessary; types
do not establish those facts by themselves.

| Boundary owner | Local contract | Not established |
| --- | --- | --- |
| `ConstructionSearch` | Validate checkpoint evidence roles; separate repair advice, finite rejection, scoped pruning and checked external obligations. | Truth of supplied checkpoint evidence or global physical impossibility. |
| `Geometry` / compiled motion | Keep measured geometry, nominal lookup kinds and directional transforms distinct; bind runtime frames and previous solutions to their producing graph. | Truth of raw DTO units or ownership throughout unmigrated physical routing/mutation kernels. |
| `ConstructionConstraints` | Consume scope-matched learned conflicts in finite-domain solving. | Continuous geometry or external admission. |
| `WalkerPackaging` | Only owning build/repair validators construct a read-only construction witness. | Independent reconstruction or walking fitness. |
| `archive.py` / `trial_accounting.py` | Bind reservations, nominal protocol identity, strict legacy identifiers, ownership and legal transitions transactionally. | A linear Python type or atomicity with filesystem publication. |
| `publication.py` / `storage.py` | Journal trial-output moves, retain collision evidence and atomically replace complete JSON documents. | A distributed filesystem/SQLite transaction, hostile-filesystem isolation or universal power-loss durability. |
| `admission.py` | Issue archive-owned admission capabilities bound to independent checks and immutable construction inputs before new ordinary reservations. | Simulator truth, hostile-Python isolation or linear ownership. |
| `completed_observation.py` | Issue archive-owned completed-observation capabilities and bind completion/reuse to checked measurement evidence, identities and current work claims. | Simulator truth, qualification merely from completion or atomic filesystem publication. |
| `preparation.py` | Own legal preparation transitions and process-local source/contract freshness before preparation and activation. | Hot reload, OS-worker liveness or arbitrary external-code attestation. |
| `archive_read.py` / `selection.py` | Project existing connections and decode/rank retained records without importing writable archive or simulation orchestration. | Current physical validity of historical records or writable archive lifecycle ownership. |
| `qualification.py` | Derive one decision from measured evidence and frozen rejection policy. | Truth or provenance of supplied measurements. |
| `scientific_identity.py` | Bind scientific conditions and verify frozen sources plus the declared installed package closure for v2. | Interpreter, external system libraries, arbitrary plugins or a reproducible package archive. |
| `provenance.py` | Validate prepared ancestry and distinguish registered carry-forward from explicit portable founders. | Source-file integrity, physical admission or measured fitness. |
| `pipeline.py` / dashboard | Project lifecycle, activities and geometry provenance without altering accounting. | Admission or qualification from a render. |
| `media_artifacts.py` / rendering | Bind generated media to its actual candidate and, for animations, trial inputs/results; retain explicitly unverified legacy media. | Qualification, experiment completion or physical acceptance from available pixels. |

### First milestone: protected motion/realization and motor-layout ranking

`ScreenedMotion`, `RealizedMotion` and `RealizedWalker` have private record
representations and public read-only properties. Only their owning implementation
file can construct or copy-update them. Editing a raw program or genome requires
screening or compilation again; callers cannot replace the graph, frames,
assembly or identity inside an already validated value. Public JSON property
names remain unchanged. These values attest only to their constructor's checks,
not independent admission or real-world buildability.

`RankedCandidates.create` merges all supplied candidate sources, removes exact
duplicates and ranks the combined collection. Its private representation prevents
ordinary list appends after finalization. Motor-layout enumeration returns this
domain to proof-production generation, which assigns costs in its ranked order.
The list-returning `motorLayoutOptions` helper remains for inspection and existing
callers, but the live production path does not consume that erased representation.
Ranking is a soft policy, not pruning or evidence that the physical search space
has been exhaustively enumerated.

Placement selection now also uses an opaque `BoundedCandidates` domain. Bounding
accepts only a finalized ranking, validates explicitly reserved alternatives,
fills remaining capacity from the best other choices and preserves global rank.
It records the selection limit, available enumerated count, reserved count and
omitted count. Reservations cannot silently exceed the limit or refer to missing
candidates. Identity-based merging retains the first occurrence before ranking,
preserving existing duplicate semantics.

Motor offsets retain the nominal placement within nine choices. Per-component
limits remain nine motor and twelve other placements; complete assignments retain
one representative per surviving motor placement within the existing limit of 32.
The live target-production path keeps the bounded domain until it assigns costs
in ranked order; list-returning helpers remain compatible. These counts describe
the enumerated local domain after existing filters and upstream bounds, not all
possible physical layouts. An omitted or empty bounded pool is not an independent
proof of physical impossibility.

### Completed milestone: ranked scaffold, drive and support production domains

Scaffold alternatives retain a bounded domain, including the reserved inherited
frame, until proof-production costs are assigned. Drive routes remain ranked in
the production cache. Motion-support routes and their merged two-sided pools
remain bounded; connector alternatives, clearance filtering and support ranking
retain a ranked domain through the physical replay callback. That callback no
longer accepts a plain list of choices. Joint-planner DTOs and inspection/list
helpers remain explicit interchange boundaries, not production ranking owners.

The shared owner also records whether its source enumeration was completed.
Expensive route and scaffold generators retain their existing lazy prefix and
work budgets; stopping at the prefix limit leaves completion unknown, without
evaluating an extra lookahead candidate. Merging, filtering, expansion and
rebinding a truncated pool cannot silently promote it to a complete enumeration.
Available/omitted counts describe the observed local pool, not unseen geometry.
Completing an enumeration still establishes only the generator's budgeted local
domain, not exhaustive physical impossibility.

Completion checks cover prefix laziness, propagation of incomplete domains,
reserved scaffolds, regeneration of blocked support pools and compiler rejection
of forged ranked values. Pre/post-refactor comparisons preserved route ordering,
scaffold output, construction checkpoint and resulting genotype identities.

### Second milestone: explicit forward frame and qualification kernel

New evaluations retain signed world-space measurements and select one fixed
`ForwardConvention` for the whole run, independently of motor polarity. Every
complete cycle is tested in that same frame; neither per-cycle absolute values
nor a rotating heading can turn mixed-direction motion into repeatable progress.
The convention and pointing adjustment are recorded, not silently applied to
historical observations.

`qualification.py` owns ordinary rejection policy, including the gait gates.
It depends only on the standard library and the interchange foot-count bounds,
not simulator, archive, orchestration or presentation modules. Simulation supplies
immutable `QualificationEvidence` and optional `GaitEvidence`. The kernel returns
a `QualificationDecision` whose eligibility is derived from its rejection reasons,
so those two outputs cannot be updated independently inside the decision.
The old `ranking_rejections` interface delegates to this authority.

These are typed immutable facts, not opaque proofs: callers still owe truthful
measurements, valid numerical inputs and correct provenance. The serialized
archive remains a DTO boundary with defensive readers. Frozen protocols name and
fingerprint the qualification policy; observation reuse requires that fingerprint
and still rejects changes to physics or qualification conditions. Legacy
protocols retain their original compatibility rules.

### Typed construction knowledge and owned witnesses

Checkpoint records remain editable interchange data. `ConstructionSearch.knowledge`
validates their scope, evidence references, originating node, binding shape and
explicit authority before exposing separate repair hints, opaque
`ConstructionFiniteRejection` values and opaque `ConstructionScopedConflict`
values. Repair hints and finite rejections cannot be passed as learned conflicts
to the solver.
Search and solver consumption check the owning request/oracle scope. Construction
memoization includes the learned clauses as well as repair advice.

The checkpoint discriminator distinguishes `repair-advice`, `exact-witness`,
`local-predicate` and `finite-domain`. The retained `Exact` compatibility field
must agree with that authority. External rejection records the entire failed
witness; only a separately asserted local predicate can supply a smaller causal
clause. Finite support-pool failure, including finite counterfactual reduction,
retains repair/scheduling information but does not become a global pruning clause.
The finite solver can still prune against its registered domains; its observation
is explicitly finite-domain evidence, not a local physical impossibility proof.

`verifyExternal` requires every remaining external goal and issues opaque
`ConstructionVerifiedObligations`. `acceptChecked` checks the same scope and
complete pending-proof fingerprint before discharging those goals. The legacy
`acceptVerified` API delegates through that owner. The offline proof adapter
checks the hashed oracle report and uses the checked-value path.

This boundary validates provenance shape and use, not the physical truth or causal
sufficiency of supplied checkpoint claims. Theory v38 / obligation-search v13
intentionally require the new checkpoint metadata: ambiguous old claims are not
silently promoted. Historical checkpoints retain their frozen compiler/schema;
there is no automatic conversion or relabeling of their scientific evidence.

`WalkerPackagingConstruction` has a private representation and seven public
read-only properties. Existing build/repair validators alone create or update it;
callers cannot replace its realization by record copy-update or deserialize JSON
directly into a witness. Public serialized property names remain unchanged.
A construction witness still owes independent admission and measured dynamics.
Offline repair reloads a genome through `repairExported`, recompiles it and runs
the same target, geometry and ground checks as owned repair before issuing new
witnesses. Display metadata is derived from the repaired assembly rather than
deserialized into an owned witness; this does not admit or contribute a founder.

Python theory/packaging version expectations have one metadata owner,
`motion_carry.POLICY`; discovery derives its declarations from that owner.
Protocol preparation still compares both expectations against the compiled F#
policy and refuses a stale compiler before freezing runtime. This is a checked
language boundary, not permission to relabel an old binary or historical result.

### Measured balance masses

`WalkerComponentMass.MassKg` and `WalkerBalanceModel.TotalMassKg` use F#'s standard
`float<kg>` measure. Checked F# callers cannot substitute a coordinate, time value
or unmeasured scalar as a mass. Mass sums retain kilograms; normalization produces
dimensionless fractions for placement and inertia ranking. Scaffold adjustments
retain measured mass-weighted coordinate components until normalizing back into
the existing `Vec3` API, preserving the previous arithmetic order.

Measures erase at the JSON/.NET boundary: existing numeric property names and
values remain unchanged, including strict CLI deserialization. Serialized
kilogram labels are still trusted unit declarations, not proof of truthful
measurements. Existing positivity, finite-number and mass-budget checks remain
mandatory; only finite-number inspection explicitly unwraps a measured mass.
The geometry migration below carries these mass-weighted calculations through
measured balance, layout and clearance paths. This still does not establish
complete dimensional analysis or an opaque validated balance-model type.

### Compiled spatial geometry and identities

`Geometry` supplies the `ldu` measure, opaque `Point3<'Space>` and
`Displacement3<'Space>`, and directional `RigidTransform<'From,'To>`.
`BodySpace`, `InstanceSpace` and `WorldSpace` distinguish coordinate categories;
point translation, point difference and transform composition retain those
types. `LDrawGeometry.point/rawPoint` and private spatial-pose adapters are
explicit DTO boundaries.

Compiled spatial composition uses nominal `SpatialInstanceId`, `SpatialBodyId`,
`SpatialTemplateId` and `SpatialFootId` keys for template/instance graph lookup,
ordered carrier mounts, body-pose composition, shaft/carrier lookup and foot
transformation/output. Existing public JSON, raw `Vec3`/`SpatialPose` DTOs and
the `SpatialMotion.compose/transform` compatibility APIs retain their shape,
arithmetic and ordering. These types prevent category errors in migrated F#
paths; they do not prove truthful imported units.

Compiled planar motion now uses measured endpoint/port equations and nominal
body/site/solver-offset maps. Fresh opaque runtime-owner tokens distinguish
individual bodies and repeated spatial template instances, beyond the phantom
coordinate categories. Composition and point transformation reject mismatched
owners. Previous/output frames belong to their producing compiled graph, not
merely a structurally identical program. Record copies and deserialized frames
must pass explicit `Motion.revalidatePrevious` or
`SpatialMotion.revalidatePrevious` checks before ordinary solving can consume
them; no public JSON fields or stored geometry are relabeled as owned evidence.

Measured production kernels also cover dyad/parallelogram and auxiliary
kinematics, component layout/balance, clearance/envelopes/joint trimming and
motion-space SAT/ground calculations. Construction bindings, replay producers
and selected physical-part maps distinguish part, choice, goal and socket IDs.
Mixed Newton arrays are an explicit numerical boundary. Physical routing,
structural/foot mutation and several realization/packaging fit kernels still
contain raw calculations and string lookups. The exact outstanding functions
and intentional DTO boundaries are listed in
[validation.md](validation.md#exact-remaining-f-obligations); these are remaining
engineering obligations, not an assertion that all raw geometry is interchange.

### Pipeline projection: lifecycle, activity and geometry authority

The pipeline owns one typed projection for candidate lifecycle, reported worker
activity and artifact provenance. Legacy `stage` fields remain a display contract;
`lifecycle` retains readiness/admission state when the coordinator is paused.
Construction, screening, cheap-prefix and full simulation activity are distinct
from assembly-preview and animation activity. A media failure cannot change the
candidate's lifecycle or manufacture a qualification verdict. Activity reflects
reported coordinator/job state, not independent proof that an OS process is alive.

Saved candidate previews and parent previews are labeled separately from solver
geometry. Geometry checkpoints carry request and proof-node identities and are
classified as current-proof, retained-proof, counterfactual or explicitly unbound.
The dashboard consumes that classification instead of inferring current authority
from whichever picture happens to be available. Neither a checkpoint nor a render
is admission evidence. The read model never updates experiment accounting.

The same distinctions now reach static gallery/history, workbench preview jobs,
per-trial animation and legacy representative rendering. `media_artifacts.py`
binds current media to exact candidate files and animation pose/result inputs.
Old or changed-input media can remain visible, but is labeled non-authoritative.
An existing image or movie is not permission to clear a failed preview or
complete a retry. Workbench editing/admission state remains independent of media
activity, and static history preserves lifecycle even when showing that activity.

### Completed milestone: explicit preparation lifecycle and coordinator freshness

`preparation.py` owns preparation states, ordered phases, guarded commands and
interruption recovery. Campaign operations use that owner rather than deriving
legal transitions from presentation strings. Existing status DTOs remain a
projection of its state. Invalid transitions and contradictory terminal outcomes
are rejected; restart recovery preserves the partial target and failure reason.

Coordinator freshness is separate from preparation progress and the active
experiment's frozen scientific runtime. The process captures tracked local
implementation bytes and supported scientific contracts at module startup.
Source drift or an unsupported requested contract latches `restart-required`.
Source-read failures are explicit, not treated as unchanged code. Preparation is
blocked before describing or collecting new inputs, and freshness is checked
again before activation. Dashboard controls project the restart requirement and
disable preparation and Resume; new source bytes on disk cannot hot-reload an
already running Python process.

Restart, preparation and episode execution remain separate explicit actions.
Restarting neither prepares a version nor authorizes trials or launches episode
workers. Failure or interruption retains the previous active version, accounting,
ancestry and partial-output provenance. A fresh coordinator still loads valid
older archives without rewriting their scientific identity.

Focused regressions cover illegal transitions, duplicate preparation, stale
v1-only coordinator rejection before new work, implementation drift during
preparation, unreadable sources, interrupted recovery and retained accounting.
Freshness assumes a quiescent startup installation; it is a conservative tracked-
source/contract comparison, not proof of OS liveness, arbitrary external code or
hostile-filesystem safety.

### Completed milestone: declared scientific runtime dependency identity

New registration explicitly emits scientific contract v2. Its physics/scoring
source closure is namespaced, and its installed runtime inventory follows the
declared distribution dependencies, active environment markers and explicitly
requested transitive extras to a fixed point. Metadata, installation provenance,
sources, native binaries and package data are hashed; editable module trees are
included rather than trusting their VCS revision. Unsupported dependency metadata
fails explicitly instead of silently omitting a possible dependency.

Reuse verifies both frozen source snapshots and freshly inventories the current
installed dependency bytes before comparing identities. Missing, altered or
incomplete runtime claims cannot establish compatibility. The local package
artifacts needed by this conservative inventory are part of the frozen manifest,
including non-Python assets. Frozen execution and archive relocation must verify
the same registered evidence, not accidentally resolve the development tree.
Whole-package hashing deliberately over-invalidates: unrelated orchestration or
presentation edits can change v2 identity even though the explicit scientific
source closure remains separate.

Historical population ranking checks retained snapshots and historical protocol
compatibility without claiming that their measurements apply to the installed
runtime. A legitimate dependency update can retain those genotypes while refusing
their old fitness as current evidence. Actual observation reuse still requires
live installed-runtime verification; corrupt frozen snapshots remain errors.

Scientific v1 and legacy signatures keep their original meaning and serialization;
old measurements are never relabeled as v2. Crossing contract versions requires
fresh evidence. This inventories the declared installed closure, not every
possible runtime influence: interpreter/stdlib, externally loaded native/system
libraries, arbitrary plugins and inactive/unrequested extras are excluded.
Installed metadata, import resolution and source-validating bytecode caches remain
trusted; capture requires a quiescent installation. Version constraints are
recorded, not solved. Packages are not archived, and the contract does not promise
reproducibility after an arbitrary reinstall.

### Trial ownership: typed outcomes and transactional transitions

`trial_accounting.py` owns outcome/state validation, generation-token ownership
claims, transaction nesting and SQLite transition/budget constraints. `archive.Archive`
owns reservations and same-slot restarts; the worker pool presents the current
claim when promoting or finishing work. A stale completion cannot modify the
restarted worker's output. Cheap-attempt promotion and linked full-trial completion
are atomic database transitions, including across coordinator connections.
Interrupted retries retain their original reservation and preserve prior output.

Ordinary F# and Python types are not linear ownership proofs: SQLite claims,
constraints and transactions enforce exclusivity. Integer compatibility APIs
reject booleans, fractional values, strings and nonpositive identifiers before
they can alias existing work. Nominal `ProtocolIdentity` values verify canonical
protocol/definition agreement at the writable boundary; persisted IDs remain
ordinary strings and historical read projections retain their original meaning.

### Journaled trial-output publication

`publication.py` records a durable move intent before moving promoted-attempt
output/logs or archiving a same-slot retry. The intent binds trial, birth,
protocol and attempt/retry identity, archive-relative paths and file inventories.
Replaying a partially applied move checks retained content rather than
overwriting an occupied destination. Symbolic links and escaping paths are
rejected. Changed or conflicting evidence stops recovery explicitly.

SQLite completion and retry transitions remain transactional, but the filesystem
is not part of that transaction. An intent is acknowledged only after its owning
database transition commits; an enclosing transaction defers acknowledgement.
Recovery can finish a move interrupted between output and log publication,
reconcile a committed transition whose acknowledgement was interrupted, or
resume the same retry without allocating another slot. Live coordinator/worker
guards and completed-observation validation still apply before recovering work.
Incomplete result JSON and prior retry evidence are retained, never silently
converted into completed measurements or overwritten by a later partial result.

`storage.write_json` serializes before publication and atomically replaces a
flushed complete document; serialization/replacement failures retain the previous
document. File/directory synchronization supports the journal ordering. These
contracts assume normal process/filesystem ownership and quiescent worker output;
they are not a distributed transaction, hostile-filesystem sandbox or a promise
that every external producer survives arbitrary power loss. Media/build staging
outside trial output still owes its producer-specific recovery checks.

New scientific protocols explicitly select source-closure revision 2, which
fingerprints and checks the shared atomic JSON writer as a scientific dependency.
The original v1/v2 manifests and v1 signature serialization remain supported
unchanged; no historical protocol is relabeled. Current coordinators advertise
both source revisions. An old coordinator cannot prepare this new closure and
must be restarted, not given a weaker compatibility check.

### Portable founder imports

The workbench imports catalogued portable sources through the existing
hash-checking materializer. A zero-budget source archive owns the original root;
workbench edits retain that source identity and their actual parent chain.
Repeated imports of the same lowered robot reuse the existing founder identity
while creating separate workspaces.
An import registry distinguishes these explicit new founders from arbitrary
external campaign forks, which still require genuine retained ancestry.

Contributing an imported source records `queued-for-construction` and an explicit
not-run independent-admission outcome, not physical acceptance or measured
fitness. A new source family blocks Resume until explicit preparation includes
it in the immutable native inputs. The existing population-retention rules and
capacity checks apply. The campaign forest presents the first import as a new
root with a link back to its workbench source, not a fictional campaign parent.
The dashboard lists these sources separately as imported founders, without
inventing an earlier campaign version or historical media.
Subsequent versions preserve real carry-forward ancestry.

Only the ordinary episode constructor and independent screening can make that
source eligible for powered evaluation. Importing, contributing and preparing
neither reserve trials nor increase authorization. Filesystem publication and
the workbench registry remain a recovery boundary, not a cross-store transaction.

### Completed milestone: one checked source-provenance boundary

`provenance.py` owns the legacy-compatible reader for `upgrade.json`. Raw metadata
becomes immutable archive/birth references and prepared-parent records. The owner
checks schema, identities, positive birth numbers, measurement flags, optional
portable-source metadata and unambiguous source/target designs before any
consumer uses them. Missing metadata means an original archive; malformed metadata is an
explicit error, never an empty history.

One classifier resolves those records against the campaign registry and returns
either `CampaignCarry` or `ImportedFounder`. A carried source owns its registered
version; an imported source owns its portable provenance and workbench link.
Portable provenance does not override an actual registered carry-forward source.
The dashboard and forest consume these variants rather than independently
guessing which fields imply an earlier campaign version. Founder resolution,
population family grouping, design aliases and historical-measurement retention
consume the same checked parent records. Preparation validates its output using
the same reader before publication; on-disk schema version 1 stays unchanged.

Completion checks cover first imports, subsequent carry-forward, legacy defaults
and malformed/ambiguous inputs. Focused regressions passed, as did read-only
validation across the retained live history without changing runtime,
accounting or stored archive files.
The new owner is included in future frozen runtime fingerprints. This is a
checked read model, not an opaque admission capability: registry membership and
metadata do not prove source-file integrity, physical construction, fitness or
atomic filesystem publication. Archive/seed owners retain those checks.

### Completed milestone: checked ordinary admission before reservation

`admission.py` owns immutable exact-screening and independent-preflight evidence.
Successful screening records the concrete zero-time reconstruction, closure,
self-interference and prescribed-phase evidence, including validated cache hits.
Preflight seals that evidence with the checked model and evaluation options.
Model fingerprints bind structural contents rather than pickle bytes, preserving
valid process transfers of shared geometry and noncontiguous NumPy arrays.
Issuance binds it to the archive's immutable construction, genotype, protocol,
candidate files, selected payload and library dependencies. A ready status alone
cannot issue a capability.

Both full-trial reservation and cheap-attempt allocation require this archive's
issued capability inside their accounting transaction for current ordinary
motion-discovery protocols. Promotion rechecks the retained capability. Changed
candidate bytes, library dependencies, saved screening evidence, evaluation
options or construction/protocol bindings reject before a new slot is consumed.
Serial and parallel dispatch use the same owner; serialized status/report DTOs
remain compatible. Legacy protocols, explicit requalification and existing-slot
retries retain their prior guards rather than pretending to possess new evidence.

The boundary trusts the validators, Python process and persistent evidence; it
does not prove simulator correctness, protect against hostile Python mutation,
or make the capability linear. Completed-observation ownership remains separate.

### Completed milestone: checked completed-observation ownership

`completed_observation.py` owns protected, archive-issued observation capabilities.
Fresh completion, interrupted-result recovery and retained measurement reuse pass
through this boundary before their database transitions. Capabilities bind the
birth, design, protocol, immutable JSON measurement and checked artifact bytes;
fresh work also binds the current worker generation. Copies, cross-archive use,
stale claims and changed evidence are rejected inside the accounting transaction.

New protocols explicitly register `checked-completed-observation-v1`. Their
completion checks require the saved measurement and checked preflight report,
matching assembly bytes, evaluation and payload conditions, runtime versions,
planned measurement duration and physical foot count. Qualification decisions
are checked against the existing pure qualification owner; completion itself
does not imply eligibility. Rejected or unfinished prefixes are not completed
observations. Recovery uses the same checks without reserving or charging a new
trial.

Reuse retains the existing scientific compatibility and metadata-only conversion
rules. It checks source database/file agreement, both physical exports and
recursive part dependencies, then rechecks the issued evidence before recording
immutable source provenance. Importing an observation neither creates a trial nor
adds authorization. Historical protocols keep their original meaning: their
measurement envelope and available evidence are checked without inventing fields
or relabeling scientific identity. Imports into a current observation contract
must also satisfy its complete measurement validation.

This reuses admission's owned-value pattern, existing work claims, qualification
and compatibility validators rather than creating a generic capability framework.
It still trusts simulator execution and normal Python/persistence ownership;
filesystem publication is not atomic with SQLite.

### Completed milestone: archive and simulation ownership outside orchestration

`archive_read.py` owns URI-safe read-only SQLite access and explicit active-
protocol decoding errors. Importing it loads neither campaign control,
simulation nor presentation. Archive paths containing URI punctuation remain
literal paths, and opening a missing archive cannot create a database.
Observation compatibility and source selection now belong to `observations.py`,
not campaign presentation/control. Preparation, workbench source lookup and the
dashboard import these actual owners; campaign re-exports preserve existing
callers.

Writable initialization, provenance, reservations, recovery and trial transitions
now belong to `archive.py`. SELECT-only projections live in
`archive_read.ArchiveReadModel`, rather than borrowing methods from a writable
archive. Shared selection/category/identity policy lives in `selection.py`.
Initializing an archive, including cheap-attempt tables, loads neither simulation
nor campaign/presentation orchestration. `parallel.TrialPool` owns actual serial
and parallel dispatch/completion; even legacy paired search delegates evaluation
to that owner. Replacement gate accounting requires the native queue dispatcher,
not the legacy paired scheduler. Rendering belongs to `rendering.py`;
`evolution.py` retains compatibility exports and experiment/compiler orchestration,
not a second archive or rendering implementation.

These milestones deliberately do not convert every search domain or every
validated Python value. The remaining work is tracked by architectural boundary:

1. **Ranked and bounded domains (complete for the current production domains):**
   motor layouts, component assignments, scaffold choices, drive routes and
   support replay retain their ranked/bounded owners until production priority.
   Prefix completeness, truncation and reserved diversity remain explicit.
   Future grammar productions must join this contract rather than append to an
   already finalized domain.
2. **Opaque validated values (admission and completed-observation slices complete):**
   motion, realization and construction witnesses are protected; ordinary
   admission has an archive-owned checked reservation capability. Fresh,
   recovered and reused completed observations now have a separate owned
   validation boundary with explicit current-protocol and historical contracts.
3. **Evidence distinctions (complete for the current construction boundary):**
   repair advice, finite-domain rejection, exact-witness/local-predicate pruning
   and checked external obligations have distinct owned consumers. Bounded
   support-pool exhaustion no longer becomes a global learned clause. Checkpoint
   claims remain trusted inputs, not proofs of physical truth or completeness.
4. **Identities, scopes and units (compiled motion and measured production kernels complete; physical routing/mutation migration open):**
   learned conflicts are scope-bound
   and scientific identities are namespaced. Python construction-version metadata
   has one owner and a checked compiled boundary; balance-model masses use
   kilograms in checked F# code. Compiled planar/spatial composition, runtime
   frame/previous-solution ownership, layout/balance, clearance and motion-space
   SAT/ground calculations now retain measured geometry and nominal lookup kinds.
   Python protocol identities have a checked nominal writable boundary.
   Remaining realization, part-routing and structural/foot mutation kernels and
   their string/frame consumers are explicitly enumerated in validation notes;
   this milestone is not closed by wrapping their DTOs.
5. **Trial state and ownership (complete for accounting and trial-output recovery):**
   typed outcomes, current-generation claims, strict integer compatibility
   boundaries and SQLite constraints centralize reservation through completion.
   Journaled promoted-output/retry moves recover without overwriting evidence,
   manufacturing a measurement or charging another slot. Non-trial producer
   staging and the filesystem/power-loss exclusions above remain explicit.
6. **Lifecycle, activities and artifacts (complete for current presentation/media producers):**
   pipeline, static history/gallery, workbench, previews and per-trial/legacy
   rendering separate lifecycle from activity and input-bound artifact authority.
   Legacy/stale media remains explicitly unverified; available pixels cannot
   clear a failure or establish readiness, admission or qualification.
7. **Dependency direction (archive and simulation ownership slices complete):**
   qualification, accounting and scientific
   identity kernels do not import simulation orchestration or presentation;
   shared adapter errors and read-only archive access have independent owners.
   observation source selection no longer belongs to campaign control.
   Writable archive, SELECT-only projections, shared selection policy and worker
   execution have independent owners; orchestration uses those owners and
   compatibility exports rather than implementing a second lifecycle.
8. **Evaluation compatibility (declared runtime closure complete):** v2 binds
   frozen scientific sources and transitive installed distribution/source/binary
   evidence, with explicit environmental and external-library exclusions above.
   Scientific v1 and historical equivalence rules remain versioned, not upgraded
   by relabeling their old evidence.
9. **Preparation state machine and coordinator freshness (complete for campaign control):**
   lifecycle transitions and recovery have one owner. A stale coordinator
   requiring restart is distinct from preparation progress and the active frozen
   runtime; preparation is blocked before consuming a newer contract. Restart,
   preparation and execution remain separate, with unchanged accounting and
   retained active-version provenance on failure.

Each milestone must include focused regression or compile-rejection checks for
its boundary and a concise update to this argument. Publishing a milestone does
not activate it in a running campaign. A dashboard server still running older
Python modules must be restarted before preparing the next runtime; preparation
freezes the coordinator's selected protocol, not a hot reload of its own code.

The argument remains conditional on the physical model: sampled clearance is not
continuous clearance, connected friction-pin paths are not rigidity or strength
proofs, and simulated qualification is not certification of a physical LEGO build.
