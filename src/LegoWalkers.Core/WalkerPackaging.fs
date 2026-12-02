namespace LegoWalkers

open System
open System.Collections.Generic
open System.Text.Json.Serialization
open Microsoft.FSharp.Data.UnitSystems.SI.UnitSymbols

type WalkerComponentTarget = {
    Placement: WalkerPlacement
    ToleranceLdu: Vec3
}

type WalkerDriveRealization = {
    Root: string
    Gears: (string * WalkerPlacement) list
    Axles: (string * WalkerPlacement) list
    MotorClockScale: float
    InternalCompoundBearings: bool
}

type WalkerComponentMass = {
    Part: string
    MassKg: float<kg>
    CenterLdu: Vec3
}

type WalkerBalanceModel = {
    TotalMassKg: float<kg>
    CenterOfMassLdu: Vec3
    SupportCenterLdu: Vec3
    SupportHalfSpanLdu: Vec3
    Components: WalkerComponentMass list
    ScaffoldComponents: WalkerComponentMass list option
}

type WalkerPackagingRequest = {
    Reference: MotionProgram
    Program: MotionProgram
    Source: WalkerGenome
    Targets: WalkerComponentTarget list
    Drive: WalkerDriveRealization
    ObsoletePartIds: string list
    GroundClearance: MotionGroundClearance option
    FootConstructionGates: GateDecision list
    Balance: WalkerBalanceModel option
}

type WalkerPackagingConstruction = private {
    [<JsonIgnore>] WitnessScreened: ScreenedMotion
    [<JsonIgnore>] WitnessRealized: RealizedWalker
    [<JsonIgnore>] WitnessAddedPartIds: string list
    [<JsonIgnore>] WitnessRetainedFramePartIds: string list
    [<JsonIgnore>] WitnessRemovedPartIds: string list
    [<JsonIgnore>] WitnessDerivation: string list
    [<JsonIgnore>] WitnessClearance: WalkerClearanceReport
}
with
    member this.Screened = this.WitnessScreened
    member this.Realized = this.WitnessRealized
    member this.AddedPartIds = this.WitnessAddedPartIds
    member this.RetainedFramePartIds = this.WitnessRetainedFramePartIds
    member this.RemovedPartIds = this.WitnessRemovedPartIds
    member this.Derivation = this.WitnessDerivation
    member this.Clearance = this.WitnessClearance

type WalkerPackagingAttempt = {
    Orientation: int
    Construction: WalkerPackagingConstruction option
    Gates: GateDecision list
}

type WalkerConstructionInspection = {
    Goal: string
    Rule: string
    Fixed: WalkerMotionSpace.Envelope list
    Candidate: WalkerMotionSpace.Envelope list
    Reserved: WalkerMotionSpace.Envelope list
    Conflicts: WalkerMotionSpace.Conflict list
    Checked: int
    Rejected: int
    CacheHits: int
}

type WalkerConstructionProgress = {
    Phase: string
    Goal: string
    Rule: string
    Checked: int
    Rejected: int
    CacheHits: int
    Current: string
}

type WalkerSupportDomain = {
    Goal: string
    Socket: Vec3
    Plane: float
    Bodies: string list
    Alternatives: WalkerPlacement list list
}

type WalkerSupportPlanning = {
    Scope: string
    Cache: Dictionary<string,ConstructionJointProblem>
    CheckRoute: string -> WalkerPlacement list -> GateDecision option
    Select: ConstructionJointProblem -> ConstructionJointPlan
}

module WalkerPackaging =
    let version = "packaging-realization-v33"
    let maximumAttempts = 2
    let maximumAnchorChoices = 64
    let private zAxis = Vec3.create 0 0 1
    let private stock = ["32523.dat",40.0;"32316.dat",80.0;"32524.dat",120.0;"32525.dat",200.0]
    let private bearingGap (gear: WalkerPlacement) =
        if Catalog.gearTeeth gear.Part=Some 40 then 30.0 else 20.0
    let minimumBearingSpan first last = bearingGap first+bearingGap last+20.0
    let bearingPlanes internalPair (gears: WalkerPlacement list) =
        match gears |> List.sortBy _.Position.Z with
        | [first;last] when internalPair ->
            if last.Position.Z-first.Position.Z<minimumBearingSpan first last-1e-6 then
                invalidArg "gears" "Internal compound bearings require gear clearance and at least 20 LDU between bearing centers."
            [first.Position.Z+bearingGap first;last.Position.Z-bearingGap last]
        | gears -> gears |> List.collect (fun gear -> [gear.Position.Z-bearingGap gear;gear.Position.Z+bearingGap gear])
    let private error code diagnostics =
        { Gate="packaging-realization"; Outcome="reject"; Code=code; Diagnostics=diagnostics }

    let private groundConflicts request screened genome =
        request.GroundClearance |> Option.map (fun requirements ->
            WalkerMotionSpace.groundPlan requirements screened genome
            |> fun plan -> WalkerMotionSpace.auditGround plan screened genome) |> Option.defaultValue []

    let driveBearingPlanes (request: WalkerPackagingRequest) body gears =
        let retainers =
            request.Source.Bodies |> List.tryFind (fun b -> b.Body=body)
            |> Option.map _.Parts |> Option.defaultValue []
            |> List.filter (fun p -> List.contains p.Part ["3713.dat";"4265c.dat"]
                                    && not(List.contains p.Id request.ObsoletePartIds)
                                    && (gears |> List.exists (fun (gear: WalkerPlacement) ->
                                        abs(p.Position.X-gear.Position.X)<1e-6 && abs(p.Position.Y-gear.Position.Y)<1e-6)))
        bearingPlanes request.Drive.InternalCompoundBearings gears |> List.map (fun plane ->
            let gear = gears |> List.minBy (fun gear -> abs(plane-gear.Position.Z))
            let direction = if plane>gear.Position.Z then 1.0 else -1.0
            [0..2*retainers.Length] |> List.map (fun step -> plane+direction*20.0*float step)
            |> List.find (fun candidate ->
                retainers |> List.forall (fun collar ->
                    abs(candidate-collar.Position.Z)>=10.0+Catalog.socketHalfThickness collar.Part-1e-6)))

    let private ports (part: WalkerPlacement) =
        (Catalog.get part.Part).Ports |> List.map (fun port ->
            port,Vec3.add part.Position (Rotation.apply part.Rotation port.Position),
            Rotation.apply part.Rotation port.Axis)

    let private mountPorts (part: WalkerPlacement) =
        Catalog.mountPorts part.Part |> List.map (fun port ->
            port,Vec3.add part.Position (Rotation.apply part.Rotation port.Position),
            Rotation.apply part.Rotation port.Axis)

    let supportProblem scope (frame: WalkerPlacement list) (occupied: WalkerPlacement list) (domains: WalkerSupportDomain list) =
        let covers point axis half (pin: WalkerPlacement) =
            let delta = Vec3.subtract point pin.Position
            let along = Vec3.dot delta pin.Rotation.X
            let low,high = Catalog.shaftRange pin.Part
            abs(Vec3.dot axis pin.Rotation.X)>1.0-1e-6
            && Vec3.length(Vec3.cross delta pin.Rotation.X)<1e-6
            && along-half>=low-1e-6 && along+half<=high+1e-6
        let sockets = [
            for part in frame do
                for index,(port,point,axis) in ports part |> List.indexed do
                    if port.Kind=RoundHole then
                        let half = Catalog.socketHalfThickness part.Part
                        let used = occupied |> List.filter (fun pin ->
                            (Catalog.get pin.Part).Connector.IsSome && covers point axis half pin) |> List.map _.Id
                        yield {Id = $"{part.Id}:socket:{index}";Part=part.Id;Position=point;Axis=axis;OccupiedBy=used},half
        ]
        let alternatives =
            domains |> List.map (fun domain ->
                domain,domain.Alternatives |> List.distinct |> List.map (fun parts ->
                    let pins = parts |> List.filter (fun part -> (Catalog.get part.Part).Connector.IsSome)
                    let resources = sockets |> List.choose (fun (socket,half) ->
                        if pins |> List.exists (covers socket.Position socket.Axis half) then Some socket.Id else None)
                    {Key=Export.sha256(Realization.json parts);Parts=parts |> List.map _.Id;Sockets=resources},pins))
        let requirements = alternatives |> List.map (fun (domain,choices) ->
            {Goal=domain.Goal;Socket=domain.Socket;Plane=domain.Plane;Bodies=domain.Bodies;Choices=choices |> List.map fst})
        let conflicts = [
            for index,(left,leftChoices) in List.indexed alternatives do
                for right,rightChoices in alternatives |> List.skip (index+1) do
                    for a,pinsA in leftChoices do
                        for b,pinsB in rightChoices do
                            let duplicate = a.Parts |> List.exists (fun id -> List.contains id b.Parts)
                            let overlap = pinsA |> List.exists (fun pin ->
                                pinsB |> List.exists (fun other ->
                                    Catalog.shaftsOverlap pin.Part pin.Position pin.Rotation other.Part other.Position other.Rotation))
                            if duplicate || overlap then
                                yield {Left=left.Goal,a.Key;Right=right.Goal,b.Key
                                       Reason=if duplicate then "duplicate-produced-part" else "connector-shaft-overlap"}
        ]
        {Id=Export.sha256(Realization.json(scope,frame,occupied,domains));Scope=scope
         Sockets=sockets |> List.map fst;Requirements=requirements;Conflicts=conflicts;Rejections=[]}

    let private beam id part length (a: Vec3) (b: Vec3) plane =
        let a,b = {a with Z=plane},{b with Z=plane}
        let rotation = Rotation.beam (Vec3.subtract b a)
        {Id=id;Part=part;Color=7;Position=Vec3.scale 0.5 (Vec3.add a b);Rotation=rotation}
        |> fun p ->
            if abs(Vec3.distance a b-length)>1e-6 then invalidArg "support" "Beam span differs from its socket span."
            p

    let private pinAlong id axis (a: Vec3) (b: Vec3) =
        if Vec3.length(Vec3.cross (Vec3.subtract b a) axis)>1e-6 then
            invalidArg "support" "Mount sockets must be coaxial."
        // Each supported socket wall occupies at most +/-10 LDU around its center.
        let reach = Vec3.distance a b+20.0
        match ["4459.dat";"6558.dat"] |> List.tryFind (fun stock ->
            let low,high = Catalog.shaftRange stock
            high-low>=reach-1e-6) with
        | None -> Error(error "unsupported-mount-span" [$"Socket wall span {reach:G6} LDU exceeds supported friction pins."])
        | Some stock ->
            let y = if abs axis.Z>0.999 then Vec3.create 1 0 0 else Vec3.create 0 1 0
            let rotation = {X=axis;Y=y;Z=Vec3.cross axis y}
            Ok {Id=id;Part=stock;Color=8;Position=Vec3.scale 0.5 (Vec3.add a b);Rotation=rotation}

    let internal pin id a b = pinAlong id zAxis a b

    let motorMountOptions (motor: WalkerPlacement) =
        if motor.Part<>"58121.dat" then invalidArg "motor" "Motor mounting motifs require the supported PF motor."
        [for name,depth,supportDepth in ["front-forward",10.0,-10.0;"front-rearward",10.0,30.0;"rear-saddle",110.0,130.0] do
            let sockets = (Catalog.get motor.Part).Ports |> List.filter (fun p ->
                p.Kind=RoundHole && abs p.Axis.X>0.999 && abs(p.Position.Z-depth)<1e-6)
            let parts = [
                for index,port in sockets |> List.indexed do
                    let prefix = $"packaging-{motor.Id}-{index}"
                    let socket = Vec3.add motor.Position (Rotation.apply motor.Rotation port.Position)
                    let axis = Rotation.apply motor.Rotation port.Axis
                    let rotation = Rotation.aroundZ (if axis.X>0.0 then 0.0 else Math.PI)
                    let origin = Vec3.add socket (Vec3.scale 20.0 axis)
                    let corner = {Id=prefix+"-corner";Part="6536.dat";Color=7;Position=origin;Rotation=rotation}
                    let mount = Vec3.add origin (Rotation.apply rotation (Vec3.create 0 20 0))
                    let plane = motor.Position.Z+supportDepth*motor.Rotation.Z.Z
                    let covered result = result |> Result.defaultWith (Realization.json >> invalidOp)
                    yield corner
                    yield pin (prefix+"-mount-pin") {mount with Z=plane} mount |> covered
                    yield pinAlong (prefix+"-side-pin") axis socket origin |> covered
            ]
            yield name,parts]

    let contactCapacityDeficit (pin: WalkerPlacement) (parts: WalkerPlacement list) extraContacts =
        let low,high = Catalog.shaftRange pin.Part
        let capacity = max 2 (int(Math.Round((high-low)/20.0)))
        let contacts = parts |> List.distinctBy _.Id |> List.filter (fun part ->
            ports part |> List.exists (fun (_,point,axis) ->
                let delta = Vec3.subtract point pin.Position
                let along = Vec3.dot delta pin.Rotation.X
                abs(Vec3.dot axis pin.Rotation.X)>1.0-1e-6
                && Vec3.length(Vec3.cross delta pin.Rotation.X)<=3.0+1e-6
                && along>=low-8.0-1e-6 && along<=high+8.0+1e-6)) |> List.length
        max 0 (contacts+extraContacts-capacity)

    let private twoBeamSupportRoutes takeCandidate acceptsPartial orientation prefix (anchors: Vec3 list) (occupied: WalkerPlacement list) (socket: Vec3) (plane: float) =
        let routesToPlane =
            anchors |> List.collect (fun a ->
                [plane-20.0;plane+20.0;plane-40.0;plane+40.0] |> List.choose (fun firstPlane ->
                    if abs(a.Z-firstPlane)<=40.0+1e-6
                       && Vec3.distance {a with Z=0.0} {socket with Z=0.0}>20.0 then Some(a,firstPlane)
                    else None))
            |> fun candidates ->
                RankedCandidates.create (fun (a,firstPlane) ->
                    Vec3.distance {a with Z=0.0} {socket with Z=0.0},abs(a.Z-firstPlane),a.X,a.Y,a.Z,firstPlane)
                    [candidates]
            |> RankedCandidates.bound maximumAnchorChoices []
            |> BoundedCandidates.toList
        let anchors = routesToPlane |> List.groupBy fst |> List.sortBy (fun (anchor,_) -> anchor.X,anchor.Y,anchor.Z)
        let lengths =
            stock |> List.collect (fun a -> stock |> List.map (fun b -> a,b))
                  |> List.groupBy (fun ((_,a),(_,b)) -> a+b) |> List.sortBy fst
        seq {
            for _,pairs in lengths do
                for anchor,planes in anchors do
                    let delta = Vec3.subtract {socket with Z=0.0} {anchor with Z=0.0}
                    let distance = Vec3.length delta
                    for _,firstPlane in planes do
                        for (partA,lengthA),(partB,lengthB) in pairs do
                            if distance<lengthA+lengthB-1e-6 && distance>abs(lengthA-lengthB)+1e-6 && takeCandidate () then
                                let along = (lengthA*lengthA-lengthB*lengthB+distance*distance)/(2.0*distance)
                                let height = sqrt(max 0.0 (lengthA*lengthA-along*along))
                                let direction = Vec3.scale (1.0/distance) delta
                                let perpendicular = Vec3.create -direction.Y direction.X 0
                                let elbow = Vec3.add {anchor with Z=0.0}
                                               (Vec3.add (Vec3.scale along direction) (Vec3.scale (float orientation*height) perpendicular))
                                let a = beam (prefix+"-anchor-beam") partA lengthA anchor elbow firstPlane
                                let b = beam (prefix+"-socket-beam") partB lengthB elbow socket plane
                                let pins = [
                                    pin (prefix+"-anchor-pin") anchor {anchor with Z=firstPlane}
                                    pin (prefix+"-elbow-pin") {elbow with Z=firstPlane} {elbow with Z=plane}
                                ]
                                if pins |> List.forall Result.isOk then
                                    let pins = pins |> List.map (Result.defaultWith (fun _ -> invalidOp "Unreachable invalid support pin."))
                                    let free = pins |> List.forall (fun p ->
                                        occupied |> List.forall (fun other ->
                                            not(Catalog.shaftsOverlap p.Part p.Position p.Rotation other.Part other.Position other.Rotation)))
                                    if free && acceptsPartial ([a;b],pins) then yield [a;b],pins
        }

    let private routesWithCount pruneBase takeCandidate acceptsPartial orientation prefix anchors occupied count socket plane =
        let rec routesWith count socket plane =
            if count=2 then
                let acceptsBase = if pruneBase then acceptsPartial else fun _ -> true
                twoBeamSupportRoutes takeCandidate acceptsBase orientation prefix anchors occupied socket plane
            else
                seq {
                    for offset in [Vec3.create 40 0 0;Vec3.create -40 0 0;Vec3.create 0 40 0;Vec3.create 0 -40 0] do
                        for bridgePlane in [plane-40.0;plane+40.0] do
                            let bridge = {Vec3.add socket offset with Z=bridgePlane}
                            let extension = beam (prefix + $"-bridge-beam-{count}") "32523.dat" 40.0 bridge socket plane
                            match pin (prefix + $"-bridge-pin-{count}") bridge {bridge with Z=plane} with
                            | Error _ -> ()
                            | Ok connector when takeCandidate () && acceptsPartial ([extension],[connector]) ->
                                for parts,pins in routesWith (count-1) bridge bridgePlane do
                                    if occupied @ pins |> List.forall (fun other ->
                                        not(Catalog.shaftsOverlap connector.Part connector.Position connector.Rotation
                                                                    other.Part other.Position other.Rotation)) then
                                        yield parts @ [extension],pins @ [connector]
                            | Ok _ -> ()
                }
        routesWith count socket plane

    let supportRoutes orientation prefix anchors occupied socket plane =
        [2..5] |> List.tryPick (fun count ->
            let routes = routesWithCount false (fun () -> true) (fun _ -> true) orientation prefix anchors occupied count socket plane |> Seq.toList
            if routes.IsEmpty then None else Some routes) |> Option.defaultValue []

    let maximumMotionRoutesPerTopology = 512
    let maximumPrunedRouteWorkPerTopology = 1024
    let maximumLegacyRouteWorkPerTopology = 4096
    let private boundedMotionRoutes pruneBase acceptsPartial accepts orientation prefix anchors occupied socket plane =
        seq {
            for count in 2..5 do
                let mutable work = 0
                let limit = if pruneBase then maximumPrunedRouteWorkPerTopology else maximumLegacyRouteWorkPerTopology
                let takeCandidate () =
                    if work>=limit then false
                    else
                        work<-work+1
                        true
                yield! routesWithCount pruneBase takeCandidate acceptsPartial orientation prefix anchors occupied count socket plane
                       |> Seq.truncate maximumMotionRoutesPerTopology |> Seq.filter accepts
                if pruneBase && work>=limit then
                    let mutable legacyWork = 0
                    let takeLegacy () =
                        if legacyWork>=maximumLegacyRouteWorkPerTopology then false
                        else
                            legacyWork<-legacyWork+1
                            true
                    yield! routesWithCount false takeLegacy acceptsPartial orientation prefix anchors occupied count socket plane
                           |> Seq.truncate maximumMotionRoutesPerTopology |> Seq.filter accepts
        } |> RankedCandidates.prefix 8 (fun _ -> ())
          |> RankedCandidates.bound 8 []

    let motionSupportRoutes accepts orientation prefix anchors occupied socket plane =
        boundedMotionRoutes false (fun _ -> true) accepts orientation prefix anchors occupied socket plane
        |> BoundedCandidates.toList

    /// The predicate must reject each unsafe part independently, including incomplete routes.
    let motionSupportCandidatesWithPruning accepts = boundedMotionRoutes true accepts accepts

    let motionSupportRoutesWithPruning accepts orientation prefix anchors occupied socket plane =
        motionSupportCandidatesWithPruning accepts orientation prefix anchors occupied socket plane
        |> BoundedCandidates.toList

    let supportDomainCompatible (prospective: WalkerPlacement list) knownRoutes (mounts: WalkerPlacement list) regenerate =
        let free (pins: WalkerPlacement list) =
            pins |> List.forall (fun pin ->
                prospective |> List.forall (fun other ->
                    not(Catalog.shaftsOverlap pin.Part pin.Position pin.Rotation
                         other.Part other.Position other.Rotation)))
        free (mounts |> List.filter (fun p -> (Catalog.get p.Part).Connector.IsSome))
        && ((knownRoutes |> List.exists (snd >> free))
            // A truncated cached pool cannot prove failure; regenerate with the full prospective occupancy.
            || not(List.isEmpty (regenerate ())))

    let supportCandidatesCompatible prospective knownRoutes mounts regenerate =
        supportDomainCompatible prospective (BoundedCandidates.toList knownRoutes) mounts
            (regenerate >> BoundedCandidates.toList)

    let private support orientation prefix anchors occupied socket plane =
        match supportRoutes orientation prefix anchors occupied socket plane |> List.tryHead with
        | None -> Error(error "no-bounded-support-route" [$"No covered stock-beam support route for {prefix} at {socket}."])
        | Some route -> Ok route

    let private validateDrive compound (request: WalkerPackagingRequest) =
        let sourceParts =
            (request.Source.Bodies |> List.collect _.Parts) @ request.Source.Mounts
            @ (request.Source.Connections |> List.map _.Placement)
        let known = sourceParts |> List.map _.Id |> Set.ofList
        let expected = Set.ofList ["payload-battery";"payload-receiver";request.Source.MotorPart]
        let targets = request.Targets |> List.map (fun t -> t.Placement.Id)
        let driveBodies = request.Program.Motor.Body::(request.Program.Transmissions |> List.collect (fun t -> [t.Input;t.Output])) |> Set.ofList
        let stockIds = (request.Drive.Gears @ request.Drive.Axles) |> List.map (snd >> _.Id)
        let invalidBalance = request.Balance |> Option.exists (fun model ->
            isNull(box model) || isNull(box model.Components)
            || not(Double.IsFinite(float model.TotalMassKg)) || model.TotalMassKg<=0.0<kg>
            || not(Vec3.finite model.CenterOfMassLdu && Vec3.finite model.SupportCenterLdu && Vec3.finite model.SupportHalfSpanLdu)
            || model.SupportHalfSpanLdu.X<=0.0 || model.SupportHalfSpanLdu.Z<=0.0
            || model.Components |> List.exists (fun c -> isNull(box c))
            || (model.Components |> List.map _.Part |> Set.ofList)<>expected || model.Components.Length<>3
            || model.Components |> List.exists (fun c -> not(Double.IsFinite(float c.MassKg)) || c.MassKg<=0.0<kg> || not(Vec3.finite c.CenterLdu))
            || model.ScaffoldComponents |> Option.exists (fun masses ->
                isNull(box masses) || masses |> List.exists (fun c ->
                    isNull(box c) || not(Double.IsFinite(float c.MassKg)) || c.MassKg<=0.0<kg> || not(Vec3.finite c.CenterLdu)
                    || not(known.Contains c.Part) || expected.Contains c.Part)
                || (masses |> List.map _.Part |> Set.ofList).Count<>masses.Length)
            || ((model.Components @ Option.defaultValue [] model.ScaffoldComponents) |> List.sumBy _.MassKg)>model.TotalMassKg+1e-9<kg>)
        if invalidBalance then
            Error(error "invalid-balance-model" ["Balance estimates require positive mass, finite centers/support spans and exactly the three hardware component masses."])
        elif targets.Length<>3 || Set.ofList targets<>expected then
            Error(error "invalid-component-targets" ["Exactly one battery, receiver and motor target is required."])
        elif request.Targets |> List.exists (fun t ->
            not(Vec3.finite t.Placement.Position && Rotation.valid t.Placement.Rotation && Vec3.finite t.ToleranceLdu)
            || t.ToleranceLdu.X<0.0 || t.ToleranceLdu.Y<0.0 || t.ToleranceLdu.Z<0.0
            || (Catalog.get t.Placement.Part).Connector.IsSome) then
            Error(error "invalid-component-targets" ["Finite structural placements and nonnegative tolerances are required."])
        elif request.Targets |> List.exists (fun t ->
            let expected = if t.Placement.Id="payload-battery" then "58119.dat"
                           elif t.Placement.Id="payload-receiver" then "58123.dat" else "58121.dat"
            t.Placement.Part<>expected) then
            Error(error "invalid-component-targets" ["Hardware targets must use their required catalogue parts."])
        elif request.Targets |> List.exists (fun t ->
            mountPorts t.Placement |> List.exists (fun (_,_,axis) ->
                if t.Placement.Part="58121.dat" then abs axis.X<0.999 || abs t.Placement.Rotation.Z.Z<0.999
                else abs axis.Z<0.999)) then
            Error(error "unsupported-component-orientation" ["Mounts require transverse hardware sockets or axis-aligned motor side sockets."])
        elif request.Drive.Root<>request.Program.Motor.Body
             || (if compound then request.Drive.Gears.Length<driveBodies.Count
                                  || (request.Drive.Gears |> List.countBy fst |> List.exists (fun (_,count) -> count>2))
                 else request.Drive.Gears.Length<>driveBodies.Count)
             || request.Drive.Axles.Length<>driveBodies.Count
             || (request.Drive.Gears |> List.map fst |> Set.ofList)<>driveBodies
             || (request.Drive.Axles |> List.map fst |> Set.ofList)<>driveBodies
             || stockIds.Length<>(Set.ofList stockIds).Count then
            Error(error "incomplete-drive-stock" ["Each driven body needs exactly one fresh gear and axle; IDs and root must match the declared drive."])
        elif (request.Drive.Gears @ request.Drive.Axles) |> List.exists (fun (_,p) ->
            not(Vec3.finite p.Position && Rotation.valid p.Rotation))
             || request.Drive.Gears |> List.exists (fun (_,p) -> (Catalog.gearTeeth p.Part).IsNone)
             || request.Drive.Axles |> List.exists (fun (_,p) -> (Catalog.get p.Part).Connector<>Some Axle || abs p.Rotation.X.Z<0.999) then
            Error(error "invalid-drive-stock" ["Proper transverse axles and supported spur gear placements are required."])
        elif request.ObsoletePartIds.Length<>(Set.ofList request.ObsoletePartIds).Count
             || request.ObsoletePartIds |> List.exists (known.Contains >> not) then
            Error(error "invalid-obsolete-parts" ["Obsolete parts must be distinct, known source parts."])
        elif request.Reference.Feet<>request.Program.Feet
             || not(Double.IsFinite request.Drive.MotorClockScale)
             || not([1.0;5.0] |> List.exists (fun scale -> abs(abs request.Drive.MotorClockScale-scale)<1e-9)) then
            Error(error "changed-walking-requirements" ["Walking outputs and a supported unit or 5:1 reference clock must be preserved."])
        else Ok ()

    let internal validate request = validateDrive true request

    let internal scaffold (request: WalkerPackagingRequest) =
        let ground = request.Program.Bodies |> List.find _.Grounded |> _.Id
        let sourceFrame = request.Source.Bodies |> List.find (fun b -> b.Body=ground)
        let hardware = sourceFrame.Parts |> List.filter (fun p ->
            List.contains p.Id ["payload-battery";"payload-receiver";request.Source.MotorPart])
        let engaged (pin: WalkerPlacement) (part: WalkerPlacement) =
            ports part |> List.exists (fun (port,point,axis) ->
                let delta = Vec3.subtract point pin.Position
                let low,high = Catalog.shaftRange pin.Part
                abs(Vec3.dot axis pin.Rotation.X)>1.0-1e-8
                && Vec3.length(Vec3.cross delta pin.Rotation.X)<1e-6
                && Vec3.dot delta pin.Rotation.X>=low-1e-6 && Vec3.dot delta pin.Rotation.X<=high+1e-6
                && port.Kind=RoundHole)
        let hardwareMounts = request.Source.Mounts |> List.filter (fun p -> hardware |> List.exists (engaged p))
        let remove =
            request.ObsoletePartIds @ (hardwareMounts |> List.map _.Id)
            @ (sourceFrame.Parts |> List.filter (fun p -> p.Id.StartsWith "battery-support-" || p.Id="motor-spacer" || p.Id="motor-bracket") |> List.map _.Id)
            |> Set.ofList
        let frame = sourceFrame.Parts |> List.filter (fun p ->
            not(remove.Contains p.Id) && not(hardware |> List.exists (fun h -> h.Id=p.Id)))
        frame,remove

    let internal motorSupportPlane (motor: WalkerPlacement) =
        motor.Position.Z-10.0*motor.Rotation.Z.Z

    let internal motorOutputAllows (motor: WalkerPlacement) minimum maximum =
        if motor.Rotation.Z.Z>0.0 then maximum<=motor.Position.Z+20.0+1e-6
        else minimum>=motor.Position.Z-20.0-1e-6

    type private AxleWallRequirement = {
        Hinge: MotionHinge
        Body: string
        RequestedAxle: WalkerPlacement
        Gears: WalkerPlacement list
        OwnedParts: WalkerPlacement list
        Planes: float list
        Walls: (string * float<ldu> list) list
        Minimum: float<ldu>
        Maximum: float<ldu>
    }

    let private axleWallRequirements (request: WalkerPackagingRequest) remove ground =
        let gears = request.Drive.Gears |> List.groupBy fst |> List.map (fun (body,parts) -> body,parts |> List.map snd) |> Map.ofList
        let axles = request.Drive.Axles |> Map.ofList
        let driven = request.Program.Motor.Body::(request.Program.Transmissions |> List.collect (fun edge -> [edge.Input;edge.Output])) |> Set.ofList
        let bearings = request.Program.Hinges |> List.filter (fun hinge ->
            (hinge.A.Body=ground && driven.Contains hinge.B.Body) || (hinge.B.Body=ground && driven.Contains hinge.A.Body))
        bearings |> List.fold (fun result hinge ->
            result |> Result.bind (fun requirements ->
                let body = if hinge.A.Body=ground then hinge.B.Body else hinge.A.Body
                match Map.tryFind body axles,Map.tryFind body gears with
                | Some axle,Some gears ->
                    let gear = gears.Head
                    let owned = request.Source.Bodies |> List.tryFind (fun choice -> choice.Body=body)
                                |> Option.map _.Parts |> Option.defaultValue []
                                |> List.filter (fun part -> not(Set.contains part.Id remove))
                    let planes = driveBearingPlanes request body gears
                    let walls =
                        [
                            for gear in gears do
                                yield gear.Id,[gear.Position.Z-10.0;gear.Position.Z+10.0]
                            for index,plane in List.indexed planes do
                                yield $"bearing-{body}-{index}",[plane-10.0;plane+10.0]
                            for part in owned do
                                for port,point,axis in ports part do
                                    if port.Kind=AxleHole && abs axis.Z>0.999
                                       && abs(point.X-gear.Position.X)<1e-5 && abs(point.Y-gear.Position.Y)<1e-5 then
                                        let half = Catalog.socketHalfThickness part.Part
                                        yield part.Id,[point.Z-half;point.Z+half]
                            if body=request.Drive.Root then
                                let motor = request.Targets |> List.find (fun target -> target.Placement.Id=request.Source.MotorPart) |> _.Placement
                                for port,point,_ in ports motor do
                                    if port.Kind=AxleHole then yield motor.Id,[point.Z]
                        ]
                        |> List.map (fun (id,depths) -> id,depths |> List.map (fun depth -> depth*1.0<ldu>))
                    let depths = walls |> List.collect snd
                    Ok(requirements @ [{
                        Hinge=hinge;Body=body;RequestedAxle=axle;Gears=gears;OwnedParts=owned;Planes=planes
                        Walls=walls;Minimum=List.min depths;Maximum=List.max depths
                    }])
                | _ -> Error(error "incomplete-drive-stock" [$"Missing gear or axle for {body}."]))) (Ok [])

    let private spanningAxleStock requirement =
        Catalog.axleParts |> List.filter (fun part ->
            let low,high = Catalog.shaftRange part
            (high-low)*1.0<ldu> >= requirement.Maximum-requirement.Minimum-1e-6<ldu>)

    let private axleSpanDiagnostics requirement = [
        $"Required bearing/load socket wall span for {requirement.Body} is {float(requirement.Maximum-requirement.Minimum):G6} LDU."
        Realization.json {|
            body=requirement.Body;minimumLdu=float requirement.Minimum;maximumLdu=float requirement.Maximum
            walls=requirement.Walls |> List.map (fun (part,depths) -> {|part=part;depthsLdu=depths |> List.map float|})
        |}
    ]

    let private axleStockPlacements (request: WalkerPackagingRequest) includeEndAlignments requirement =
        let motor = request.Targets |> List.find (fun target -> target.Placement.Id=request.Source.MotorPart) |> _.Placement
        let minimum,maximum = float requirement.Minimum,float requirement.Maximum
        spanningAxleStock requirement |> List.collect (fun stock ->
            let low,high = Catalog.shaftRange stock
            let centers =
                if requirement.Body=request.Drive.Root && motor.Rotation.Z.Z>0.0 then [maximum-high]
                elif requirement.Body=request.Drive.Root then [minimum-low]
                elif includeEndAlignments then [(minimum+maximum-low-high)/2.0;maximum-high;minimum-low] |> List.distinct
                else [(minimum+maximum-low-high)/2.0]
            centers |> List.map (fun center ->
                {requirement.RequestedAxle with
                    Id="pivot-"+requirement.Hinge.Id;Part=stock
                    Position={requirement.RequestedAxle.Position with Z=center}}))

    let private emptyAxleDomain requirement candidates conflicts =
        let hits = candidates |> List.tryHead |> Option.map (fun axle ->
            conflicts requirement.Body [axle]
            |> List.truncate 4 |> List.map (fun (hit: WalkerMotionSpace.Conflict) ->
                $"{hit.Part} / {hit.Obstacle} at input {hit.InputAngleRadians:G8} rad"))
                              |> Option.defaultValue []
        error (if candidates.IsEmpty then "unsupported-output-axle-span" else "no-motion-clear-output-axle")
            (axleSpanDiagnostics requirement @ hits)

    let internal motionSpace (request: WalkerPackagingRequest) screened =
        let _,remove = scaffold request
        let genome =
            {request.Source with
                Bodies=request.Program.Bodies |> List.map (fun body ->
                    let inherited = request.Source.Bodies |> List.tryFind (fun b -> b.Body=body.Id)
                                    |> Option.map _.Parts |> Option.defaultValue []
                    {Body=body.Id
                     Parts=(inherited |> List.filter (fun p -> not(remove.Contains p.Id) && (Catalog.gearTeeth p.Part).IsNone))
                           @ (request.Drive.Gears |> List.filter (fun (id,_) -> id=body.Id) |> List.map snd)})
                Connections=request.Source.Connections |> List.filter (fun c -> not(remove.Contains c.Placement.Id))}
        WalkerMotionSpace.reserveWithGround request.GroundClearance screened genome

    let internal plannedDriveSpace request screened =
        let ground = request.Program.Bodies |> List.find _.Grounded |> _.Id
        let _,removed = scaffold request
        motionSpace request screened |> Result.bind (fun space ->
            axleWallRequirements request removed ground |> Result.bind (fun requirements ->
                let hardware = request.Targets |> List.map _.Placement
                let conflicts body parts =
                    WalkerMotionSpace.fixedConflicts parts hardware @ WalkerMotionSpace.conflicts space body parts
                let motor = hardware |> List.find (fun part -> part.Id=request.Source.MotorPart)
                requirements |> List.fold (fun result requirement ->
                    result |> Result.bind (fun domains ->
                        let candidates = axleStockPlacements request true requirement
                        let clear = candidates |> List.filter (fun axle ->
                            WalkerMotionSpace.fitsFixed [axle] hardware && WalkerMotionSpace.fits space requirement.Body [axle])
                        if requirement.Body=request.Drive.Root &&
                           not(motorOutputAllows motor (float requirement.Minimum) (float requirement.Maximum)) then
                            Error(error "motor-shaft-through-housing" ["Required bearing/load sockets extend past the supported motor output channel."])
                        elif clear.IsEmpty then Error(emptyAxleDomain requirement candidates conflicts)
                        else Ok(domains @ [clear]))) (Ok [])
                |> Result.map (fun domains ->
                    let accepts parts =
                        WalkerMotionSpace.fitsFixed parts hardware &&
                        domains |> List.forall (fun candidates ->
                            candidates |> List.exists (fun axle ->
                                let obstacles = parts |> List.filter (fun part ->
                                    not(WalkerStructural.engaged axle part && WalkerConstruction.socketWallCovered axle part))
                                WalkerMotionSpace.fitsFixed [axle] obstacles))
                    space,accepts)))

    let bearingStackOptions (request: WalkerPackagingRequest) =
        let frame,removed = scaffold request
        let ground = request.Program.Bodies |> List.find _.Grounded |> _.Id
        let shaftBodies =
            request.Program.Hinges |> List.choose (fun hinge ->
                if hinge.A.Body=ground then Some hinge.B.Body
                elif hinge.B.Body=ground then Some hinge.A.Body else None)
            |> Set.ofList
        let repair preferOutside =
            let mutable changed = false
            let bodies = request.Source.Bodies |> List.map (fun body ->
                let gears = request.Drive.Gears |> List.filter (fun (id,_) -> id=body.Body) |> List.map snd
                if not(shaftBodies.Contains body.Body) || gears.IsEmpty then body else
                let retained = body.Parts |> List.filter (fun part ->
                    not(removed.Contains part.Id) && (Catalog.gearTeeth part.Part).IsNone)
                let mutable stock = retained
                let parts = body.Parts |> List.map (fun collar ->
                    if removed.Contains collar.Id || not(List.contains collar.Part ["3713.dat";"4265c.dat"])
                       || abs collar.Rotation.Z.Z<0.999 then collar else
                    let gear = gears |> List.minBy (fun gear -> Vec3.distance gear.Position collar.Position)
                    if abs(gear.Position.X-collar.Position.X)>1e-6 || abs(gear.Position.Y-collar.Position.Y)>1e-6 then collar else
                    let half = if collar.Part="3713.dat" then 10.0 else 5.0
                    let seats = frame |> List.collect (fun part ->
                        ports part |> List.collect (fun (port,point,axis) ->
                            if port.Kind=RoundHole && abs axis.Z>0.999
                               && abs(point.X-collar.Position.X)<1e-6 && abs(point.Y-collar.Position.Y)<1e-6 then
                                let wall = Catalog.socketHalfThickness part.Part
                                [point.Z-wall-half;point.Z+wall+half]
                            else []))
                    let choices =
                        seats |> List.distinct |> List.filter (fun depth ->
                            (depth-gear.Position.Z)*(collar.Position.Z-gear.Position.Z)>0.0)
                        |> List.map (fun depth -> {collar with Position={collar.Position with Z=depth}})
                        |> List.filter (fun candidate ->
                            WalkerMotionSpace.fitsFixed [candidate]
                                (frame @ gears @ (stock |> List.filter (fun part -> part.Id<>collar.Id))))
                        |> List.sortBy (fun candidate ->
                            let distance = abs(candidate.Position.Z-gear.Position.Z)
                            (if preferOutside then -distance else abs(candidate.Position.Z-collar.Position.Z)),candidate.Position.Z)
                    match choices with
                    | [] -> collar
                    | candidate::_ ->
                        changed <- changed || candidate<>collar
                        stock <- stock |> List.map (fun part -> if part.Id=collar.Id then candidate else part)
                        candidate)
                {body with Parts=parts})
            if changed then Some {request.Source with Bodies=bodies} else None
        [request.Source] @ ([false;true] |> List.choose repair) |> List.distinct

    let internal compactDriveStacks (request: WalkerPackagingRequest) =
        let _,removed = scaffold request
        let seat onBearings =
            let mutable occupied =
                request.Source.Bodies |> List.collect _.Parts
                |> List.filter (fun part -> not(removed.Contains part.Id) && (Catalog.gearTeeth part.Part).IsNone)
            let bodies = request.Source.Bodies |> List.map (fun body ->
                let gears = request.Drive.Gears |> List.filter (fun (id,_) -> id=body.Body) |> List.map snd
                let originals = body.Parts |> List.filter (fun part -> (Catalog.gearTeeth part.Part).IsSome)
                if gears.IsEmpty || originals.IsEmpty then body else
                let planes =
                    if onBearings then bearingPlanes request.Drive.InternalCompoundBearings gears
                    else gears |> List.map _.Position.Z
                {body with
                    Parts=body.Parts |> List.map (fun collar ->
                        if removed.Contains collar.Id || not(List.contains collar.Part ["3713.dat";"4265c.dat"])
                           || abs collar.Rotation.Z.Z<0.999 then collar else
                        let original = originals |> List.minBy (fun gear -> Vec3.distance gear.Position collar.Position)
                        if abs(original.Position.X-collar.Position.X)>1e-6
                           || abs(original.Position.Y-collar.Position.Y)>1e-6
                           || abs(original.Position.Z-collar.Position.Z)<1e-6 then collar else
                        let half = Catalog.socketHalfThickness collar.Part
                        let depth =
                            if collar.Position.Z<original.Position.Z then List.min planes-10.0-half
                            else List.max planes+10.0+half
                        let placed = {collar with Position={collar.Position with Z=depth}}
                        if WalkerMotionSpace.fitsFixed [placed]
                            ((occupied |> List.filter (fun part -> part.Id<>collar.Id)) @ (request.Drive.Gears |> List.map snd)) then
                            occupied <- occupied |> List.map (fun part -> if part.Id=collar.Id then placed else part)
                            placed
                        else collar)})
            {request with Source={request.Source with Bodies=bodies}}
        [request;seat false;seat true] |> List.distinct

    let internal axialStackScore (request: WalkerPackagingRequest) =
        let ground = request.Program.Bodies |> List.find _.Grounded |> _.Id
        let _,removed = scaffold request
        match axleWallRequirements request removed ground with
        | Error gate -> invalidArg "request" (Realization.json gate)
        | Ok requirements ->
            let mutable unreachable,overlaps = 0,0
            let mutable span = 0.0
            for requirement in requirements do
                let minimum,maximum = float requirement.Minimum,float requirement.Maximum
                span <- span+maximum-minimum
                let stocks = spanningAxleStock requirement
                if stocks.IsEmpty then unreachable <- unreachable+1 else
                let obstacles =
                    request.Source.Bodies |> List.filter (fun body -> body.Body<>ground && body.Body<>requirement.Body)
                    |> List.collect _.Parts |> List.filter (fun part -> not(removed.Contains part.Id))
                let collisions =
                    stocks |> List.collect (fun stock ->
                        let low,high = Catalog.shaftRange stock
                        [(minimum+maximum-low-high)/2.0;maximum-high;minimum-low]
                        |> List.map (fun depth ->
                            let axle = {requirement.RequestedAxle with Part=stock;Position={requirement.RequestedAxle.Position with Z=depth}}
                            WalkerMotionSpace.fixedConflicts [axle] obstacles |> List.length))
                    |> List.min
                overlaps <- overlaps+collisions
            unreachable,overlaps,span

    let walkingInterfaceConflicts (request: WalkerPackagingRequest) screened =
        let walking = {request with Drive={request.Drive with Gears=[]}}
        let frame,_ = scaffold walking
        let ground = request.Program.Bodies |> List.find _.Grounded |> _.Id
        motionSpace walking screened |> Result.map (fun space ->
            WalkerMotionSpace.conflicts space ground frame)

    let rebuildRequestWithFeet pairedPlateFeet (s: ScreenedMotion) (source: WalkerGenome) =
        let g,footGates =
            if pairedPlateFeet then
                WalkerFootPlates.prepare s source |> Result.defaultWith (Realization.json >> invalidArg "feet")
            else source,[{Gate="foot-construction";Outcome="pass";Code="explicit-retained-feet"
                          Diagnostics=["Existing foot construction retained by explicit caller policy."]}]
        let ground = s.Program.Bodies |> List.find _.Grounded |> _.Id
        let gears = g.Bodies |> List.collect (fun b ->
            b.Parts |> List.filter (fun p -> (Catalog.gearTeeth p.Part).IsSome) |> List.map (fun p -> b.Body,p))
        let bearings = g.Connections |> List.filter (fun c ->
            (Catalog.get c.Placement.Part).Connector=Some Axle &&
            (c.Hinges |> List.exists (fun id ->
                s.Program.Hinges |> List.exists (fun h -> h.Id=id && (h.A.Body=ground || h.B.Body=ground)))))
        let axles = bearings |> List.map (fun c ->
            let h = s.Program.Hinges |> List.find (fun h -> List.contains h.Id c.Hinges)
            (if h.A.Body=ground then h.B.Body else h.A.Body),c.Placement)
        let all = (g.Bodies |> List.collect _.Parts) @ g.Mounts @ (g.Connections |> List.map _.Placement)
        let obsolete =
            (gears |> List.map (snd >> _.Id)) @ (bearings |> List.map (fun c -> c.Placement.Id))
            @ (all |> List.filter (fun p -> p.Id.StartsWith "packaging-" || p.Id.StartsWith "motor-brace-") |> List.map _.Id)
            |> List.distinct
        {Reference=s.Program;Program=s.Program;Source=g
         Targets=g.Bodies |> List.collect _.Parts |> List.filter (fun p ->
            List.contains p.Id ["payload-battery";"payload-receiver";g.MotorPart])
                 |> List.map (fun p -> {Placement=p;ToleranceLdu=if p.Id=g.MotorPart then Vec3.create 0 0 240 else Vec3.create 240 240 240})
         Drive={Root=s.Program.Motor.Body;Gears=gears;Axles=axles;MotorClockScale=1.0;InternalCompoundBearings=false}
         ObsoletePartIds=obsolete;GroundClearance=Some WalkerMotionSpace.defaultGroundClearance
         FootConstructionGates=footGates;Balance=None}

    let rebuildRequest s g = rebuildRequestWithFeet true s g

    let private build orientation (request: WalkerPackagingRequest)
                      (cachedMotion: (ScreenedMotion * ScreenedMotion * Result<MotionFrame list,string>) option)
                      (routeCache: Dictionary<string,BoundedCandidates<WalkerPlacement list * WalkerPlacement list>> option)
                      (spaceCache: Dictionary<string,Result<WalkerMotionSpace.Space,GateDecision>> option)
                      (fitCache: Dictionary<string * string * WalkerPlacement,bool> option)
                      (choose: (string -> string -> string list -> RankedCandidates<WalkerPlacement list> -> int option) option)
                      (inspect: ((unit -> WalkerConstructionInspection) -> unit) option)
                      (progress: (WalkerConstructionProgress -> unit) option)
                      (planning: WalkerSupportPlanning option) =
        let mutable pending = None
        let mutable activeGoal,activeRule = "hardware","reserve-gait-and-place-hardware"
        let mutable checkedParts,rejectedParts,cacheHits = 0,0,0
        let fitCache = fitCache |> Option.defaultWith (fun () -> Dictionary<_,_>())
        let mutable fitContext = Export.sha256 (Realization.json (request.Source,request.Targets,request.Drive,request.GroundClearance))
        let baseFitContext = fitContext
        let mutable bearingReservations: (string * WalkerMotionSpace.Space) list = []
        let select key rule bodies alternatives =
            match choose with
            | None -> Some 0
            | Some choose ->
                let selected = choose key rule bodies alternatives
                if selected.IsNone then pending <- Some key
                selected
        let bind result next = Result.bind next result
        validateDrive choose.IsSome request |> fun valid -> bind valid (fun () ->
            let screened =
                match cachedMotion with
                | Some(reference,screened,_) -> Ok reference,Ok screened
                | None -> Realization.screen request.Reference 72,Realization.screen request.Program 72
            match screened with
            | Error gate,_ | _,Error gate -> Error gate
            | Ok reference,Ok screened ->
                let graph = screened.Graph
                let frames =
                    match cachedMotion with
                    | Some(_,_,frames) -> frames
                    | None -> Motion.sample graph (reference.Frames |> List.map (fun f -> f.InputAngle*request.Drive.MotorClockScale))
                match frames with
                | Error message -> Error(error "drive-motion-solve" [message])
                | Ok frames ->
                    let shaftIds = request.Reference.Motor.Body::(request.Reference.Transmissions |> List.collect (fun t -> [t.Input;t.Output])) |> Set.ofList
                    let retained = request.Reference.Bodies |> List.filter (fun body ->
                        not body.Grounded && (not(shaftIds.Contains body.Id) || (request.Program.Bodies |> List.exists (fun b -> b.Id=body.Id))))
                    let changed = List.zip reference.Frames frames |> List.exists (fun (a,b) ->
                        retained |> List.exists (fun body ->
                            let pa,pb = a.Poses[body.Id],b.Poses[body.Id]
                            Vec3.distance pa.Origin pb.Origin>1e-5 || abs(atan2 (sin(pa.Angle-pb.Angle)) (cos(pa.Angle-pb.Angle)))>1e-6))
                    if changed then Error(error "changed-walking-motion" ["A retained body's motion differs against the original clock."])
                    else
                        let ground = request.Program.Bodies |> List.find _.Grounded |> _.Id
                        let frameParts,remove = scaffold request
                        let anchors = frameParts |> List.collect (fun p ->
                            ports p |> List.choose (fun (port,point,axis) ->
                                if port.Kind=RoundHole && abs axis.Z>0.999 then Some point else None)) |> List.distinct
                        let addedParts,addedPins,derivation = ResizeArray<_>(),ResizeArray<_>(),ResizeArray<_>()
                        let mutable failure = None
                        let mutable reservation =
                            let key = Realization.json (request.Source,request.Drive,request.ObsoletePartIds,request.GroundClearance)
                            let space =
                                match spaceCache with
                                | Some cache ->
                                    match cache.TryGetValue key with
                                    | true,space -> space
                                    | _ ->
                                        let space = motionSpace request screened
                                        cache.Add(key,space)
                                        space
                                | None -> motionSpace request screened
                            match space with
                            | Ok space -> Some space
                            | Error gate -> failure<-Some gate;None
                        let baseReservation = reservation
                        if planning.IsSome && failure.IsNone then
                            let feet = request.Source.Feet |> List.collect WalkerFootChoice.contacts |> List.map _.Part |> Set.ofList
                            let retained =
                                request.Source.Bodies |> List.filter (fun body -> body.Body<>ground)
                                |> List.collect _.Parts |> List.filter (fun part ->
                                    not(remove.Contains part.Id) && not(feet.Contains part.Id) && (Catalog.gearTeeth part.Part).IsNone)
                                |> List.map _.Id |> Set.ofList
                            let hits = reservation |> Option.map (fun space -> WalkerMotionSpace.retainedGroundConflicts space retained)
                                                   |> Option.defaultValue []
                            if not hits.IsEmpty then
                                failure <- Some(error "retained-nonfoot-ground-clearance"
                                    (hits |> List.truncate 16 |> List.map (fun hit ->
                                        $"{hit.Part} / {hit.Obstacle} at input {hit.InputAngleRadians:G8} rad")))
                        let hardware = request.Targets |> List.map _.Placement
                        let conflicts owner parts =
                            WalkerMotionSpace.fixedConflicts parts hardware
                            @ (reservation |> Option.map (fun space -> WalkerMotionSpace.conflicts space owner parts) |> Option.defaultValue [])
                        let fits owner parts =
                            let cached context (part: WalkerPlacement) check =
                                progress |> Option.iter (fun report ->
                                    report {Phase="enumerating";Goal=activeGoal;Rule=activeRule
                                            Checked=checkedParts;Rejected=rejectedParts;CacheHits=cacheHits
                                            Current = $"{part.Id} ({part.Part})"})
                                let key = context,owner,part
                                match fitCache.TryGetValue key with
                                | true,accepted -> cacheHits<-cacheHits+1;accepted
                                | _ ->
                                    let accepted = check ()
                                    fitCache.Add(key,accepted)
                                    checkedParts<-checkedParts+1
                                    if not accepted then rejectedParts<-rejectedParts+1
                                    accepted
                            let accepted = parts |> List.forall (fun part ->
                                cached baseFitContext part (fun () ->
                                    WalkerMotionSpace.fitsFixed [part] hardware
                                    && (baseReservation |> Option.exists (fun space -> WalkerMotionSpace.fits space owner [part])))
                                && (bearingReservations |> List.forall (fun (context,space) ->
                                    cached context part (fun () -> WalkerMotionSpace.fits space owner [part]))))
                            progress |> Option.iter (fun report ->
                                report {Phase="enumerating";Goal=activeGoal;Rule=activeRule
                                        Checked=checkedParts;Rejected=rejectedParts;CacheHits=cacheHits
                                        Current=parts |> List.map _.Id |> String.concat ", "})
                            inspect |> Option.iter (fun report -> report (fun () ->
                                let hits =
                                    if accepted then []
                                    else
                                        (WalkerMotionSpace.fixedConflicts parts hardware |> List.truncate 4)
                                        @ (reservation |> Option.map (fun space -> WalkerMotionSpace.firstConflicts 4 space owner parts)
                                                       |> Option.defaultValue [])
                                {Goal=activeGoal;Rule=activeRule
                                 Fixed=(frameParts @ hardware @ List.ofSeq addedParts @ List.ofSeq addedPins)
                                       |> List.distinctBy _.Id |> List.map WalkerMotionSpace.partEnvelope
                                 Candidate=parts |> List.map WalkerMotionSpace.partEnvelope
                                 Reserved=reservation |> Option.map WalkerMotionSpace.envelopes |> Option.defaultValue []
                                 Conflicts=hits
                                 Checked=checkedParts;Rejected=rejectedParts;CacheHits=cacheHits}))
                            accepted
                        if failure.IsNone && not(fits ground (frameParts @ (request.Targets |> List.map _.Placement))) then
                            let conflicts = conflicts ground (frameParts @ hardware)
                            failure<-Some(error "hardware-enters-reserved-motion-space"
                                (conflicts |> List.truncate 16 |> List.map (fun c ->
                                    $"{c.Part} / {c.Obstacle} at input {c.InputAngleRadians:G8} rad")))
                        let axleRequirements =
                            if failure.IsSome then []
                            else
                                match axleWallRequirements request remove ground with
                                | Error gate -> failure<-Some gate;[]
                                | Ok requirements ->
                                    for requirement in requirements do
                                        if failure.IsNone && (spanningAxleStock requirement).IsEmpty then
                                            failure<-Some(error "unsupported-output-axle-span" (axleSpanDiagnostics requirement))
                                    requirements
                        let motor = request.Targets |> List.find (fun t -> t.Placement.Id=request.Source.MotorPart) |> _.Placement
                        let axleDomains = Dictionary<string,WalkerPlacement list>()
                        for requirement in axleRequirements do
                            if failure.IsNone then
                                activeGoal <- "axle-"+requirement.Body
                                activeRule <- "stock-axle-wall-coverage"
                                let candidates = axleStockPlacements request choose.IsSome requirement
                                let clear = candidates |> List.filter (fun axle -> fits requirement.Body [axle])
                                if requirement.Body=request.Drive.Root &&
                                   not(motorOutputAllows motor (float requirement.Minimum) (float requirement.Maximum)) then
                                    failure<-Some(error "motor-shaft-through-housing" ["Required bearing/load sockets extend past the supported motor output channel."])
                                elif clear.IsEmpty then failure<-Some(emptyAxleDomain requirement candidates conflicts)
                                else axleDomains.Add(requirement.Body,clear)
                        activeGoal <- "motor-mount"
                        activeRule <- "select-stock-motor-mount-motif"
                        let motorOptions =
                            if failure.IsSome then []
                            else motorMountOptions motor |> List.filter (fun (_,parts) -> fits ground parts)
                        let motorMounts =
                            if failure.IsSome then []
                            elif motorOptions.IsEmpty then
                                failure<-Some(error "no-motion-clear-motor-mount"
                                    ["Front-forward, front-rearward and rear-saddle motor brackets all enter reserved gait or fixed hardware envelopes."])
                                []
                            else
                                let alternatives = motorOptions |> List.map snd
                                match select "motor-mount" "select-stock-motor-mount-motif" [ground]
                                             (RankedCandidates.create (fun _ -> ()) [alternatives]) with
                                | None -> []
                                | Some index ->
                                    derivation.Add $"MotorMount -> {fst motorOptions[index]}"
                                    snd motorOptions[index]
                        let targetSockets = [
                            for target in request.Targets do
                                if target.Placement.Part="58121.dat" then
                                    for corner in motorMounts |> List.filter (fun p -> p.Id.EndsWith "-corner") do
                                        let prefix = corner.Id.Substring(0,corner.Id.Length-"-corner".Length)
                                        let mount = Vec3.add corner.Position (Rotation.apply corner.Rotation (Vec3.create 0 20 0))
                                        let pins = motorMounts |> List.filter (fun p ->
                                            p.Id.StartsWith(prefix+"-") && (Catalog.get p.Part).Connector.IsSome)
                                        let mountPin = pins |> List.find (fun p -> p.Id=prefix+"-mount-pin")
                                        let plane = 2.0*mountPin.Position.Z-mount.Z
                                        yield prefix,mount,plane,[corner],Ok pins
                                else
                                    for index,(port,socket,_) in mountPorts target.Placement |> List.indexed do
                                        let sign =
                                            if target.Placement.Id="payload-receiver" then -target.Placement.Rotation.Z.Z
                                            elif port.Position.Z<0.0 then -1.0 else 1.0
                                        let plane = socket.Z+sign*(if target.Placement.Id="payload-battery" then 40.0 else 20.0)
                                        let prefix = $"packaging-{target.Placement.Id}-{index}"
                                        yield prefix,socket,plane,[],pin (prefix+"-mount-pin") {socket with Z=plane} socket |> Result.map List.singleton
                        ]
                        let mutable occupied =
                            (request.Source.Mounts |> List.filter (fun p -> not(remove.Contains p.Id)))
                            @ (request.Source.Connections |> List.map _.Placement |> List.filter (fun p -> not(remove.Contains p.Id)))
                            @ (request.Drive.Axles |> List.map (fun (_,p) -> {p with Part="3708.dat"}))
                            @ (targetSockets |> List.collect (fun (_,_,_,_,pins) -> match pins with Ok pins -> pins | Error _ -> []))
                        let obstacles = [
                            for _,gear in request.Drive.Gears do
                                yield WalkerClearance.initialEnvelope gear
                            for body in request.Source.Bodies do
                                if body.Body<>ground && frames.Head.Poses.ContainsKey body.Body then
                                    for part in body.Parts do
                                        if not(remove.Contains part.Id) then
                                            yield WalkerClearance.sweptEnvelope screened.Frames.Head frames body.Body part
                            for connector in request.Source.Connections do
                                if not(remove.Contains connector.Placement.Id) then
                                    let hinge = request.Program.Hinges |> List.find (fun h -> h.Id=connector.Hinges.Head)
                                    let body = if hinge.A.Body=ground then hinge.B.Body else hinge.A.Body
                                    yield WalkerClearance.sweptEnvelope screened.Frames.Head frames body connector.Placement
                        ]
                        let mutable shaftObstacles = request.Drive.Axles |> List.map (fun (body,part) ->
                            body,WalkerClearance.initialEnvelope {part with Part="3708.dat"})
                        let mutable pendingSupports: (string * Vec3 * float * WalkerPlacement list * WalkerPlacement list * string list) list = []
                        let mutable supportWitnesses: Map<string,BoundedCandidates<WalkerPlacement list * WalkerPlacement list>> = Map.empty
                        let risk bodies parts =
                            let envelopes = obstacles @ (shaftObstacles |> List.choose (fun (body,envelope) ->
                                if List.contains body bodies then None else Some envelope))
                            parts |> List.sumBy (fun part ->
                                let envelope = WalkerClearance.initialEnvelope part
                                envelopes |> List.sumBy (WalkerClearance.envelopeOverlapRisk envelope))
                        let supportDomain prefix socket plane extras mounts bodies used =
                            activeGoal<-prefix
                            activeRule<-"forward-check-bounded-support-route-domain"
                            let cacheKey = Realization.json (fitContext,prefix,anchors,used,extras,mounts,
                                                            obstacles |> List.map (Option.map LDrawGeometry.rawBounds),
                                                            shaftObstacles |> List.map (fun (body,bounds) -> body,Option.map LDrawGeometry.rawBounds bounds),
                                                            bodies,socket,plane)
                            let choices () =
                                if not(fits ground (extras @ mounts)) then
                                    RankedCandidates.create (fun _ -> ()) [[]] |> RankedCandidates.bound 8 []
                                else
                                    [1;-1] |> List.map (fun side ->
                                        motionSupportCandidatesWithPruning (fun (parts,pins) -> fits ground (parts @ pins))
                                            side prefix anchors used socket plane |> RankedCandidates.ofBounded)
                                    |> RankedCandidates.merge (fun (parts,pins) ->
                                        risk bodies (parts @ pins),parts |> List.sumBy (fun p -> (Catalog.get p.Part).Ports.Length))
                                    |> RankedCandidates.bound 8 []
                            match routeCache with
                            | None -> choices ()
                            | Some cache ->
                                match cache.TryGetValue cacheKey with
                                | true,choices -> cacheHits<-cacheHits+1;choices
                                | _ ->
                                    let routes = choices ()
                                    cache.Add(cacheKey,routes)
                                    routes
                        let supportAlternatives (routes: BoundedCandidates<WalkerPlacement list * WalkerPlacement list>)
                                                (extras: WalkerPlacement list) (mounts: WalkerPlacement list) (used: WalkerPlacement list) =
                            let basic = routes |> RankedCandidates.ofBounded
                                               |> RankedCandidates.collect (fun _ -> ()) (fun (parts,pins) -> [parts @ extras @ pins @ mounts])
                            let longer =
                                basic |> RankedCandidates.collect (fun _ -> ()) (fun parts ->
                                    let short = parts |> List.filter (fun p -> p.Part="4459.dat") |> List.map _.Id
                                    (short |> List.map List.singleton) @ (if short.Length>1 then [short] else [])
                                    |> List.map (fun ids -> parts |> List.map (fun p ->
                                        if List.contains p.Id ids then {p with Part="6558.dat"} else p)))
                                |> RankedCandidates.filter (fun parts ->
                                    let pins = parts |> List.filter (fun p -> (Catalog.get p.Part).Connector.IsSome)
                                    pins |> List.forall (fun pin ->
                                        used @ pins |> List.forall (fun other ->
                                            pin.Id=other.Id || not(Catalog.shaftsOverlap pin.Part pin.Position pin.Rotation
                                                                 other.Part other.Position other.Rotation))))
                                |> RankedCandidates.bound 8 []
                            RankedCandidates.merge (fun _ -> ()) [basic;RankedCandidates.ofBounded longer]
                        let rankSupport bodies structural alternatives =
                            alternatives |> RankedCandidates.filter (fits ground) |> RankedCandidates.rank (fun parts ->
                                let beams = parts |> List.filter (fun p -> (Catalog.get p.Part).Connector.IsNone)
                                let pins = parts |> List.filter (fun p -> (Catalog.get p.Part).Connector.IsSome)
                                pins |> List.sumBy (fun p -> contactCapacityDeficit p (structural @ beams) 0),risk bodies parts)
                        let addSupport prefix socket plane extras mounts bodies =
                            if failure.IsNone && pending.IsNone then
                                activeGoal <- prefix
                                activeRule <- "stock-beam-route-outside-reserved-gait"
                                let routeFailure () =
                                    error "bounded-support-domain-empty" [prefix]
                                let routes =
                                    match choose with
                                    | None ->
                                        motionSupportCandidatesWithPruning (fun (parts,pins) -> fits ground (parts @ extras @ pins @ mounts))
                                            orientation prefix anchors (occupied @ List.ofSeq addedPins) socket plane
                                        |> RankedCandidates.ofBounded |> RankedCandidates.bound 1 []
                                        |> fun routes -> if routes.IsEmpty then Error(routeFailure ()) else Ok routes
                                    | Some _ ->
                                        let choices = supportDomain prefix socket plane extras mounts bodies (occupied @ List.ofSeq addedPins)
                                        if choices.IsEmpty then
                                            Error(error "bounded-support-domain-empty" (prefix::(addedPins |> Seq.map _.Id |> Seq.toList)))
                                        else Ok choices
                                match routes with
                                | Error gate -> failure<-Some gate
                                | Ok routes ->
                                    let alternatives =
                                        match choose with
                                        | None -> routes |> RankedCandidates.ofBounded
                                                         |> RankedCandidates.collect (fun _ -> ()) (fun (parts,pins) -> [parts @ extras @ pins @ mounts])
                                        | Some _ -> supportAlternatives routes extras mounts (occupied @ List.ofSeq addedPins)
                                    let blocked = ResizeArray<string>()
                                    let alternatives = alternatives |> RankedCandidates.filter (fun parts ->
                                        let hits = [
                                            for pin in parts |> List.filter (fun p -> (Catalog.get p.Part).Connector.IsSome) do
                                                for other in addedPins do
                                                    if Catalog.shaftsOverlap pin.Part pin.Position pin.Rotation
                                                                             other.Part other.Position other.Rotation then
                                                        yield other.Id
                                        ]
                                        blocked.AddRange hits
                                        hits.IsEmpty)
                                    let structural = frameParts @ (request.Targets |> List.map _.Placement) @ List.ofSeq addedParts
                                    let alternatives = rankSupport bodies structural alternatives
                                    let alternatives =
                                        match planning with
                                        | None -> alternatives
                                        | Some plan -> alternatives |> RankedCandidates.filter (fun parts -> plan.CheckRoute prefix parts |> Option.isNone)
                                    let alternatives =
                                        if choose.IsNone then alternatives
                                        else
                                            alternatives |> RankedCandidates.filter (fun parts ->
                                                let prospective = List.ofSeq addedPins @ (parts |> List.filter (fun p -> (Catalog.get p.Part).Connector.IsSome))
                                                pendingSupports |> List.forall (fun (next,socket,plane,extras,mounts,bodies) ->
                                                    supportCandidatesCompatible prospective supportWitnesses[next] mounts
                                                        (fun () -> supportDomain next socket plane extras mounts bodies (occupied @ prospective))))
                                    if alternatives.IsEmpty then
                                        failure<-Some(error "bounded-support-domain-empty"
                                            (prefix::((Seq.append blocked (addedPins |> Seq.map _.Id)) |> Seq.distinct |> Seq.toList)))
                                    else
                                        let first = routes |> BoundedCandidates.toList |> List.head
                                        let rule = if (fst first).Length=2 then "two-beam-covered-pin-bracket" else "multi-beam-covered-pin-bracket"
                                        match select prefix rule bodies alternatives with
                                        | None -> ()
                                        | Some index ->
                                            let pins,parts = (RankedCandidates.toList alternatives)[index] |> List.partition (fun p -> (Catalog.get p.Part).Connector.IsSome)
                                            addedParts.AddRange parts;addedPins.AddRange pins
                                            derivation.Add $"Support({prefix}) -> {rule}"
                        let gearMap = request.Drive.Gears |> List.groupBy fst |> List.map (fun (body,gears) -> body,gears |> List.map snd) |> Map.ofList
                        let bearings = axleRequirements |> List.map _.Hinge
                        let bearingChoices = ResizeArray<_>()
                        let bearingSupports = ResizeArray<_>()
                        for requirement in axleRequirements do
                            let hinge,body = requirement.Hinge,requirement.Body
                            if pending.IsSome || failure.IsSome then ()
                            else
                                let gears = requirement.Gears
                                let gear = gears.Head
                                let ownedParts,planes = requirement.OwnedParts,requirement.Planes
                                activeGoal <- "axle-"+body
                                activeRule <- "stock-axle-wall-coverage"
                                let axleChoices = [axleDomains[body]] |> RankedCandidates.create (fun axle ->
                                        let foreign =
                                            request.Source.Bodies |> List.filter (fun b -> b.Body<>body && b.Body<>ground)
                                            |> List.collect _.Parts |> List.filter (fun p -> not(remove.Contains p.Id))
                                            |> List.filter (WalkerStructural.engaged axle) |> List.length
                                        let structural = gears @ ownedParts @ frameParts @ List.ofSeq addedParts
                                                         @ (request.Targets |> List.map _.Placement)
                                        let low,high = Catalog.shaftRange axle.Part
                                        foreign,contactCapacityDeficit axle structural planes.Length,high-low)
                                if failure.IsNone then
                                    match select ("axle-"+body) "stock-axle-wall-coverage" [body]
                                                 (axleChoices |> RankedCandidates.collect (fun _ -> ()) (List.singleton >> List.singleton)) with
                                    | None -> ()
                                    | Some index ->
                                        let axle = (RankedCandidates.toList axleChoices)[index]
                                        let low,high = Catalog.shaftRange axle.Part
                                        for index,plane in List.indexed planes do
                                            if plane-10.0<axle.Position.Z+low-1e-6 || plane+10.0>axle.Position.Z+high+1e-6 then
                                                failure<-Some(error "insufficient-bearing-wall-reach" [$"Axle {body} does not cover the new bearing wall at {plane:G6}."])
                                            else bearingSupports.Add($"packaging-bearing-{body}-{index}",{gear.Position with Z=plane},plane,body,axle)
                                        if pending.IsNone then
                                            bearingChoices.Add {Group=hinge.Id;Hinges=[hinge.Id];Placement=axle}
                        if pending.IsNone && failure.IsNone then
                            let axes = bearingSupports |> Seq.map (fun (_,_,_,body,axle) -> body,axle) |> Seq.distinct |> Seq.toList
                            bearingReservations <-
                                baseReservation |> Option.map (fun space ->
                                    axes |> List.map (fun (body,axle) ->
                                        Export.sha256 (Realization.json (baseFitContext,body,axle)),
                                        WalkerMotionSpace.bearingAxisSpace space body axle))
                                |> Option.defaultValue []
                            reservation <- reservation |> Option.map (fun space ->
                                axes |> List.fold (fun current (body,axle) -> WalkerMotionSpace.addBearingAxis current body axle) space)
                            fitContext <- Export.sha256 (Realization.json (fitContext,axes))
                            occupied <- (request.Source.Mounts |> List.filter (fun p -> not(remove.Contains p.Id)))
                                        @ (request.Source.Connections |> List.map _.Placement |> List.filter (fun p -> not(remove.Contains p.Id)))
                                        @ (axes |> List.map snd)
                                        @ (targetSockets |> List.collect (fun (_,_,_,_,pins) -> match pins with Ok pins -> pins | Error _ -> []))
                            shaftObstacles <- axes |> List.map (fun (body,axle) -> body,WalkerClearance.initialEnvelope axle)
                            let domains =
                                (targetSockets |> List.choose (fun (prefix,socket,plane,extras,mounts) ->
                                    match mounts with
                                    | Error gate -> failure<-Some gate;None
                                    | Ok mounts -> Some(prefix,socket,plane,extras,mounts,[ground])))
                                @ (bearingSupports |> Seq.map (fun (prefix,socket,plane,body,_) ->
                                    prefix,socket,plane,[],[],[body;ground]) |> Seq.toList)
                            let ordered =
                                if choose.IsNone then domains
                                else
                                    let ranked = ResizeArray<_>()
                                    for index,((prefix,socket,plane,extras,mounts,bodies) as domain) in List.indexed domains do
                                        if failure.IsNone then
                                            let routes = supportDomain prefix socket plane extras mounts bodies occupied
                                            if routes.IsEmpty then
                                                failure<-Some(error "bounded-support-domain-empty" [prefix])
                                            else
                                                supportWitnesses <- supportWitnesses.Add(prefix,routes)
                                                ranked.Add(routes.Count,index,domain)
                                    ranked |> Seq.sortBy (fun (size,index,_) -> size,index)
                                           |> Seq.map (fun (_,_,domain) -> domain) |> Seq.toList
                            pendingSupports <- ordered
                            if failure.IsNone then
                                planning |> Option.iter (fun plan ->
                                    let key = Export.sha256(Realization.json(fitContext,motorMounts,ordered))
                                    let problem =
                                        match plan.Cache.TryGetValue key with
                                        | true,problem -> problem
                                        | _ ->
                                            let domains = ordered |> List.map (fun (prefix,socket,plane,extras,mounts,bodies) ->
                                                let alternatives = supportAlternatives supportWitnesses[prefix] extras mounts occupied
                                                                   |> rankSupport bodies (frameParts @ hardware)
                                                {Goal=prefix;Socket=socket;Plane=plane;Bodies=bodies;Alternatives=RankedCandidates.toList alternatives})
                                            let problem = supportProblem plan.Scope frameParts occupied domains
                                            let rejected = domains |> List.collect (fun domain ->
                                                domain.Alternatives |> List.distinct |> List.choose (fun parts ->
                                                    plan.CheckRoute domain.Goal parts |> Option.map (fun gate ->
                                                        domain.Goal,Export.sha256(Realization.json parts),gate)))
                                            let problem = {problem with Id=Export.sha256(Realization.json(problem.Id,rejected));Rejections=rejected}
                                            plan.Cache.Add(key,problem)
                                            problem
                                    plan.Select problem |> ignore)
                            for prefix,socket,plane,extras,mounts,bodies in ordered do
                                pendingSupports <- pendingSupports.Tail
                                addSupport prefix socket plane extras mounts bodies
                        match pending,failure with
                        | Some key,_ -> Error(error "construction-incomplete" [key])
                        | _,Some gate -> Error gate
                        | None,None ->
                            let bearingIds = bearings |> List.map _.Id |> Set.ofList
                            let bodies = request.Program.Bodies |> List.map (fun body ->
                                let inherited = request.Source.Bodies |> List.tryFind (fun b -> b.Body=body.Id)
                                let parts =
                                    if body.Grounded then frameParts @ (request.Targets |> List.map _.Placement) @ List.ofSeq addedParts
                                    else
                                        (inherited |> Option.map _.Parts |> Option.defaultValue [] |> List.filter (fun p -> not(remove.Contains p.Id)))
                                        @ (gearMap |> Map.tryFind body.Id |> Option.defaultValue [])
                                {Body=body.Id;Parts=parts})
                            let genome = {request.Source with MechanismId=screened.MechanismId;Bodies=bodies
                                                              Speed=request.Source.Speed*request.Drive.MotorClockScale
                                                              Connections=(request.Source.Connections |> List.filter (fun c ->
                                                                  not(remove.Contains c.Placement.Id) && not(c.Hinges |> List.exists bearingIds.Contains)))
                                                                          @ List.ofSeq bearingChoices
                                                              Mounts=(request.Source.Mounts |> List.filter (fun p -> not(remove.Contains p.Id))) @ List.ofSeq addedPins}
                            match WalkerRealization.compile screened genome with
                            | Error gate -> Error gate
                            | Ok realized ->
                                let geometry = Realization.screenAssemblyGeometry screened realized.Assembly
                                let ground = groundConflicts request screened realized.Genome
                                if not ground.IsEmpty then
                                    Error(error "planned-nonfoot-ground-clearance"
                                        (ground |> List.truncate 16 |> List.map (fun c ->
                                            $"{c.Part} / {c.Obstacle} at input {c.InputAngleRadians:G8} rad")))
                                elif geometry.Outcome="reject" then Error geometry
                                else
                                    let clearance =
                                        if choose.IsSome then WalkerClearance.evaluateFrames screened frames realized.Genome 0
                                        else WalkerClearance.inspect screened realized.Genome |> snd
                                    Ok {WitnessScreened=screened;WitnessRealized=realized
                                        WitnessAddedPartIds=(List.ofSeq addedParts @ List.ofSeq addedPins
                                                      @ (request.Drive.Gears |> List.map snd)
                                                      @ (List.ofSeq bearingChoices |> List.map _.Placement) |> List.map _.Id)
                                        WitnessRetainedFramePartIds=frameParts |> List.map _.Id;WitnessRemovedPartIds=Set.toList remove
                                        WitnessDerivation=["Assembly -> RetainedGroundAnchors + TargetMounts + DriveBearings + WalkingLinks"]
                                                   @ List.ofSeq derivation
                                        WitnessClearance=clearance})

    let internal replayProgressObserved progress inspect request cachedMotion routeCache spaceCache fitCache choose =
        build 1 request (Some cachedMotion) (Some routeCache) (Some spaceCache) (Some fitCache) (Some choose) inspect progress None

    let internal replayObserved inspect request cachedMotion routeCache spaceCache fitCache choose =
        replayProgressObserved None inspect request cachedMotion routeCache spaceCache fitCache choose

    let internal replayPlannedProgressObserved planning progress inspect request cachedMotion routeCache spaceCache fitCache choose =
        build 1 request (Some cachedMotion) (Some routeCache) (Some spaceCache) (Some fitCache) (Some choose) inspect progress (Some planning)

    let internal replayPlannedObserved planning inspect request cachedMotion routeCache spaceCache fitCache choose =
        replayPlannedProgressObserved planning None inspect request cachedMotion routeCache spaceCache fitCache choose

    let internal replay request cachedMotion routeCache spaceCache fitCache choose =
        replayObserved None request cachedMotion routeCache spaceCache fitCache choose

    let private construct orientation request = build orientation request None None None None None None None None

    let realize request limit =
        if limit<1 || limit>maximumAttempts then invalidArg "limit" "Packaging realization permits one or two support orientations."
        [for orientation in [1;-1] |> List.truncate limit ->
            match construct orientation request with
            | Ok construction ->
                {Orientation=orientation;Construction=Some construction
                 Gates=[{Gate="packaging-realization";Outcome="pass";Code="bounded-target-supports-and-drive-bearings"
                         Diagnostics=["Complete compiler-accepted assembly; exact reconstruction and load checks remain mandatory."]}]}
            | Error gate -> {Orientation=orientation;Construction=None;Gates=[gate]}]

    let private repairedRealizations (request: WalkerPackagingRequest) (screened: ScreenedMotion)
                                     (parent: RealizedWalker) (feedback: WalkerConstructionFeedback) limit =
        if limit<1 || limit>32 then invalidArg "limit" "Packaging repair permits one to 32 construction alternatives."
        let parts = parent.Assembly.Parts |> List.map _.Id |> Set.ofList
        if feedback.Parts.IsEmpty || feedback.Parts |> List.exists (parts.Contains >> not) then
            invalidArg "feedback" "Repair feedback must identify existing assembly parts."
        let choices = WalkerConstruction.repairs screened parent.Genome feedback limit
        let targetFits (genome: WalkerGenome) =
            let all = genome.Bodies |> List.collect _.Parts |> List.map (fun p -> p.Id,p) |> Map.ofList
            request.Targets |> List.forall (fun target ->
                match all |> Map.tryFind target.Placement.Id with
                | None -> false
                | Some part ->
                    let delta = Vec3.subtract part.Position target.Placement.Position
                    part.Part=target.Placement.Part && part.Rotation=target.Placement.Rotation
                    && abs delta.X<=target.ToleranceLdu.X+1e-6 && abs delta.Y<=target.ToleranceLdu.Y+1e-6
                    && abs delta.Z<=target.ToleranceLdu.Z+1e-6)
        choices |> List.filter (fun choice -> targetFits choice.Genome)
        |> List.choose (fun choice ->
            match WalkerRealization.compile screened choice.Genome with
            | Error _ -> None
            | Ok realized ->
                let geometry = Realization.screenAssemblyGeometry screened realized.Assembly
                if geometry.Outcome="reject" || not((groundConflicts request screened realized.Genome).IsEmpty) then None
                else
                    let _,clearance = WalkerClearance.inspect screened realized.Genome
                    Some(realized,clearance,choice.Motif))

    let repair request (construction: WalkerPackagingConstruction) feedback limit =
        repairedRealizations request construction.Screened construction.Realized feedback limit
        |> List.map (fun (realized,clearance,motif) ->
            {construction with WitnessRealized=realized;WitnessClearance=clearance
                               WitnessDerivation=construction.Derivation @ [$"Feedback({feedback.Kind}) -> {motif}"]})

    let repairExported (request: WalkerPackagingRequest) genome feedback limit =
        validate request |> Result.defaultWith (Realization.json >> invalidArg "request")
        let screened = Realization.screen request.Program 72 |> Result.defaultWith (Realization.json >> invalidArg "request")
        let parent = WalkerRealization.compile screened genome |> Result.defaultWith (Realization.json >> invalidArg "parent")
        let sourceParts =
            (request.Source.Bodies |> List.collect _.Parts) @ request.Source.Mounts
            @ (request.Source.Connections |> List.map _.Placement)
            |> List.map _.Id |> Set.ofList
        let frame,_ = scaffold request
        repairedRealizations request screened parent feedback limit
        |> List.map (fun (realized,clearance,motif) ->
            let parts = realized.Assembly.Parts |> List.map _.Id |> Set.ofList
            {WitnessScreened=screened;WitnessRealized=realized;WitnessClearance=clearance
             WitnessAddedPartIds=Set.difference parts sourceParts |> Set.toList
             WitnessRemovedPartIds=Set.difference sourceParts parts |> Set.toList
             WitnessRetainedFramePartIds=frame |> List.map _.Id |> List.filter parts.Contains
             WitnessDerivation=[$"ExportedRepairParent({parent.AssemblyId})";$"Feedback({feedback.Kind}) -> {motif}"]})
