namespace LegoWalkers

open System
open System.Collections.Generic

module WalkerConstructionTheory =
    let version = "walker-construction-theory-v45"
    let familyStatesPerSlice = 16
    let familyKinds =
        ["motor-shaft-and-facing";"joint-axial-stack";"link-and-connector-realization";"component-placement"
         "required-drive-geometry";"socket-preserving-scaffold";"motor-mount-motif"]

    type private Alternative<'a> = {
        Key: string
        Parts: WalkerPlacement list
        Bodies: string list
        Cost: float
        Value: 'a
        Introduces: ConstructionGoal list
        Bonds: ConstructionBond list
    }

    let private goal id kind subject requires external =
        {Id=id;Kind=kind;Subject=subject;Requires=requires;External=external}

    let private identity value = Export.sha256 (Realization.json value)

    let scope request oracleScope =
        if String.IsNullOrWhiteSpace oracleScope then invalidArg "oracleScope" "A frozen external oracle scope is required."
        identity (version,ConstructionSearch.version,WalkerPackaging.version,request,oracleScope)

    let private productionChoices (goal: ConstructionGoal) rule (alternatives: Alternative<'a> list) =
        alternatives |> List.map (fun alternative ->
            {Step={Goal=goal.Id;Rule=rule;Choice=alternative.Key;Dependencies=goal.Requires
                   Parts=alternative.Parts |> List.map _.Id;Bodies=alternative.Bodies;Cost=alternative.Cost
                   Introduced=alternative.Introduces |> List.map _.Id;Bonds=alternative.Bonds}
             Introduces=alternative.Introduces})
    let private resolve (proof: ConstructionProof) (goal: ConstructionGoal) rule (alternatives: Alternative<'a> list) =
        let choices = productionChoices goal rule alternatives
        match proof.Steps |> List.tryFind (fun s -> s.Goal=goal.Id) with
        | None -> Error(Branch(goal.Id,choices))
        | Some step ->
            let index = choices |> List.tryFindIndex (fun c -> c.Step=step)
            match index with
            | Some index ->
                for introduced in alternatives[index].Introduces do
                    if not(List.contains introduced proof.Goals) then
                        invalidArg "checkpoint" "An introduced obligation differs from its production."
                Ok alternatives[index].Value
            | None -> invalidArg "checkpoint" $"Production {goal.Id}/{step.Choice} cannot be replayed from these immutable inputs."

    let private detailGoals (request: WalkerPackagingRequest) =
        let ground = request.Program.Bodies |> List.find _.Grounded |> _.Id
        let driven = request.Drive.Gears |> List.map fst |> Set.ofList
        let supports = [
            for target in request.Targets do
                let sockets = Catalog.mountPorts target.Placement.Part
                for index,_ in List.indexed sockets do
                    yield $"packaging-{target.Placement.Id}-{index}",[ground]
            for hinge in request.Program.Hinges do
                let body = if hinge.A.Body=ground then hinge.B.Body else hinge.A.Body
                if (hinge.A.Body=ground || hinge.B.Body=ground) && driven.Contains body then
                    yield "axle-"+body,[body]
                    let gears = request.Drive.Gears |> List.filter (fun (b,_) -> b=body) |> List.map snd
                    let planes = WalkerPackaging.driveBearingPlanes request body gears
                    for index in 0..planes.Length-1 do
                        yield $"packaging-bearing-{body}-{index}",[body;ground]
        ]
        let axleGoals = supports |> List.map fst |> List.filter (fun id -> id.StartsWith "axle-")
        let details = supports |> List.map (fun (id,bodies) ->
            let axle = id.StartsWith "axle-"
            let requirements =
                if axle then ["walking";"drive";"targets";"motor-mount"]
                else ["frame";"walking";"targets";"drive";"motor-mount"]
                     @ axleGoals
            goal id (if axle then "axle-stock" else "mount-and-bearing") (String.concat "," bodies) requirements false)
        let brackets = details |> List.filter (fun g -> g.Kind="mount-and-bearing")
        let bondGoals = brackets |> List.map (fun bracket ->
            goal ("bonds-"+bracket.Id) "rigid-port-bonds" bracket.Id ["frame";"targets";bracket.Id] false)
        let beamGoals = brackets |> List.collect (fun bracket ->
            let corners =
                if bracket.Id.StartsWith($"packaging-{request.Source.MotorPart}-") then ["-corner"] else []
            ["-anchor-beam";"-socket-beam"] @ corners |> List.map (fun suffix ->
                goal ("rigid-path-"+bracket.Id+suffix) "rigid-path-to-frame" (bracket.Id+suffix)
                     ["frame";"bonds-"+bracket.Id] false))
        let targetGoals = request.Targets |> List.map (fun target ->
            let mounts = brackets |> List.filter (fun bracket -> bracket.Id.StartsWith($"packaging-{target.Placement.Id}-"))
            goal ("rigid-path-"+target.Placement.Id) "rigid-path-to-frame" target.Placement.Id
                 ("frame"::(mounts |> List.map (fun g -> "bonds-"+g.Id))) false)
        let _,removed = WalkerPackaging.scaffold request
        let bearingIds = request.Program.Hinges |> List.filter (fun hinge ->
            (hinge.A.Body=ground && driven.Contains hinge.B.Body) ||
            (hinge.B.Body=ground && driven.Contains hinge.A.Body)) |> List.map _.Id |> Set.ofList
        let physical = ["frame";"walking";"targets";"drive"] @ (details |> List.map _.Id)
        let preservation =
            request.Source.Connections |> List.filter (fun pivot ->
                not(removed.Contains pivot.Placement.Id) && not(pivot.Hinges |> List.exists bearingIds.Contains))
            |> List.map (fun pivot ->
                goal ("preserve-"+pivot.Placement.Id) "exact-joint-preservation" pivot.Placement.Id physical true)
        goal "motor-mount" "motor-mount-motif" request.Source.MotorPart ["frame";"walking";"targets";"drive"] false
        :: details @ bondGoals @ beamGoals @ targetGoals
        @ preservation
        @ [goal "library-connectivity" "exact-rigid-connectivity" ground
                ((beamGoals @ targetGoals) |> List.map _.Id) true]

    let private reachable (roots: Set<PartId>) (bonds: ConstructionBond list) =
        let mutable connected = roots
        let mutable changed = true
        while changed do
            let next = bonds |> List.fold (fun known bond ->
                let a,b = PartId.ofString bond.PartA,PartId.ofString bond.PartB
                if Set.contains a known || Set.contains b known then
                    known |> Set.add a |> Set.add b
                else known) connected
            changed <- next<>connected
            connected <- next
        connected

    let private additionalBeamGoals prefix ids =
        ids |> List.filter (fun (id: string) -> id.StartsWith(prefix+"-bridge-beam-"))
        |> List.map (fun id -> goal ("rigid-path-"+id) "rigid-path-to-frame" id ["frame";"bonds-"+prefix] false)

    let bracketBonds prefix (parts: WalkerPlacement list) (frame: WalkerPlacement list) (targets: WalkerPlacement list) =
        let socketBeam =
            [5;4;3] |> List.tryFind (fun count -> parts |> List.exists (fun p -> p.Id=prefix + $"-bridge-beam-{count}"))
            |> Option.map (fun count -> prefix + $"-bridge-beam-{count}")
            |> Option.defaultValue (prefix+"-socket-beam")
        parts |> List.filter (fun pin -> (Catalog.get pin.Part).Connector=Some FrictionPin)
        |> List.collect (fun pin ->
            let endpoints =
                if pin.Id=prefix+"-anchor-pin" then
                    frame,parts |> List.filter (fun p -> p.Id=prefix+"-anchor-beam")
                elif pin.Id=prefix+"-elbow-pin" then
                    parts |> List.filter (fun p -> p.Id=prefix+"-anchor-beam"),
                    parts |> List.filter (fun p -> p.Id=prefix+"-socket-beam")
                elif pin.Id=prefix+"-mount-pin" then
                    parts |> List.filter (fun p -> p.Id=socketBeam),
                    (if parts |> List.exists (fun p -> p.Id=prefix+"-corner") then
                         parts |> List.filter (fun p -> p.Id=prefix+"-corner")
                     else targets |> List.filter (fun p -> prefix.StartsWith($"packaging-{p.Id}-")))
                elif pin.Id=prefix+"-side-pin" then
                    parts |> List.filter (fun p -> p.Id=prefix+"-corner"),
                    targets |> List.filter (fun p -> prefix.StartsWith($"packaging-{p.Id}-"))
                elif pin.Id.StartsWith(prefix+"-bridge-pin-") then
                    let count = [3..5] |> List.find (fun count -> pin.Id=prefix + $"-bridge-pin-{count}")
                    let previous = if count=3 then prefix+"-socket-beam" else prefix + $"-bridge-beam-{count-1}"
                    parts |> List.filter (fun p -> p.Id=previous),
                    parts |> List.filter (fun p -> p.Id=prefix + $"-bridge-beam-{count}")
                else invalidArg "bracket" $"Unknown rigid pin role {pin.Id}."
            let engaged structural = structural |> List.choose (fun part ->
                WalkerStructural.engagedPorts pin part |> List.tryHead
                |> Option.map (fun (port,point) -> part,point,Rotation.apply part.Rotation port.Axis))
            match engaged (fst endpoints),engaged (snd endpoints) with
            | (a,pointA,axisA)::_,(b,pointB,axisB)::_ ->
                [{Connector=pin.Id;PartA=a.Id;PositionA=pointA;AxisA=axisA
                  PartB=b.Id;PositionB=pointB;AxisB=axisB}]
            | _ -> [])

    let supportRouteGate prefix parts frame targets =
        let bonds = bracketBonds prefix parts frame targets
        let unsupported = parts |> List.filter (fun pin ->
            (Catalog.get pin.Part).Connector=Some FrictionPin && not(bonds |> List.exists (fun bond -> bond.Connector=pin.Id)))
        if not unsupported.IsEmpty then
            Some {Gate="construction-connectivity";Outcome="reject";Code="unproved-rigid-pin-bond";Diagnostics=unsupported |> List.map _.Id}
        else
            let connected = reachable (frame |> List.map (_.Id >> PartId.ofString) |> Set.ofList) bonds
            let missing = parts |> List.filter (fun part -> (Catalog.get part.Part).Connector.IsNone && not(connected.Contains (PartId.ofString part.Id)))
            if missing.IsEmpty then None
            else Some {Gate="construction-connectivity";Outcome="reject";Code="unproved-rigid-path";Diagnostics=missing |> List.map _.Id}

    let private goals (request: WalkerPackagingRequest) =
        let ground = request.Program.Bodies |> List.find _.Grounded |> _.Id
        [goal "motor-layout" "motor-shaft-and-facing" "same signed-rate shafts and axial facing" [] false
         goal "axial-stack" "joint-axial-stack" "leg layers, crank layers and drive stack" ["motor-layout"] false
         goal "walking" "link-and-connector-realization" "retained walking mechanism" ["axial-stack"] false
         goal "targets" "component-placement" "battery,receiver,motor" ["walking"] false
         goal "drive" "required-drive-geometry" request.Drive.Root ["targets"] false
         goal "frame" "socket-preserving-scaffold" ground ["drive"] false
        ]
        @ [goal "oracle" "exact-reconstruction-mass-collision-load" "complete assembly" [] true]

    let private driveOptionsAtPlanes extraPlanes (request: WalkerPackagingRequest) =
        let obsolete = Set.ofList request.ObsoletePartIds
        let outputPlanes = request.Drive.Gears |> List.choose (fun (body,gear) ->
            let parts = request.Source.Bodies |> List.tryFind (fun b -> b.Body=body) |> Option.map _.Parts |> Option.defaultValue []
            let sockets = parts |> List.filter (fun p -> not(obsolete.Contains p.Id)) |> List.collect (fun p ->
                (Catalog.get p.Part).Ports |> List.choose (fun port ->
                    let point = Vec3.add p.Position (Rotation.apply p.Rotation port.Position)
                    let axis = Rotation.apply p.Rotation port.Axis
                    if port.Kind=AxleHole && abs axis.Z>0.999
                       && abs(point.X-gear.Position.X)<1e-5 && abs(point.Y-gear.Position.Y)<1e-5 then Some point.Z else None))
            if body=request.Drive.Root || sockets.IsEmpty then None
            else Some(body,(List.average sockets)+40.0)) |> Map.ofList
        let rootPlane = request.Drive.Gears |> List.find (fun (body,_) -> body=request.Drive.Root) |> snd |> _.Position.Z
        let route outputPlanes fallbackPlane =
            let edges = request.Program.Transmissions |> List.map (fun edge ->
                let plane =
                    if edge.Input=request.Drive.Root || edge.Output=request.Drive.Root then rootPlane
                    else Map.tryFind edge.Input outputPlanes |> Option.orElseWith (fun () -> Map.tryFind edge.Output outputPlanes)
                         |> Option.defaultValue fallbackPlane
                edge,plane)
            let gears = request.Drive.Gears |> List.collect (fun (body,gear) ->
                let planes = edges |> List.choose (fun (edge,plane) ->
                    if edge.Input=body || edge.Output=body then Some plane else None) |> List.distinct |> List.sort
                planes |> List.mapi (fun index plane ->
                    let part =
                        if body<>request.Drive.Root && abs(abs request.Drive.MotorClockScale-5.0)<1e-9
                           && (request.Program.Transmissions |> List.exists (fun edge ->
                               edge.Input=request.Drive.Root && edge.Output=body))
                        then if abs(plane-rootPlane)<1e-6 then "3649.dat" else "3648b.dat"
                        else gear.Part
                    body,{gear with Id=(if index=0 then gear.Id else gear.Id+"-compound")
                                    Part=part;Position={gear.Position with Z=plane}}))
            {request with Drive={request.Drive with Gears=gears;InternalCompoundBearings=false}}
        let profiles = outputPlanes::(extraPlanes |> List.map (fun plane -> outputPlanes |> Map.map (fun _ _ -> plane)))
        let alternatives =
            profiles |> List.collect (fun profile ->
                rootPlane::(profile |> Map.toList |> List.map snd |> List.distinct |> List.sort)
                |> List.map (route profile))
            |> List.distinctBy (fun route -> identity route.Drive)
            |> List.filter (fun route -> route.Drive.Gears<>request.Drive.Gears && not route.Drive.Gears.IsEmpty)
        let interior = alternatives |> List.choose (fun route ->
            let groups = route.Drive.Gears |> List.groupBy fst |> List.map (fun (_,gears) -> gears |> List.map snd)
            let allowed =
                (groups |> List.exists (fun gears -> gears.Length=2)) &&
                (groups |> List.forall (fun gears ->
                    gears.Length<>2 || abs(gears[0].Position.Z-gears[1].Position.Z)>=WalkerPackaging.minimumBearingSpan gears[0] gears[1]-1e-6))
            if allowed then Some {route with Drive={route.Drive with InternalCompoundBearings=true}} else None)
        let retainedPins = request.Source.Connections |> List.map _.Placement |> List.filter (fun p -> not(obsolete.Contains p.Id))
        request::(interior @ alternatives)
        |> List.filter (fun route ->
            route.Program.Transmissions |> List.forall (fun edge ->
                [for bodyA,a in route.Drive.Gears do
                    for bodyB,b in route.Drive.Gears do
                        if bodyA=edge.Input && bodyB=edge.Output
                           && Catalog.matchesSpurMesh edge.Ratio a.Part a.Position b.Part b.Position then
                            yield a,b] |> List.length = 1))
        |> List.sortBy (fun route ->
            route.Drive.Gears |> List.sumBy (fun (_,gear) ->
                retainedPins |> List.sumBy (WalkerClearance.initialOverlapRisk gear)),
            not route.Drive.InternalCompoundBearings)
        |> fun routes ->
            if request.Drive.Gears |> List.countBy fst |> List.exists (fun (_,count) -> count>1) then [request]
            else routes

    let driveOptions request = driveOptionsAtPlanes [] request

    let withMotorReduction reduction (request: WalkerPackagingRequest) =
        if reduction=1 then request
        elif reduction<>5 then invalidArg "reduction" "Only unit drive or the supported 8T-to-40T 5:1 root reduction is available."
        else
            let edge = request.Program.Transmissions |> List.filter (fun edge -> edge.Input=request.Drive.Root) |> List.exactlyOne
            let root = request.Drive.Gears |> List.find (fun (body,_) -> body=edge.Input) |> snd
            let output = request.Drive.Gears |> List.find (fun (body,_) -> body=edge.Output) |> snd
            let delta = Vec3.subtract root.Position output.Position
            if abs(sqrt(delta.X*delta.X+delta.Y*delta.Y)-60.0)>1e-6
               || Catalog.gearTeeth root.Part<>Some 24 || Catalog.gearTeeth output.Part<>Some 24
               || abs(abs edge.Ratio-1.0)>1e-9 || abs(abs request.Drive.MotorClockScale-1.0)>1e-9 then
                invalidArg "request" "5:1 reduction requires an unchanged 24T root mesh at 60 LDU spacing."
            let screened = Realization.screen request.Program 72 |> Result.defaultWith (Realization.json >> invalidArg "program")
            let ratio = edge.Ratio/5.0
            let phase = screened.Frames.Head.Poses[edge.Output].Angle-ratio*screened.Frames.Head.Poses[edge.Input].Angle
            let transmissions = request.Program.Transmissions |> List.map (fun t ->
                if t=edge then {t with Ratio=ratio;Phase=phase} else t)
            let program = {request.Program with Transmissions=transmissions}
            let plane = root.Position.Z+80.0
            let gears = request.Drive.Gears |> List.map (fun (body,gear) ->
                if body=edge.Input then body,{gear with Part="3647.dat";Position={gear.Position with Z=plane}}
                elif body=edge.Output then body,{gear with Part="3649.dat";Position={gear.Position with Z=plane}}
                else body,gear)
            {request with Program=program;Drive={request.Drive with Gears=gears;MotorClockScale=request.Drive.MotorClockScale*5.0}}

    let targetOptions (request: WalkerPackagingRequest) =
        let motor = request.Targets |> List.find (fun t -> t.Placement.Id=request.Source.MotorPart)
        let envelope = WalkerMotionSpace.partEnvelope motor.Placement
        let center = request.Source.Feet |> List.averageBy _.Depth
        let centered = center-(envelope.Low.Z+envelope.High.Z)/2.0
        let gears = (request.Drive.Gears |> List.map snd)
                    @ (driveOptions request |> List.collect (fun route -> route.Drive.Gears |> List.map snd))
                    |> List.distinct
        let shifted =
            (Vec3.create 0 0 centered)::([-80.0;-60.0;-40.0;-20.0;20.0;40.0;60.0;80.0]
                |> List.map (fun setback -> Vec3.scale setback motor.Placement.Rotation.Z))
            |> List.choose (fun delta ->
                if abs delta.X<=motor.ToleranceLdu.X && abs delta.Y<=motor.ToleranceLdu.Y && abs delta.Z<=motor.ToleranceLdu.Z then
                    Some(request.Targets |> List.map (fun target ->
                        if target.Placement.Id=motor.Placement.Id then
                            {target with Placement={target.Placement with Position=Vec3.add target.Placement.Position delta}}
                        else target))
                else None)
        let rank targets =
            let placed = targets |> List.find (fun t -> t.Placement.Id=motor.Placement.Id) |> _.Placement
            let bounds = WalkerMotionSpace.partEnvelope placed
            abs((bounds.Low.Z+bounds.High.Z)/2.0-center),
            gears |> List.sumBy (WalkerClearance.initialOverlapRisk placed),
            gears |> List.sumBy (fun gear ->
                max 0.0 (30.0-abs(WalkerPackaging.motorSupportPlane placed-gear.Position.Z))),
            Vec3.distance placed.Position motor.Placement.Position
        RankedCandidates.create rank [[request.Targets];shifted]
        |> RankedCandidates.bound 9 [request.Targets]
        |> BoundedCandidates.toList

    let motorDriveCandidates (request: WalkerPackagingRequest) =
        let motor = request.Targets |> List.find (fun t -> t.Placement.Id=request.Source.MotorPart) |> _.Placement
        let envelope = WalkerMotionSpace.partEnvelope motor
        let root = request.Drive.Gears |> List.find (fun (body,_) -> body=request.Drive.Root) |> snd
        let original = request.Source.Bodies |> List.collect _.Parts |> List.find (fun p -> p.Id=motor.Id)
        let compound = request.Drive.Gears |> List.countBy fst |> List.exists (fun (_,count) -> count>1)
        let legacy = driveOptions request
        let routes =
            if compound then legacy
            else
                [root.Position.Z;root.Position.Z+motor.Position.Z-original.Position.Z
                 motor.Position.Z-40.0*motor.Rotation.Z.Z;motor.Position.Z-80.0*motor.Rotation.Z.Z]
                |> List.distinct |> List.collect (fun plane ->
                    let gears = request.Drive.Gears |> List.map (fun (body,gear) ->
                        if body=request.Drive.Root then body,{gear with Position={gear.Position with Z=plane}}
                        else body,gear)
                    driveOptionsAtPlanes [plane;envelope.Low.Z-40.0;envelope.High.Z+40.0]
                        {request with Drive={request.Drive with Gears=gears}})
        routes
        |> List.distinctBy (fun route -> identity route.Drive)
        |> List.filter (fun route ->
            let gears = route.Drive.Gears |> List.filter (fun (body,_) -> body=route.Drive.Root) |> List.map snd
            let walls = (gears |> List.collect (fun gear -> [gear.Position.Z-10.0;gear.Position.Z+10.0]))
                        @ (WalkerPackaging.driveBearingPlanes route route.Drive.Root gears
                           |> List.collect (fun plane -> [plane-10.0;plane+10.0]))
            abs(motor.Position.X-root.Position.X)<1e-6 && abs(motor.Position.Y-root.Position.Y)<1e-6
            && WalkerPackaging.motorOutputAllows motor (List.min walls) (List.max walls)
            && WalkerMotionSpace.fitsFixed [motor] (route.Drive.Gears |> List.map snd))
        |> fun candidates ->
            RankedCandidates.createBy (fun route -> identity route.Drive) (fun route ->
                // Prefer reachable load/bearing walls before preserving a legacy gear route.
                let unreachable,overlaps,span = WalkerPackaging.axialStackScore route
                unreachable,overlaps,
                not(legacy |> List.exists (fun original -> original.Drive=route.Drive)),
                route.Drive.Gears |> List.sumBy (fun (_,gear) -> WalkerClearance.initialOverlapRisk motor gear),
                abs((route.Drive.Gears |> List.find (fun (body,_) -> body=route.Drive.Root) |> snd).Position.Z-root.Position.Z),
                span)
                [candidates]

    let motorDriveOptions request = motorDriveCandidates request |> RankedCandidates.toList

    let private placedMasses (request: WalkerPackagingRequest) (targets: WalkerComponentTarget list) =
        request.Balance |> Option.map (fun model ->
            // Preserve the previous List.find first-match behavior at the DTO boundary.
            let originals = request.Source.Bodies |> List.collect _.Parts
                            |> List.rev |> List.map (fun p -> PartId.ofString p.Id,p) |> Map.ofList
            let selectedParts = targets |> List.rev |> List.map (fun t -> PartId.ofString t.Placement.Id,t.Placement) |> Map.ofList
            model.Components |> List.map (fun mass ->
                let original = originals[PartId.ofString mass.Part]
                let selected = selectedParts[PartId.ofString mass.Part]
                let before : RigidTransform<PartSpace, InstanceSpace> =
                    RigidTransform.create (LDrawGeometry.point original.Position) original.Rotation
                let after : RigidTransform<PartSpace, InstanceSpace> =
                    RigidTransform.create (LDrawGeometry.point selected.Position) selected.Rotation
                let center = LDrawGeometry.point mass.CenterLdu |> RigidTransform.inversePoint before
                             |> RigidTransform.transformPoint after |> LDrawGeometry.rawPoint
                {mass with CenterLdu=center}))

    let estimatedCenter (request: WalkerPackagingRequest) (targets: WalkerComponentTarget list) =
        request.Balance |> Option.map (fun model ->
            List.zip model.Components (placedMasses request targets |> Option.get)
            |> List.fold (fun center (before,after) ->
                Point3.translate center (Displacement3.scale (before.MassKg/model.TotalMassKg)
                    (Point3.difference (LDrawGeometry.point after.CenterLdu) (LDrawGeometry.point before.CenterLdu))))
                (LDrawGeometry.point model.CenterOfMassLdu : Point3<InstanceSpace>)
            |> LDrawGeometry.rawPoint)

    let balanceScore request targets =
        match request.Balance,estimatedCenter request targets with
        | Some model,Some center ->
            let delta : Displacement3<InstanceSpace> =
                Point3.difference (LDrawGeometry.point center) (LDrawGeometry.point model.SupportCenterLdu)
            let x = Displacement3.x delta/(model.SupportHalfSpanLdu.X*1.0<ldu>)
            let z = Displacement3.z delta/(model.SupportHalfSpanLdu.Z*1.0<ldu>)
            x*x+z*z
        | _ -> 0.0

    let inertiaScore request targets =
        match request.Balance,estimatedCenter request targets,placedMasses request targets with
        | Some model,Some center,Some masses ->
            // Normalized horizontal point-mass inertia, not a complete mesh inertia tensor.
            masses |> List.sumBy (fun mass ->
                let delta : Displacement3<InstanceSpace> =
                    Point3.difference (LDrawGeometry.point mass.CenterLdu) (LDrawGeometry.point center)
                let x = Displacement3.x delta/(model.SupportHalfSpanLdu.X*1.0<ldu>)
                let z = Displacement3.z delta/(model.SupportHalfSpanLdu.Z*1.0<ldu>)
                mass.MassKg/model.TotalMassKg*(x*x+z*z))
        | _ -> 0.0

    let layoutScore request targets = balanceScore request targets + inertiaScore request targets

    let motorLayoutOptionsProgressObserved progress (request: WalkerPackagingRequest) =
        let mutable examined,rejected = 0,0
        let report current =
            progress |> Option.iter (fun emit ->
                emit {Phase="enumerating";Goal="motor-layout";Rule="same-signed-rate-motor-shaft-and-facing"
                      Checked=examined;Rejected=rejected;CacheHits=0;Current=current})
        report "Preparing motor shaft and facing choices."
        let motor = request.Targets |> List.find (fun target -> target.Placement.Id=request.Source.MotorPart)
        let fixedLayout = motor.ToleranceLdu=Vec3.zero || request.Drive.MotorClockScale<>1.0
        if fixedLayout then RankedCandidates.create (fun _ -> ()) [[request]] else
        let screened = Realization.screen request.Program 72 |> Result.defaultWith (Realization.json >> invalidArg "motor-layout")
        let ground = request.Program.Bodies |> List.find _.Grounded |> _.Id
        let initial = screened.Frames.Head
        let rec rate seen body =
            if Set.contains body seen then None
            elif body=request.Program.Motor.Body then Some 1.0
            else request.Program.Transmissions |> List.tryFind (fun edge -> edge.Output=body)
                 |> Option.bind (fun edge -> rate (Set.add body seen) edge.Input |> Option.map ((*) edge.Ratio))
        let centerX = request.Program.Feet |> List.averageBy (fun foot ->
            Motion.position screened.Graph initial foot.Port |> Result.defaultWith invalidOp |> _.X)
        let _,removed = WalkerPackaging.scaffold request
        let layouts =
            request.Drive.Gears |> List.map fst |> List.distinct |> List.collect (fun body ->
                report $"Checking shaft {body}."
                let stock = request.Source.Bodies |> List.find (fun choice -> choice.Body=body) |> _.Parts
                let free = stock |> List.forall (fun part ->
                    (Catalog.gearTeeth part.Part).IsSome || List.contains part.Part ["3713.dat";"4265c.dat"])
                let bearing = request.Program.Hinges |> List.exists (fun hinge ->
                    Set.ofList [hinge.A.Body;hinge.B.Body]=Set.ofList [ground;body])
                examined <- examined+1
                match rate Set.empty body,WalkerLayout.reroot request.Program body with
                | Some speed,Some transmissions when abs(speed-1.0)<1e-9 && free && bearing ->
                    [for face in [-1.0;1.0] do
                        report $"Shaft {body}, facing {face:G}."
                        let pose = initial.Poses[body]
                        let rotation = {X=Vec3.create face 0 0;Y=Vec3.create 0 1 0;Z=Vec3.create 0 0 face}
                        let position = {pose.Origin with Z=if face>0.0 then 150.0 else -30.0}
                        let placement = {motor.Placement with Position=position;Rotation=rotation}
                        let program = {request.Program with
                                            Motor={Body=body;Phase=pose.Angle}
                                            Transmissions=transmissions}
                        let sourceBodies = request.Source.Bodies |> List.map (fun choice ->
                            let parts = choice.Parts |> List.map (fun part ->
                                if part.Id=motor.Placement.Id then placement else part)
                            {choice with Parts=parts})
                        let source = {request.Source with MechanismId=Realization.mechanismId program;Bodies=sourceBodies}
                        let balance = request.Balance |> Option.map (fun model ->
                            let original = request.Source.Bodies |> List.collect _.Parts |> List.find (fun part -> part.Id=motor.Placement.Id)
                            let masses = model.Components |> List.map (fun mass ->
                                if mass.Part<>motor.Placement.Id then mass else
                                let offset = Vec3.subtract mass.CenterLdu original.Position
                                let local = Vec3.create (Vec3.dot offset original.Rotation.X)
                                                        (Vec3.dot offset original.Rotation.Y) (Vec3.dot offset original.Rotation.Z)
                                {mass with CenterLdu=Vec3.add position (Rotation.apply rotation local)})
                            let before = model.Components |> List.find (fun mass -> mass.Part=motor.Placement.Id)
                            let after = masses |> List.find (fun mass -> mass.Part=motor.Placement.Id)
                            {model with Components=masses
                                        CenterOfMassLdu=Vec3.add model.CenterOfMassLdu
                                            (Vec3.scale (before.MassKg/model.TotalMassKg) (Vec3.subtract after.CenterLdu before.CenterLdu))})
                        let targets = request.Targets |> List.map (fun target ->
                            if target.Placement.Id=placement.Id then {target with Placement=placement} else target)
                        yield {request with Program=program;Source=source;Balance=balance;Targets=targets
                                            Drive={request.Drive with Root=body}
                                            ObsoletePartIds=Set.union removed (Set.ofList request.ObsoletePartIds) |> Set.toList}]
                | _ -> rejected<-rejected+1;[])
        report "Ranking motor shaft and facing choices."
        let rank layout =
            let placed = layout.Targets |> List.find (fun target -> target.Placement.Id=motor.Placement.Id) |> _.Placement
            let unavailable,score =
                match layout.Balance with
                | None -> false,0.0
                | Some _ ->
                    report $"Ranking shaft {layout.Drive.Root}, facing {placed.Rotation.Z.Z:G}."
                    targetOptions layout |> List.map (fun targets ->
                        let routed = not(List.isEmpty (motorDriveOptions {layout with Targets=targets}))
                        not routed,layoutScore layout targets)
                    |> List.min
            unavailable,score,abs(placed.Position.X-centerX),placed.Rotation.Z.Z
        RankedCandidates.create rank [layouts;[request]]

    let motorLayoutOptions request = motorLayoutOptionsProgressObserved None request |> RankedCandidates.toList

    let start request oracleScope maximumStates maximumFrontier =
        WalkerPackaging.validate request |> Result.defaultWith (Realization.json >> invalidArg "request")
        ConstructionSearch.create (scope request oracleScope) (goals request) maximumStates maximumFrontier
        |> ConstructionSearch.withFamilyScheduling familyKinds familyStatesPerSlice

    let private motionTargetCandidatesWithFrame progress inspect frame (request: WalkerPackagingRequest) (screened: ScreenedMotion) =
        let walking = {request with Drive={request.Drive with Gears=[]}}
        WalkerPackaging.motionSpace walking screened |> Result.map (fun space ->
            let ground = screened.Program.Bodies |> List.find _.Grounded |> _.Id
            let mutable examined,rejected = 0,0
            let report current =
                progress |> Option.iter (fun emit ->
                    emit {Phase="enumerating";Goal="targets";Rule="component-placement-outside-reserved-gait"
                          Checked=examined;Rejected=rejected;CacheHits=0;Current=current})
            let fits (target: WalkerComponentTarget) =
                let current = $"{target.Placement.Id} at {target.Placement.Position}"
                report current
                let parts = [target.Placement]
                let accepted = WalkerMotionSpace.fitsFixed parts frame && WalkerMotionSpace.fits space ground parts
                examined <- examined+1
                if not accepted then rejected <- rejected+1
                report current
                inspect |> Option.iter (fun report -> report (fun () ->
                    let hits =
                        if accepted then []
                        else WalkerMotionSpace.fixedConflicts parts frame @ WalkerMotionSpace.firstConflicts 4 space ground parts
                    {Goal="targets";Rule="component-placement-outside-reserved-gait"
                     Fixed=frame |> List.map WalkerMotionSpace.partEnvelope
                     Candidate=parts |> List.map WalkerMotionSpace.partEnvelope;Reserved=WalkerMotionSpace.envelopes space
                     Conflicts=hits
                     Checked=examined;Rejected=rejected;CacheHits=0}))
                accepted
            let choices = request.Targets |> List.map (fun target ->
                let variants =
                    if target.Placement.Id=request.Source.MotorPart then
                        targetOptions request |> List.map (List.find (fun t -> t.Placement.Id=target.Placement.Id))
                    else
                        [Vec3.zero] @ [for distance in [-160.0..20.0..160.0] do
                                         yield Vec3.create distance 0 0
                                         yield Vec3.create 0 distance 0
                                         yield Vec3.create 0 0 distance]
                        |> List.filter (fun delta ->
                            abs delta.X<=target.ToleranceLdu.X && abs delta.Y<=target.ToleranceLdu.Y && abs delta.Z<=target.ToleranceLdu.Z)
                        |> List.map (fun delta -> {target with Placement={target.Placement with Position=Vec3.add target.Placement.Position delta}})
                        |> List.sortBy (fun t -> Vec3.distance t.Placement.Position target.Placement.Position,t.Placement.Position)
                variants |> List.distinct |> List.filter fits |> List.indexed
                |> fun variants -> RankedCandidates.create fst [variants]
                |> RankedCandidates.bound (if target.Placement.Id=request.Source.MotorPart then 9 else 12) []
                |> BoundedCandidates.mapi (fun index (_,target) -> index,target))
            report "Combining compatible hardware placements."
            let combinations = choices |> List.fold (fun combinations variants ->
                [for cost,chosen in combinations do
                    for index,target in variants do yield cost+index,chosen @ [target]]) [0,[]]
            let corrected =
                match request.Balance with
                | None -> []
                | Some model ->
                    let battery = model.Components |> List.find (fun c -> c.Part="payload-battery")
                    combinations |> List.collect (fun (cost,targets) ->
                        let current = estimatedCenter request targets |> Option.get
                        let selected = targets |> List.find (fun t -> t.Placement.Id=battery.Part)
                        let desired = Vec3.add selected.Placement.Position
                                        (Vec3.scale (model.TotalMassKg/battery.MassKg) (Vec3.subtract model.SupportCenterLdu current))
                        let nominal = request.Targets |> List.find (fun t -> t.Placement.Id=battery.Part)
                        let clamp value center tolerance = max (center-tolerance) (min (center+tolerance) value)
                        let x = clamp desired.X nominal.Placement.Position.X nominal.ToleranceLdu.X
                        let z = clamp desired.Z nominal.Placement.Position.Z nominal.ToleranceLdu.Z
                        [for dx in [-20.0;0.0;20.0] do
                            for dz in [-20.0;0.0;20.0] do
                                let position = {selected.Placement.Position with
                                                    X=clamp (Math.Round(x/20.0)*20.0+dx) nominal.Placement.Position.X nominal.ToleranceLdu.X
                                                    Z=clamp (Math.Round(z/20.0)*20.0+dz) nominal.Placement.Position.Z nominal.ToleranceLdu.Z}
                                yield {selected with Placement={selected.Placement with Position=position}}]
                        |> List.distinct |> List.filter fits |> List.map (fun candidate ->
                            cost,targets |> List.map (fun target -> if target.Placement.Id=battery.Part then candidate else target)))
            let rank (cost,targets) = layoutScore request targets,cost,Realization.json targets
            report "Checking and ranking complete hardware assignments."
            let ranked =
                [combinations;corrected] |> List.map (List.filter (fun (_,targets) ->
                    targets |> List.forall (fun target ->
                        WalkerMotionSpace.fitsFixed [target.Placement]
                            (targets |> List.filter (fun other -> other.Placement.Id<>target.Placement.Id) |> List.map _.Placement))))
                |> RankedCandidates.createBy (snd >> Realization.json) rank
            let reserved = ranked |> RankedCandidates.toList |> List.distinctBy (fun (_,targets) ->
                targets |> List.find (fun t -> t.Placement.Id=request.Source.MotorPart) |> _.Placement)
            ranked |> RankedCandidates.bound 32 reserved)

    let motionTargetCandidatesProgressObserved progress inspect request screened =
        let frame,_ = WalkerPackaging.scaffold request
        motionTargetCandidatesWithFrame progress inspect frame request screened

    let motionTargetCandidates request screened =
        motionTargetCandidatesProgressObserved None None request screened

    let motionTargetOptionsProgressObserved progress inspect request screened =
        motionTargetCandidatesProgressObserved progress inspect request screened
        |> Result.map (BoundedCandidates.mapi (fun _ (_,targets) -> targets))

    let motionTargetOptionsObserved inspect request screened =
        motionTargetOptionsProgressObserved None inspect request screened

    let motionTargetOptions request screened = motionTargetOptionsObserved None request screened

    let private walkingAlternatives screened (request: WalkerPackagingRequest) (feedback: ConstructionRepairHint list) =
        let _,removed = WalkerPackaging.scaffold request
        let ground = request.Program.Bodies |> List.find _.Grounded |> _.Id
        let knownBodies = request.Program.Bodies |> List.map _.Id |> Set.ofList
        let driven = request.Drive.Gears |> List.map fst |> Set.ofList
        let bearings = request.Program.Hinges |> List.filter (fun hinge ->
            (hinge.A.Body=ground && driven.Contains hinge.B.Body) || (hinge.B.Body=ground && driven.Contains hinge.A.Body))
                       |> List.map _.Id |> Set.ofList
        let sourceParts =
            ((request.Source.Bodies |> List.collect _.Parts) @ (request.Source.Connections |> List.map _.Placement))
            |> List.map _.Id |> Set.ofList
        let repaired = feedback |> List.collect (fun entry ->
            let parts = entry.Parts |> List.filter sourceParts.Contains
            let bodies = entry.Bodies |> List.filter knownBodies.Contains
            if (parts @ bodies).IsEmpty then []
            else
                let hint: WalkerConstructionFeedback = {Kind=entry.Reason;Parts=parts;Bodies=bodies}
                WalkerConstruction.repairs screened request.Source hint 8 |> List.map _.Genome)
        request.Source::repaired
        |> List.collect (fun source -> WalkerPackaging.bearingStackOptions {request with Source=source})
        |> List.distinctBy identity |> List.map (fun source ->
            let parts =
                (source.Bodies |> List.filter (fun body -> body.Body<>ground && knownBodies.Contains body.Body) |> List.collect _.Parts)
                @ (source.Connections |> List.filter (fun pivot -> not(pivot.Hinges |> List.exists bearings.Contains)) |> List.map _.Placement)
                |> List.filter (fun part -> not(removed.Contains part.Id))
            {Key=identity source;Parts=parts;Bodies=source.Bodies |> List.filter (fun body -> body.Body<>ground) |> List.map _.Body
             Cost=(if source=request.Source then 0.0 else 5.0);Value=source;Introduces=[];Bonds=[]})

    let private expansionForDrive (planner: ConstructionJointPlanner option) progress inspect expectedScope rootGoals cachedMotion (request: WalkerPackagingRequest) =
        let mutable counterfactual = false
        let mutable counterfactualToken = System.Threading.CancellationToken.None
        let progress = progress |> Option.map (fun report -> fun entry ->
            if counterfactual then
                counterfactualToken.ThrowIfCancellationRequested()
                report {entry with Phase="checking";Goal="conflict-reduction";Rule="finite-axle-counterfactual"}
            else report entry)
        let inspect = Some(
            fun produce ->
                let reducing = counterfactual
                if reducing then counterfactualToken.ThrowIfCancellationRequested()
                inspect |> Option.iter (fun report ->
                    report (fun () ->
                        let entry: WalkerConstructionInspection = produce ()
                        if reducing then {entry with Goal="conflict-reduction";Rule="finite-axle-counterfactual"}
                        else entry)))
        let _,screened,_ = cachedMotion
        let routeCache = Dictionary<string,BoundedCandidates<WalkerPlacement list * WalkerPlacement list>>()
        let spaceCache = Dictionary<string,Result<WalkerMotionSpace.Space,GateDecision>>()
        let fitCache = Dictionary<string * string * WalkerPlacement,bool>()
        let buildCache = Dictionary<string,Result<WalkerPackagingConstruction,GateDecision>>()
        let jointProblems = Dictionary<string,ConstructionJointProblem>()
        let jointPlans = Dictionary<string,(string * string) list * ConstructionJointPlan>()
        let routeGates = Dictionary<string * string * string,GateDecision option>()
        let planWarnings = HashSet<string * string>()
        let ground = request.Program.Bodies |> List.find _.Grounded |> _.Id
        let frames =
            lazy (WalkerScaffold.driveCandidateOptionsProgressObserved progress inspect request screened |> Result.map (BoundedCandidates.mapi (fun index source ->
                let frame,removed = WalkerPackaging.scaffold {request with Source=source}
                let parts = frame @ (source.Mounts |> List.filter (fun p -> not(removed.Contains p.Id)))
                {Key=identity source;Parts=parts;Bodies=[ground];Cost=float index;Value=source
                 Introduces=detailGoals {request with Source=source};Bonds=[]})))
        let memo = Dictionary<string,ConstructionExpansion<WalkerPackagingConstruction>>()
        let walkingChecks = Dictionary<string,Result<WalkerMotionSpace.Conflict list,GateDecision>>()
        let axleDomains = Dictionary<string * string,ConstructionChoice list>()
        let minimizedFamilies = HashSet<string>()
        let familyKey (proof: ConstructionProof) =
            let kinds = proof.Goals |> List.map (fun goal -> goal.Id,goal.Kind) |> Map.ofList
            identity (proof.Steps |> List.filter (fun step ->
                not(List.contains kinds[step.Goal] ["axle-stock";"mount-and-bearing";"rigid-port-bonds";"rigid-path-to-frame"])))
        let expand (proof: ConstructionProof) (knowledge: ConstructionKnowledge) =
            if proof.Scope<>expectedScope then invalidArg "checkpoint" "Construction request/oracle scope changed."
            if knowledge.Scope<>expectedScope then invalidArg "knowledge" "Construction feedback scope changed."
            let selectedFrame = proof.Steps |> List.tryFind (fun s -> s.Goal="frame")
            if selectedFrame.IsNone && proof.Goals<>rootGoals then
                invalidArg "checkpoint" "Construction obligations differ from the frozen theory."
            ConstructionSearch.validate proof |> ignore
            let conflicts = ConstructionSearch.conflictBindings expectedScope knowledge.Conflicts
            let feedback = knowledge.RepairHints |> List.filter (fun f ->
                List.contains f.Reason ["rigid-body-partition";"joint-port-engagement";"initial-self-interference";"motion-clearance"])
            let cacheKey = identity (ConstructionSearch.nodeId proof,feedback,conflicts)
            match memo.TryGetValue cacheKey with
            | true,result -> result
            | _ ->
                let byGoal = proof.Goals |> List.map (fun g -> GoalId.ofString g.Id,g) |> Map.ofList
                let result =
                    (frames.Value |> Result.mapError (fun gate ->
                        if List.contains gate.Code ["unsupported-output-axle-span";"no-motion-clear-output-axle";"motor-shaft-through-housing"] then
                            let bindings = proof.Steps |> List.filter (fun step ->
                                List.contains step.Goal ["motor-layout";"axial-stack";"walking";"targets";"drive"])
                                           |> List.map (fun step -> step.Goal,step.Choice)
                            BlockedBy(gate,bindings)
                        else Blocked gate))
                    |> Result.bind (resolve proof byGoal[GoalId.ofString "frame"] "socket-preserving-scaffold")
                    |> Result.bind (fun source ->
                        let key = identity source
                        let overlapCheck =
                            match walkingChecks.TryGetValue key with
                            | true,result -> result
                            | _ ->
                                let result = WalkerPackaging.walkingInterfaceConflicts {request with Source=source} screened
                                walkingChecks.Add(key,result)
                                result
                        match overlapCheck with
                        | Error gate -> Error(Blocked gate)
                        | Ok [] -> Ok source
                        | Ok hits ->
                            let gate =
                                {Gate="motion-space";Outcome="reject";Code="retained-interface-stock-overlap"
                                 Diagnostics=["Checked conservative sampled stock envelopes, not a mesh collision proof."
                                              Realization.json (WalkerMotionSpace.version,hits)]}
                            let bindings = proof.Steps |> List.filter (fun step ->
                                List.contains step.Goal ["motor-layout";"axial-stack";"targets";"drive";"frame";"walking"])
                                           |> List.map (fun step -> step.Goal,step.Choice)
                            Error(BlockedBy(gate,bindings)))
                    |> Result.bind (fun source ->
                        let route = {request with Source=source;Balance=WalkerScaffold.balanceForSource request source}
                        let baseGoals = rootGoals @ detailGoals route
                        let additional = proof.Steps |> List.collect (fun step ->
                            if baseGoals |> List.exists (fun g -> g.Id=step.Goal && g.Kind="mount-and-bearing") then
                                additionalBeamGoals step.Goal step.Parts
                            else [])
                        if proof.Goals<>baseGoals @ additional then
                            invalidArg "checkpoint" "Construction obligations differ from the frozen theory."
                        Ok(source,route))
                    |> Result.bind (fun (source,route) ->
                        let mutable unresolved = None
                        let mutable replayed = Set.ofList ["motor-layout";"axial-stack";"frame";"walking";"targets";"drive"]
                        let mutable preferred: Map<GoalId,ChoiceId> = Map.empty
                        let mutable activeProblem = None
                        let mutable motorAdvice = false
                        let planning =
                            if counterfactual then None
                            else planner |> Option.map (fun planner ->
                                let frame,_ = WalkerPackaging.scaffold {route with Source=source}
                                let targets = route.Targets |> List.map _.Placement
                                let context = identity(frame,targets)
                                {Scope=expectedScope;Cache=jointProblems
                                 CheckRoute=fun prefix parts ->
                                     let key = context,prefix,identity parts
                                     match routeGates.TryGetValue key with
                                     | true,gate -> gate
                                     | _ ->
                                         let gate = supportRouteGate prefix parts frame targets
                                         routeGates.Add(key,gate)
                                         gate
                                 Select=fun problem ->
                                     activeProblem <- Some problem
                                     let goals = problem.Requirements |> List.map _.Goal |> Set.ofList
                                     let selected = proof.Steps |> List.filter (fun step -> goals.Contains step.Goal)
                                                    |> List.map (fun step -> step.Goal,step.Choice)
                                     let fixedBindings = proof.Steps |> List.filter (fun step -> not(goals.Contains step.Goal))
                                                         |> List.map (fun step -> step.Goal,step.Choice)
                                     let fixedValues = ConstructionBindings.ofDto fixedBindings
                                     let choices = problem.Requirements |> List.collect (fun requirement ->
                                         requirement.Choices |> List.map (fun choice -> requirement.Goal,choice.Key)) |> Set.ofList
                                     let facts = conflicts |> List.filter (List.forall (fun ((goal,value) as binding) ->
                                         if goals.Contains goal then choices.Contains binding else ConstructionBindings.containsDto (goal,value) fixedValues))
                                     let key = identity(problem.Id,fixedBindings,facts)
                                     let cached =
                                         match jointPlans.TryGetValue key with
                                         | true,(_,JointPlanned assignments) when selected |> List.forall (fun binding -> List.contains binding assignments) ->
                                             Some(JointPlanned assignments)
                                         | true,(assumed,result) when assumed |> List.forall (fun binding -> List.contains binding selected) ->
                                             match result with JointPlanned _ -> None | _ -> Some result
                                         | _ -> None
                                     let result =
                                         match cached with
                                         | Some result -> result
                                         | None ->
                                             let result = planner.Solve proof knowledge.Conflicts problem
                                             planner.Report problem result
                                             jointPlans[key] <- selected,result
                                             result
                                     match result with
                                     | JointPlanned assignments -> preferred <- ConstructionBindings.ofDto assignments
                                     | JointBlocked(goals,_) ->
                                         preferred <- Map.empty
                                         motorAdvice <- not goals.IsEmpty && (goals |> List.forall (fun goal ->
                                             goal.StartsWith($"packaging-{request.Source.MotorPart}-")))
                                     | JointInconclusive _ -> preferred <- Map.empty
                                     result})
                        let choose key rule bodies (alternatives: RankedCandidates<WalkerPlacement list>) =
                            if unresolved.IsSome then invalidOp "The realizer continued beyond an unresolved production."
                            if not(byGoal.ContainsKey (GoalId.ofString key)) then invalidArg "checkpoint" $"Unknown construction obligation {key}."
                            let options = alternatives |> RankedCandidates.mapi (fun index parts ->
                                let cost = parts |> List.sumBy (fun p ->
                                    if (Catalog.get p.Part).Connector.IsSome then
                                        let low,high = Catalog.shaftRange p.Part
                                        (high-low)/100.0
                                    else 1.0)
                                let plannedMount = key="motor-mount"
                                {Key=identity parts;Parts=(if plannedMount then [] else parts);Bodies=bodies
                                 Cost=cost+float index;Value=index
                                 Introduces=(if plannedMount then [] else additionalBeamGoals key (parts |> List.map _.Id));Bonds=[]})
                            let goal = byGoal[GoalId.ofString key]
                            if goal.Kind="axle-stock" then
                                axleDomains[(familyKey proof,key)] <- productionChoices goal rule options
                            let goal =
                                if goal.Kind<>"mount-and-bearing" then goal
                                else
                                    let prior = proof.Steps |> List.filter (fun step ->
                                        replayed.Contains step.Goal && byGoal[GoalId.ofString step.Goal].Kind="mount-and-bearing")
                                                           |> List.map _.Goal
                                    {goal with Requires=goal.Requires @ prior}
                            match resolve proof goal rule options with
                            | Ok index -> replayed <- replayed.Add key;Some index
                            | Error(Branch(goal,choices)) when preferred.ContainsKey (GoalId.ofString key) ->
                                let value = ChoiceId.value preferred[GoalId.ofString key]
                                if choices |> List.exists (fun choice -> choice.Step.Choice=value) then
                                    unresolved <- Some(GuidedBranch(goal,choices,value))
                                else
                                    if planWarnings.Add(activeProblem.Value.Id,key) then
                                        planner.Value.Report activeProblem.Value (JointInconclusive $"Planned route is outside the replayed domain for {key}; retaining regenerated alternatives.")
                                    unresolved <- Some(Branch(goal,choices))
                                None
                            | Error(Branch(goal,choices)) when motorAdvice ->
                                let bindings = proof.Steps |> List.filter (fun step ->
                                    List.contains step.Goal ["motor-layout";"frame";"walking";"targets";"drive";"motor-mount"])
                                               |> List.map (fun step -> step.Goal,step.Choice)
                                unresolved <- Some(AdvisedBranch(goal,choices,
                                    {Bindings=bindings;Reason="bounded-motor-support-pool-blocked"}))
                                None
                            | Error branch -> unresolved <- Some branch;None
                        let physicalSteps = proof.Steps |> List.filter (fun step ->
                            not(List.contains byGoal[GoalId.ofString step.Goal].Kind ["rigid-port-bonds";"rigid-path-to-frame"]))
                        let physicalKey = identity (source,route.Drive,physicalSteps)
                        let outcome =
                            match buildCache.TryGetValue physicalKey with
                            | true,outcome ->
                                replayed <- physicalSteps |> List.map _.Goal |> Set.ofList
                                outcome
                            | _ ->
                                let outcome =
                                    match planning with
                                    | None -> WalkerPackaging.replayProgressObserved progress inspect {route with Source=source} cachedMotion routeCache spaceCache fitCache choose
                                    | Some planning ->
                                        WalkerPackaging.replayPlannedProgressObserved planning progress inspect {route with Source=source} cachedMotion routeCache spaceCache fitCache choose
                                if unresolved.IsNone then buildCache.Add(physicalKey,outcome)
                                outcome
                        match unresolved,outcome with
                        | Some branch,_ -> Error branch
                        | None,Error gate when gate.Code="retained-nonfoot-ground-clearance" ->
                            let bindings = physicalSteps |> List.filter (fun step -> List.contains step.Goal ["frame";"walking";"drive"])
                                           |> List.map (fun step -> step.Goal,step.Choice)
                            Error(BlockedBy(gate,bindings))
                        | None,Error gate when List.contains gate.Code ["unsupported-output-axle-span";"no-motion-clear-output-axle";"motor-shaft-through-housing"] ->
                            let bindings = physicalSteps |> List.filter (fun step ->
                                List.contains step.Goal ["motor-layout";"axial-stack";"frame";"walking";"targets";"drive"])
                                           |> List.map (fun step -> step.Goal,step.Choice)
                            Error(BlockedBy(gate,bindings))
                        | None,Error gate when gate.Code="bounded-support-domain-empty" ->
                            let implicated = gate.Diagnostics |> List.skip 1 |> Set.ofList
                            let bindings =
                                physicalSteps |> List.filter (fun step ->
                                    byGoal[GoalId.ofString step.Goal].Kind<>"mount-and-bearing"
                                    || step.Parts |> List.exists implicated.Contains)
                                |> List.map (fun step -> step.Goal,step.Choice)
                            if motorAdvice then
                                let layout = bindings |> List.filter (fun (goal,_) ->
                                    List.contains goal ["motor-layout";"frame";"walking";"targets";"drive";"motor-mount"])
                                Error(FiniteDomainBlockedAdvised(gate,bindings,
                                    {Bindings=layout;Reason="bounded-motor-support-pool-blocked"}))
                            else Error(FiniteDomainBlocked(gate,bindings))
                        | None,Error gate -> Error(Blocked gate)
                        | None,Ok construction ->
                            if (physicalSteps |> List.map _.Goal |> Set.ofList)<>replayed then
                                invalidArg "checkpoint" "The proof contains steps not consumed by physical replay."
                            let produced = proof.Steps |> List.collect _.Parts |> Set.ofList
                            let physical = construction.Realized.Assembly.Parts |> List.map _.Id |> Set.ofList
                            if produced<>physical then invalidOp "Physical assembly differs from the proof's unique part witnesses."
                            Ok construction)
                    |> Result.bind (fun construction ->
                        let genome = construction.Realized.Genome
                        let placements =
                            (genome.Bodies |> List.collect _.Parts) @ genome.Mounts
                            @ (genome.Connections |> List.map _.Placement)
                            |> List.map (fun p -> PartId.ofString p.Id,p) |> Map.ofList
                        let producers = proof.Steps |> List.collect (fun s -> s.Parts |> List.map (fun id -> PartId.ofString id,GoalId.ofString s.Goal)) |> Map.ofList
                        let frame = construction.RetainedFramePartIds |> List.map (fun id -> placements[PartId.ofString id])
                        let bondGoals = proof.Goals |> List.filter (fun g -> g.Kind="rigid-port-bonds")
                        let bondsResult = bondGoals |> List.fold (fun result bondGoal ->
                            result |> Result.bind (fun bonds ->
                                let step = proof.Steps |> List.find (fun s -> s.Goal=bondGoal.Subject)
                                let parts = step.Parts |> List.map (fun id -> placements[PartId.ofString id])
                                let targets = request.Targets |> List.map (fun t -> placements[PartId.ofString t.Placement.Id])
                                let next = bracketBonds bondGoal.Subject parts frame targets
                                let pins = parts |> List.filter (fun p -> (Catalog.get p.Part).Connector=Some FrictionPin)
                                let unsupported = pins |> List.filter (fun pin -> not(next |> List.exists (fun b -> b.Connector=pin.Id)))
                                if not unsupported.IsEmpty then
                                    Error(Blocked {Gate="construction-connectivity";Outcome="reject";Code="unproved-rigid-pin-bond"
                                                   Diagnostics=unsupported |> List.map _.Id})
                                else
                                    let dependencies = next |> List.collect (fun b -> [b.Connector;b.PartA;b.PartB])
                                                       |> List.map (fun id -> GoalId.value producers[PartId.ofString id])
                                    let bondedGoal = {bondGoal with Requires=List.distinct(bondGoal.Requires @ dependencies)}
                                    let alternative =
                                        {Key=identity next;Parts=[];Bodies=[ground];Cost=0.0;Value=();Introduces=[];Bonds=next}
                                    resolve proof bondedGoal "coaxial-friction-pin-port-bonds" [alternative]
                                    |> Result.map (fun () -> bonds @ next))) (Ok [])
                        bondsResult |> Result.bind (fun bonds ->
                            let roots = frame |> List.map (_.Id >> PartId.ofString) |> Set.ofList
                            let connected = reachable roots bonds
                            let pathGoals = proof.Goals |> List.filter (fun g -> g.Kind="rigid-path-to-frame")
                            pathGoals |> List.fold (fun result pathGoal ->
                                result |> Result.bind (fun () ->
                                    if not(connected.Contains (PartId.ofString pathGoal.Subject)) then
                                        Error(Blocked {Gate="construction-connectivity";Outcome="reject";Code="unproved-rigid-path"
                                                       Diagnostics=[pathGoal.Subject]})
                                    else
                                        let pathGoal = {pathGoal with Requires=List.distinct(pathGoal.Requires @ (bondGoals |> List.map _.Id))}
                                        let alternative =
                                            {Key=identity (pathGoal.Subject,roots |> Set.map PartId.value,bonds);Parts=[];Bodies=[ground];Cost=0.0
                                             Value=();Introduces=[];Bonds=[]}
                                        resolve proof pathGoal "compose-rigid-path-to-retained-frame" [alternative])) (Ok ())
                            |> Result.map (fun () -> construction)))
                    |> function
                        | Ok construction -> Built(construction.Realized.AssemblyId+":"+construction.Realized.GenotypeId,construction)
                        | Error expansion -> expansion
                memo.Add(cacheKey,result)
                result
        fun proof (knowledge: ConstructionKnowledge) ->
            if knowledge.Scope<>expectedScope then invalidArg "knowledge" "Construction feedback scope changed."
            let conflicts = ConstructionSearch.conflictBindings expectedScope knowledge.Conflicts
            let outcome = expand proof knowledge
            match outcome with
            | FiniteDomainBlocked(gate,bindings) ->
                let kinds = proof.Goals |> List.map (fun goal -> goal.Id,goal.Kind) |> Map.ofList
                let axles = proof.Steps |> List.filter (fun step -> kinds[step.Goal]="axle-stock")
                let family = familyKey proof
                if gate.Code<>"bounded-support-domain-empty" || axles.IsEmpty
                   || (proof.Steps |> List.exists (fun step -> kinds[step.Goal]="mount-and-bearing")) then outcome
                else
                    // Axle domains are independent until supports and the selected bearing reservations are installed.
                    let domains =
                        axles |> List.rev |> List.choose (fun step ->
                            match axleDomains.TryGetValue((family,step.Goal)) with
                            | true,choices -> Some(step.Goal,choices |> List.map (fun c -> c.Step.Choice))
                            | _ -> None)
                        |> List.sortBy (fun (_,choices) -> choices.Length)
                    let gate,reduced =
                        if not(minimizedFamilies.Add family) then gate,bindings
                        else
                            use cancellation = new System.Threading.CancellationTokenSource(TimeSpan.FromSeconds 2.0)
                            let rejects assignment =
                                let values = Map.ofList assignment
                                let steps = proof.Steps |> List.map (fun step ->
                                    if kinds[step.Goal]<>"axle-stock" || values[step.Goal]=step.Choice then step
                                    else
                                        axleDomains[(family,step.Goal)] |> List.find (fun choice -> choice.Step.Choice=values[step.Goal]) |> _.Step)
                                counterfactual <- true
                                counterfactualToken <- cancellation.Token
                                try
                                    try
                                        counterfactualToken.ThrowIfCancellationRequested()
                                        Some(match expand {proof with Steps=steps} knowledge with
                                             | FiniteDomainBlocked(other,_) -> other.Code="bounded-support-domain-empty"
                                             | _ -> false)
                                    with
                                    | :? OperationCanceledException as error when error.CancellationToken=cancellation.Token -> None
                                finally
                                    counterfactual <- false
                                    counterfactualToken <- System.Threading.CancellationToken.None
                            let reduced,checks = ConstructionSearch.minimizeFiniteConflict 32 bindings domains rejects
                            let diagnostics = gate.Diagnostics @ [$"finite-conflict-checks={checks}"]
                                              @ (if cancellation.IsCancellationRequested then ["finite-conflict-budget-exhausted"] else [])
                            {gate with Diagnostics=diagnostics},reduced
                    let retained = reduced |> List.map fst |> Set.ofList
                    let domains = domains |> List.filter (fun (goal,_) -> retained.Contains goal)
                    let clauses =
                        reduced::conflicts
                    let covered,checks = ConstructionSearch.minimizeCoveredConflict 256 reduced domains clauses
                    FiniteDomainBlocked({gate with Diagnostics=gate.Diagnostics @ [$"covered-conflict-checks={checks}"]},covered)
            | _ -> outcome

    let expansionProgressObserved progress planner inspect request oracleScope =
        let expectedScope = scope request oracleScope
        let rootGoals = goals request
        let layoutGoal = rootGoals |> List.find (fun goal -> goal.Id="motor-layout")
        let stackGoal = rootGoals |> List.find (fun goal -> goal.Id="axial-stack")
        let walkingGoal = rootGoals |> List.find (fun goal -> goal.Id="walking")
        let targetGoal = rootGoals |> List.find (fun goal -> goal.Id="targets")
        let driveGoal = rootGoals |> List.find (fun goal -> goal.Id="drive")
        let alternatives =
            lazy (motorLayoutOptionsProgressObserved progress request
                  |> RankedCandidates.collect (fun _ -> ()) (fun layout ->
                      WalkerPackaging.bearingStackOptions layout |> List.map (fun source ->
                          {layout with Source=source;Balance=WalkerScaffold.balanceForSource layout source}))
                  |> RankedCandidates.mapi (fun index layout ->
                      {Key=identity layout;Parts=[];Bodies=[];Cost=float index
                       Value=layout;Introduces=[];Bonds=[]}))
        let stacks = Dictionary<string,Alternative<WalkerPackagingRequest> list>()
        let walking = Dictionary<string,Alternative<WalkerGenome> list>()
        let targets = Dictionary<string,Result<Alternative<WalkerComponentTarget list> list,GateDecision>>()
        let drives = Dictionary<string,Alternative<WalkerPackagingRequest> list>()
        let motion = Dictionary<string,ScreenedMotion * ScreenedMotion * Result<MotionFrame list,string>>()
        let expansions = Dictionary<string,ConstructionProof -> ConstructionKnowledge -> ConstructionExpansion<WalkerPackagingConstruction>>()
        fun (proof: ConstructionProof) (knowledge: ConstructionKnowledge) ->
            if proof.Scope<>expectedScope then invalidArg "checkpoint" "Construction request/oracle scope changed."
            if knowledge.Scope<>expectedScope then invalidArg "knowledge" "Construction feedback scope changed."
            match resolve proof layoutGoal "same-signed-rate-motor-shaft-and-facing" alternatives.Value with
            | Error branch -> branch
            | Ok layout ->
                let layoutKey = identity layout
                let choices =
                    match stacks.TryGetValue layoutKey with
                    | true,choices -> choices
                    | _ ->
                        progress |> Option.iter (fun emit ->
                            emit {Phase="planning";Goal="axial-stack";Rule="joint-leg-crank-and-drive-stack"
                                  Checked=0;Rejected=0;CacheHits=0;Current="Refining catalog pivot stacks before reserving walking motion."})
                        let screened = Realization.screen layout.Program 72 |> Result.defaultWith (Realization.json >> invalidArg "program")
                        let planned = WalkerAxialStack.plan layout screened
                        let choices = planned.Choices |> BoundedCandidates.mapi (fun index choice ->
                            let choice = {choice with Balance=WalkerScaffold.balanceForSource layout choice.Source}
                            {Key=identity choice;Parts=[];Bodies=[];Cost=float index;Value=choice;Introduces=[];Bonds=[]})
                        stacks.Add(layoutKey,choices)
                        choices
                match resolve proof stackGoal "joint-leg-crank-and-drive-stack" choices with
                | Error branch -> branch
                | Ok stacked ->
                    let feedback = knowledge.RepairHints |> List.filter (fun entry ->
                        List.contains entry.Reason ["rigid-body-partition";"joint-port-engagement";"initial-self-interference";"motion-clearance"])
                    let key = identity(stacked,feedback)
                    let choices =
                        match walking.TryGetValue key with
                        | true,choices -> choices
                        | _ ->
                            let screened = Realization.screen stacked.Program 72 |> Result.defaultWith (Realization.json >> invalidArg "program")
                            let choices = walkingAlternatives screened stacked feedback
                            walking.Add(key,choices)
                            choices
                    match resolve proof walkingGoal "import-or-feedback-link-and-pin-production" choices with
                    | Error branch -> branch
                    | Ok source ->
                        let selected = {stacked with Source=source;Balance=WalkerScaffold.balanceForSource stacked source}
                        let key = identity selected
                        let placements =
                            match targets.TryGetValue key with
                            | true,placements -> placements
                            | _ ->
                                let screened = Realization.screen selected.Program 72 |> Result.defaultWith (Realization.json >> invalidArg "program")
                                let placements =
                                    motionTargetCandidatesWithFrame progress inspect (WalkerChassis.interfaces selected).FixedParts selected screened
                                    |> Result.map (BoundedCandidates.mapi (fun index (_,targets) ->
                                        {Key=identity (targets |> List.map _.Placement);Parts=targets |> List.map _.Placement
                                         Bodies=[selected.Program.Bodies |> List.find _.Grounded |> _.Id]
                                         Cost=float index;Value=targets;Introduces=[];Bonds=[]}))
                                targets.Add(key,placements)
                                placements
                        match placements |> Result.mapError Blocked
                                         |> Result.bind (resolve proof targetGoal "place-components-outside-reserved-gait") with
                        | Error branch -> branch
                        | Ok targets ->
                            let selected = {selected with Targets=targets}
                            let key = identity selected
                            let routes =
                                match drives.TryGetValue key with
                                | true,routes -> routes
                                | _ ->
                                    let routes = motorDriveCandidates selected |> RankedCandidates.mapi (fun index route ->
                                        {Key=identity route.Drive;Parts=route.Drive.Gears |> List.map snd
                                         Bodies=route.Drive.Gears |> List.map fst |> List.distinct
                                         Cost=float index;Value=route;Introduces=[];Bonds=[]})
                                    drives.Add(key,routes)
                                    routes
                            match resolve proof driveGoal "required-spur-drive-with-optional-compound-output-planes" routes with
                            | Error branch -> branch
                            | Ok route ->
                                let key = identity route
                                let expand =
                                    match expansions.TryGetValue key with
                                    | true,expand -> expand
                                    | _ ->
                                        let motionKey = identity(route.Reference,route.Program,route.Drive.MotorClockScale)
                                        let sampled =
                                            match motion.TryGetValue motionKey with
                                            | true,sampled -> sampled
                                            | _ ->
                                                let preparing current =
                                                    progress |> Option.iter (fun emit ->
                                                        emit {Phase="preparing";Goal="drive";Rule="sample-layout-motion"
                                                              Checked=0;Rejected=0;CacheHits=0;Current=current})
                                                preparing "Sampling reference motion."
                                                let reference = Realization.screen route.Reference 72 |> Result.defaultWith (Realization.json >> invalidArg "reference")
                                                preparing "Screening selected motor layout."
                                                let screened = Realization.screen route.Program 72 |> Result.defaultWith (Realization.json >> invalidArg "program")
                                                preparing "Sampling driven motion."
                                                let frames = Motion.sample screened.Graph (reference.Frames |> List.map (fun frame -> frame.InputAngle*route.Drive.MotorClockScale))
                                                let sampled = reference,screened,frames
                                                motion.Add(motionKey,sampled)
                                                sampled
                                        let expand = expansionForDrive planner progress inspect expectedScope rootGoals sampled route
                                        expansions.Add(key,expand)
                                        expand
                                expand proof knowledge

    let expansionPlannedObserved planner inspect request oracleScope =
        expansionProgressObserved None planner inspect request oracleScope

    let expansionObserved inspect request oracleScope = expansionPlannedObserved None inspect request oracleScope
    let expansion request oracleScope = expansionObserved None request oracleScope

    let advanceObserved observe inspect request oracleScope (state: ConstructionSearchState) =
        if state.Scope<>scope request oracleScope then invalidArg "checkpoint" "Frozen request/oracle scope changed."
        ConstructionSearch.nextObserved observe (expansionObserved (Some inspect) request oracleScope) state

    let advance request oracleScope (state: ConstructionSearchState) =
        if state.Scope<>scope request oracleScope then invalidArg "checkpoint" "Frozen request/oracle scope changed."
        ConstructionSearch.next (expansion request oracleScope) state
