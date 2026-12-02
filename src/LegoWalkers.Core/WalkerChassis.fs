namespace LegoWalkers

open System
open System.Collections.Generic

type ChassisSupportInterface = {
    Parts: WalkerPlacement list
    Sockets: Point3<InstanceSpace> list
}

type ChassisObligation =
    | SharedBackbone of row: float<ldu> * depth: float<ldu>
    | SupportInterface of parts: PartId list

type WalkerChassisPlan = private {
    Scope: string
    PlanId: string
    Prefix: string
    LowX: float<ldu>
    HighX: float<ldu>
    Row: float<ldu>
    Depth: float<ldu>
    Supports: ChassisSupportInterface list
}
with
    member this.Id = this.PlanId
    member this.Obligations =
        SharedBackbone(this.Row,this.Depth)
        :: (this.Supports |> List.map (fun support -> SupportInterface(support.Parts |> List.map (_.Id >> PartId.ofString))))

type WalkerChassisCandidate = private {
    CandidatePlan: WalkerChassisPlan
    CandidateProof: ConstructionProof
    CandidateSource: WalkerGenome
}
with
    member this.Plan = this.CandidatePlan
    member this.Proof = this.CandidateProof
    member this.Source = this.CandidateSource

type WalkerChassisRefinement = {
    Plan: WalkerChassisPlan
    Search: ConstructionSearchState
    Candidate: WalkerChassisCandidate option
}

type internal ChassisInterfaces = {
    Prefix: string
    Ground: string
    SourceGround: WalkerBodyChoice
    Removed: Set<string>
    FixedParts: WalkerPlacement list
    Backbone: WalkerPlacement list
    KeptMounts: WalkerPlacement list
    InterfacePins: WalkerPlacement list
    Supports: ChassisSupportInterface list
}

module WalkerChassis =
    let version = "stock-chassis-planning-v4"
    let maximumPlans = 8
    let maximumRefinementStates = 128
    let maximumRoutesPerSupport = 8
    let maximumSegments = 4
    let maximumCandidates = 2
    let maximumInterfaceArrangements = 8
    let maximumInterfaceStates = 128
    let private stock = ["32523.dat",40.0<ldu>;"32316.dat",80.0<ldu>;"32524.dat",120.0<ldu>;"32525.dat",200.0<ldu>]
    let private identity value = Export.sha256(Realization.json value)
    let private point raw : Point3<InstanceSpace> = LDrawGeometry.point raw

    let internal sockets (part: WalkerPlacement) =
        (Catalog.get part.Part).Ports |> List.choose (fun port ->
            let axis = Rotation.apply part.Rotation port.Axis
            if port.Kind=RoundHole && abs axis.Z>0.999 then
                Some(Vec3.add part.Position (Rotation.apply part.Rotation port.Position))
            else None)

    let internal components (pins: WalkerPlacement list) (parts: WalkerPlacement list) =
        let rec collect connected remaining =
            let neighbors,rest = remaining |> List.partition (fun part ->
                pins |> List.exists (fun pin ->
                    WalkerStructural.engaged pin part
                    && connected |> List.exists (WalkerStructural.engaged pin)))
            if neighbors.IsEmpty then connected,rest else collect (connected @ neighbors) rest
        let rec partition remaining = [
            match remaining with
            | [] -> ()
            | part::rest ->
                let connected,rest = collect [part] rest
                yield connected
                yield! partition rest
        ]
        partition parts

    let internal interfaces (request: WalkerPackagingRequest) =
        let all = (request.Source.Bodies |> List.collect _.Parts) @ request.Source.Mounts
                  @ (request.Source.Connections |> List.map _.Placement)
        let prefix =
            Seq.initInfinite (fun index -> if index=0 then "scaffold-link" else $"scaffold-link-{index}")
            |> Seq.find (fun prefix -> all |> List.forall (fun part -> not(part.Id.StartsWith(prefix+"-"))))
        let ground = request.Program.Bodies |> List.find _.Grounded |> _.Id
        let frame,removed = WalkerPackaging.scaffold request
        let retainedMounts = request.Source.Mounts |> List.filter (fun pin -> not(removed.Contains pin.Id))
        let driven = request.Program.Motor.Body::(request.Program.Transmissions |> List.collect (fun edge -> [edge.Input;edge.Output])) |> Set.ofList
        let retainedJoint id =
            request.Program.Hinges |> List.exists (fun hinge ->
                hinge.Id=id && ((hinge.A.Body=ground && not(driven.Contains hinge.B.Body))
                                || (hinge.B.Body=ground && not(driven.Contains hinge.A.Body))))
        let pins = request.Source.Connections |> List.filter (fun connection ->
            not(removed.Contains connection.Placement.Id) && List.exists retainedJoint connection.Hinges) |> List.map _.Placement
        let fixedParts,backbone = frame |> List.partition (fun part -> pins |> List.exists (fun pin -> WalkerStructural.engaged pin part))
        let oldAttachments = retainedMounts |> List.filter (fun pin ->
            fixedParts |> List.exists (WalkerStructural.engaged pin) && backbone |> List.exists (WalkerStructural.engaged pin))
        let oldIds = oldAttachments |> List.map _.Id |> Set.ofList
        let keptMounts = retainedMounts |> List.filter (fun pin -> not(oldIds.Contains pin.Id))
        let rigidPins = keptMounts @ pins |> List.filter (fun pin -> (Catalog.get pin.Part).Connector=Some FrictionPin)
        let supports = components rigidPins fixedParts |> List.map (fun parts ->
            let available = parts |> List.collect (fun part ->
                sockets part |> List.filter (fun position ->
                    pins @ keptMounts |> List.forall (fun pin ->
                        WalkerStructural.engagedPorts pin part |> List.forall (fun (_,occupied) -> Vec3.distance position occupied>1e-6))))
            let previous = parts |> List.collect (fun part ->
                oldAttachments |> List.collect (fun pin -> WalkerStructural.engagedPorts pin part |> List.map snd)) |> Set.ofList
            {Parts=parts;Sockets=available |> List.distinct |> List.sortBy (fun position -> not(previous.Contains position)) |> List.map point})
        {Prefix=prefix;Ground=ground;SourceGround=request.Source.Bodies |> List.find (fun body -> body.Body=ground)
         Removed=removed;FixedParts=fixedParts;Backbone=backbone;KeptMounts=keptMounts;InterfacePins=pins;Supports=supports}

    let internal covered structural (pin: WalkerPlacement) =
        let engaged = structural |> List.filter (WalkerStructural.engaged pin)
        let low,high = Catalog.shaftRange pin.Part
        engaged.Length=2
        && WalkerPackaging.contactCapacityDeficit pin structural 0=0
        && engaged |> List.forall (fun part ->
            WalkerStructural.engagedPorts pin part |> List.forall (fun (_,position) ->
                let along = Vec3.dot (Vec3.subtract position pin.Position) pin.Rotation.X
                let wall = Catalog.socketHalfThickness part.Part
                along-wall>=low-1e-6 && along+wall<=high+1e-6))

    let private chainWithProfile prefix (start: Point3<InstanceSpace>) (finish: Point3<InstanceSpace>) depth axialStep maximumSpan =
        let delta = Point3.difference finish start
        let distance = Displacement3.length delta
        if distance<20.0<ldu> || abs(float(distance/20.0<ldu>)-Math.Round(float(distance/20.0<ldu>)))>1e-6 then None else
        let direction = Displacement3.normalize delta
        let rotation = Rotation.beam (Vec3.create (Direction3.x direction) (Direction3.y direction) (Direction3.z direction))
        let at along z =
            let moved = Point3.translate start (Displacement3.scale (along/distance) delta)
            Vec3.create (float(Point3.x moved)) (float(Point3.y moved)) (float z)
        let rec build index offset previous parts pins =
            let remaining = distance-offset
            if index>=maximumSegments then None else
            let available = stock |> List.filter (fun (_,span) -> span<=maximumSpan)
            let choice =
                if remaining<=maximumSpan then available |> List.tryFind (fun (_,span) -> span>=remaining-1e-6<ldu>)
                else available |> List.rev |> List.tryFind (fun (_,span) ->
                    span>40.0<ldu> && remaining-(span-40.0<ldu>)>=60.0<ldu>)
            match choice with
            | None -> None
            | Some(part,span) ->
                let plane =
                    depth+(if axialStep=0.0<ldu> then (if index%2=0 then 0.0<ldu> else 20.0<ldu>)
                           else float index*axialStep)
                let placed =
                    {Id = $"{prefix}-beam-{index}";Part=part;Color=7
                     Position=at (offset+span/2.0) plane;Rotation=rotation}
                let joined =
                    match previous with
                    | None -> Some pins
                    | Some previousPlane ->
                        [offset;offset+40.0<ldu>] |> List.mapi (fun n along ->
                            WalkerPackaging.pin $"{prefix}-splice-{index}-{n}" (at along previousPlane) (at along plane))
                        |> fun joints ->
                            if joints |> List.forall Result.isOk then
                                Some(pins @ (joints |> List.map (Result.defaultWith (Realization.json >> invalidOp))))
                            else None
                joined |> Option.bind (fun pins ->
                    if remaining<=span+1e-6<ldu> then Some(parts @ [placed],pins,plane)
                    else build (index+1) (offset+span-40.0<ldu>) (Some plane) (parts @ [placed]) pins)
        build 0 0.0<ldu> None [] []

    let private chain prefix start finish depth =
        chainWithProfile prefix start finish depth 0.0<ldu> 200.0<ldu>

    let internal plans request space (supports: ChassisSupportInterface list) prefix =
        let points = supports |> List.collect _.Sockets
        let reserved = WalkerMotionSpace.envelopes space
        if supports.IsEmpty || points.IsEmpty || supports |> List.exists (fun support -> support.Sockets.IsEmpty) then
            RankedCandidates.create (fun _ -> ()) [[]] |> RankedCandidates.bound maximumPlans []
        else
            let fixedParts = supports |> List.collect _.Parts
            let top = (reserved |> List.map _.Low.Y) @ (fixedParts |> List.map (WalkerMotionSpace.partEnvelope >> _.Low.Y)) |> List.min
            let row = 20.0<ldu>*Math.Floor((top-40.0)/20.0)
            let lowX = 20.0<ldu>*Math.Floor((points |> List.map Point3.x |> List.min)/20.0<ldu>)-160.0<ldu>
            let highX = 20.0<ldu>*Math.Ceiling((points |> List.map Point3.x |> List.max)/20.0<ldu>)+160.0<ldu>
            let near,far = points |> List.map Point3.z |> List.min,points |> List.map Point3.z |> List.max
            let middle = near+20.0<ldu>*Math.Round((far-near)/40.0<ldu>)
            let scope = identity(version,request,WalkerMotionSpace.envelopes space)
            [for row in [row;row-40.0<ldu>] do
                for depth in [middle;near+60.0<ldu>;near-40.0<ldu>;far+40.0<ldu>] |> List.distinct do
                    let key = identity(scope,row,depth,supports)
                    yield {Scope=scope;PlanId=key;Prefix=prefix+"-"+key.Substring(0,8)
                           LowX=lowX;HighX=highX;Row=row;Depth=depth;Supports=supports}]
            |> fun choices -> RankedCandidates.create (fun _ -> ()) [choices] |> RankedCandidates.bound maximumPlans []

    let internal refine progress inspect (request: WalkerPackagingRequest) space acceptsDrive (fixedParts: WalkerPlacement list) (mounts: WalkerPlacement list) (occupied: WalkerPlacement list) plan =
        if plan.Scope<>identity(version,request,WalkerMotionSpace.envelopes space) then
            invalidArg "plan" "Chassis plan belongs to a different construction request or reservation."
        let ground = request.Program.Bodies |> List.find _.Grounded |> _.Id
        let fixedPins = mounts |> List.filter (fun pin -> fixedParts |> List.filter (WalkerStructural.engaged pin) |> List.length = 2)
        let shaftReservations = occupied @ (request.Drive.Axles |> List.map snd)
        let clear parts = WalkerMotionSpace.fits space ground parts && acceptsDrive parts
        let shaftsOverlap (pin: WalkerPlacement) (other: WalkerPlacement) =
            pin.Id<>other.Id && Catalog.shaftsOverlap pin.Part pin.Position pin.Rotation other.Part other.Position other.Rotation
        let freeShaft (pin: WalkerPlacement) =
            shaftReservations |> List.forall (shaftsOverlap pin >> not)
        let compatible structural pins =
            let all = structural @ pins
            clear all && WalkerMotionSpace.fitsFixed all all && WalkerMotionSpace.fitsFixed all occupied
            && pins |> List.forall (fun pin ->
                covered structural pin
                && freeShaft pin)
        let start = Point3.create plan.LowX plan.Row 0.0<ldu>
        let finish = Point3.create plan.HighX plan.Row 0.0<ldu>
        let backbone = chain (plan.Prefix+"-rail") start finish plan.Depth
        let goal id requires =
            {Id=id;Kind="chassis-refinement";Subject=plan.Id;Requires=requires;External=false}
        let internalGoals =
            goal "interfaces" [] :: goal "backbone" ["interfaces"]
            :: (plan.Supports |> List.mapi (fun index _ -> goal $"support-{index}" ["interfaces";"backbone"]))
        let goals =
            internalGoals @ [{Id="independent-admission";Kind="external-admission";Subject=plan.Id
                              Requires=internalGoals |> List.map _.Id;External=true}]
        let domains = Dictionary<string,WalkerPlacement list list>()
        domains["interfaces"] <- [fixedParts @ fixedPins]
        domains["backbone"] <-
            backbone |> Option.map (fun (parts,pins,_) -> [parts @ pins]) |> Option.defaultValue []
        let split (parts: WalkerPlacement list) = parts |> List.partition (fun part -> (Catalog.get part.Part).Connector.IsNone)
        let routes index =
            match backbone with
            | None -> []
            | Some(rails,railPins,_) ->
                let support = plan.Supports[index]
                let anchors = rails |> List.collect sockets |> List.distinct |> List.map point
                let choices socket = seq {
                    for anchor in anchors |> List.sortBy (fun anchor -> Point3.distance socket anchor) |> List.truncate 32 do
                      yield! seq {
                        let target = Point3.create (Point3.x anchor) (Point3.y anchor) 0.0<ldu>
                        let source = Point3.create (Point3.x socket) (Point3.y socket) 0.0<ldu>
                        let prefix = $"{plan.Prefix}-support-{index}"
                        let members = seq {
                            for offset in [-20.0<ldu>;20.0<ldu>;-40.0<ldu>;40.0<ldu>] do
                                let plane = Point3.z anchor+offset
                                if abs (plane - Point3.z socket) <= 40.0<ldu> + 1e-6<ldu> then
                                    yield plane,chain prefix source target plane
                            for offset in [-20.0<ldu>;20.0<ldu>;-40.0<ldu>;40.0<ldu>] do
                                let plane = Point3.z socket+offset
                                let gap = Point3.z anchor-plane
                                if abs gap>40.0<ldu> && abs gap<=160.0<ldu> then
                                    for span in [120.0<ldu>;80.0<ldu>] do
                                        yield plane,chainWithProfile prefix source target plane (float(sign gap)*40.0<ldu>) span
                        }
                        for plane,memberParts in members do
                            match memberParts with
                            | None -> ()
                            | Some(parts,pins,lastPlane) ->
                                    let sourcePin = WalkerPackaging.pin (prefix+"-foot-pin")
                                                        (LDrawGeometry.rawPoint socket)
                                                        (Vec3.create (float(Point3.x socket)) (float(Point3.y socket)) (float plane))
                                    let topPin = WalkerPackaging.pin (prefix+"-head-pin")
                                                     (LDrawGeometry.rawPoint anchor)
                                                     (Vec3.create (float(Point3.x anchor)) (float(Point3.y anchor)) (float lastPlane))
                                    match sourcePin,topPin with
                                    | Ok a,Ok b when compatible (fixedParts @ rails @ parts) (fixedPins @ railPins @ pins @ [a;b]) ->
                                        yield parts @ pins @ [a;b]
                                    | _ -> ()
                      } |> Seq.truncate 1
                }
                let perSocket =
                    support.Sockets |> List.truncate maximumRoutesPerSupport
                    |> List.map (fun socket -> choices socket |> Seq.truncate maximumRoutesPerSupport |> Seq.toList)
                let roundRobin (pools: Lazy<WalkerPlacement list list> list) = seq {
                    for rank in 0..maximumRoutesPerSupport-1 do
                        for pool in pools do
                            let choices = pool.Value
                            yield! choices |> List.skip (min rank choices.Length) |> List.truncate 1
                }
                let chains =
                    perSocket |> List.map (fun choices -> lazy choices) |> roundRobin
                    |> Seq.truncate maximumRoutesPerSupport |> Seq.toList
                let fixedStock = fixedParts @ rails
                let retained = occupied @ fixedPins @ railPins
                let clearParts = Dictionary<WalkerPlacement,bool>()
                let acceptsPart part =
                    match clearParts.TryGetValue part with
                    | true,accepted -> accepted
                    | _ ->
                        let accepted =
                            clear [part] && WalkerMotionSpace.fitsFixed [part] (fixedStock @ retained)
                            && ((Catalog.get part.Part).Connector.IsNone || freeShaft part)
                        clearParts.Add(part,accepted)
                        accepted
                let bentPools = [
                    for side in [1;-1] do
                        for offset in [-40.0<ldu>;-20.0<ldu>;20.0<ldu>;40.0<ldu>] do
                            for socket in support.Sockets |> List.truncate maximumRoutesPerSupport do
                                yield lazy (
                                    let source = LDrawGeometry.rawPoint socket
                                    let plane = float(Point3.z socket+offset)
                                    let prefix = $"{plan.Prefix}-support-{index}-bent"
                                    match WalkerPackaging.pin (prefix+"-mount-pin") source {source with Z=plane} with
                                    | Error _ -> []
                                    | Ok mount when acceptsPart mount ->
                                        let acceptsPartial (parts,pins) = parts @ pins |> List.forall acceptsPart
                                        WalkerPackaging.motionSupportCandidatesWithPruning acceptsPartial side prefix
                                            (anchors |> List.map LDrawGeometry.rawPoint) (shaftReservations @ railPins @ [mount]) source plane
                                        |> BoundedCandidates.toList
                                        |> List.choose (fun (parts,pins) ->
                                            let pins = pins @ [mount]
                                            if compatible (fixedStock @ parts) (fixedPins @ railPins @ pins) then Some(parts @ pins)
                                            else None)
                                    | Ok _ -> [])
                ]
                let bent =
                    bentPools |> roundRobin |> Seq.distinct
                    |> Seq.truncate (maximumRoutesPerSupport-min (maximumRoutesPerSupport/2) chains.Length)
                    |> Seq.toList
                let chainCount = maximumRoutesPerSupport-bent.Length
                let selectedChains = chains |> List.truncate chainCount
                [for rank in 0..maximumRoutesPerSupport-1 do
                    yield! selectedChains |> List.skip (min rank selectedChains.Length) |> List.truncate 1
                    yield! bent |> List.skip (min rank bent.Length) |> List.truncate 1]
                |> List.truncate maximumRoutesPerSupport
        let choice (goal: ConstructionGoal) index (parts: WalkerPlacement list) =
            {Step={Goal=goal.Id;Rule="planned-stock-chassis";Choice=identity parts;Dependencies=goal.Requires
                   Parts=parts |> List.map _.Id;Bodies=[ground];Cost=float index;Introduced=[];Bonds=[]}
             Introduces=[]}
        let expand (proof: ConstructionProof) _ =
            let selected = proof.Steps |> List.collect (fun step ->
                domains[step.Goal] |> List.find (fun parts -> identity parts=step.Choice))
            let structural,pins = split selected
            let gate code diagnostics = {Gate="chassis-planning";Outcome="reject";Code=code;Diagnostics=diagnostics}
            if not selected.IsEmpty && not(compatible structural pins) then
                let conflicts =
                    WalkerMotionSpace.firstConflicts 4 space ground selected
                    @ (WalkerMotionSpace.fixedConflicts selected selected |> List.truncate 4)
                    @ (WalkerMotionSpace.fixedConflicts selected occupied |> List.truncate 4)
                let incomplete = pins |> List.filter (covered structural >> not) |> List.map _.Id
                let occupiedShafts = pins |> List.collect (fun pin ->
                    shaftReservations |> List.filter (shaftsOverlap pin) |> List.map (fun other -> pin.Id,other.Id))
                BlockedBy(gate "incompatible-chassis-stock" [Realization.json {|conflicts=conflicts;incompletePins=incomplete;occupiedShafts=occupiedShafts|}],
                          proof.Steps |> List.map (fun step -> step.Goal,step.Choice))
            else
                match ConstructionSearch.openGoals proof with
                | next::_ when not next.External ->
                    if not(domains.ContainsKey next.Id) then
                        let index = internalGoals |> List.skip 2 |> List.findIndex (fun goal -> goal.Id=next.Id)
                        domains[next.Id] <- routes index
                    if domains[next.Id].IsEmpty then
                        FiniteDomainBlocked(gate "bounded-chassis-support-empty" [next.Id],
                                            proof.Steps |> List.map (fun step -> step.Goal,step.Choice))
                    else Branch(next.Id,domains[next.Id] |> List.mapi (choice next))
                | _ ->
                    let frictionPins = pins |> List.filter (fun pin -> (Catalog.get pin.Part).Connector=Some FrictionPin)
                    if (components frictionPins structural).Length<>1 then
                        BlockedBy(gate "disconnected-chassis" ["The selected structural members lack a complete friction-pin path."],
                                  proof.Steps |> List.map (fun step -> step.Goal,step.Choice))
                    else
                        let sourceGround = request.Source.Bodies |> List.find (fun body -> body.Body=ground)
                        let originalFrame,removed = WalkerPackaging.scaffold request
                        let fixedIds = fixedParts |> List.map _.Id |> Set.ofList
                        let oldBackbone = originalFrame |> List.filter (fun part -> not(fixedIds.Contains part.Id))
                        let fixedPinIds = fixedPins |> List.map _.Id |> Set.ofList
                        let untouchedMounts = mounts |> List.filter (fun pin ->
                            not(fixedPinIds.Contains pin.Id) && oldBackbone |> List.forall (WalkerStructural.engaged pin >> not))
                        let kept = sourceGround.Parts |> List.filter (fun part ->
                            removed.Contains part.Id || request.Targets |> List.exists (fun target -> target.Placement.Id=part.Id))
                        let source =
                            {request.Source with
                                Bodies=request.Source.Bodies |> List.map (fun body ->
                                    if body.Body=ground then {body with Parts=kept @ structural} else body)
                                Mounts=(request.Source.Mounts |> List.filter (fun part -> removed.Contains part.Id)) @ untouchedMounts @ pins}
                        Built(identity source,{CandidatePlan=plan;CandidateProof=proof;CandidateSource=source})
        let observe (state: ConstructionSearchState) proof _ =
            let current = ConstructionSearch.openGoals proof |> List.tryHead |> Option.map _.Id |> Option.defaultValue "frame-connectivity"
            progress |> Option.iter (fun emit ->
                emit {Phase="planning";Goal="frame";Rule="plan-shared-backbone-and-stock-supports"
                      Checked=state.Visited;Rejected=state.Rejections.Length;CacheHits=0
                      Current = $"{plan.Id.Substring(0,8)} / {current}"})
            inspect |> Option.iter (fun emit -> emit (fun () ->
                let parts = proof.Steps |> List.collect (fun step -> domains[step.Goal] |> List.find (fun parts -> identity parts=step.Choice))
                {Goal="frame";Rule="plan-shared-backbone-and-stock-supports/"+current
                 Fixed=fixedParts |> List.map WalkerMotionSpace.partEnvelope
                 Candidate=parts |> List.map WalkerMotionSpace.partEnvelope
                 Reserved=WalkerMotionSpace.envelopes space;Conflicts=[]
                 Checked=state.Visited;Rejected=state.Rejections.Length;CacheHits=0}))
        let initial = ConstructionSearch.create (identity(plan.Scope,plan.Id)) goals maximumRefinementStates 32
        let state,candidate = ConstructionSearch.nextObserved observe expand initial
        {Plan=plan;Search=state;Candidate=candidate}

    let private jointInterfaces space acceptsDrive context =
        let clear parts =
            WalkerMotionSpace.fits space context.Ground parts && acceptsDrive parts
            && WalkerMotionSpace.fitsFixed parts parts
        if clear context.FixedParts then [context] else
        let occupied = context.InterfacePins @ context.KeptMounts
        let alternatives support =
            let contacts =
                occupied |> List.collect (fun pin ->
                    support.Parts |> List.collect (fun part ->
                        WalkerStructural.engagedPorts pin part |> List.map (fun (_,position) -> pin,part.Id,position)))
            match contacts with
            | [] -> [support]
            | (_,_,pivot)::_ ->
                [0.0;Math.PI/2.0; -Math.PI/2.0;Math.PI] |> List.choose (fun angle ->
                    let turn = Rotation.aroundZ angle
                    let move position = Vec3.add pivot (Rotation.apply turn (Vec3.subtract position pivot))
                    let parts = support.Parts |> List.map (fun part ->
                        {part with Position=move part.Position
                                   Rotation={X=Rotation.apply turn part.Rotation.X
                                             Y=Rotation.apply turn part.Rotation.Y
                                             Z=Rotation.apply turn part.Rotation.Z}})
                    // A swivel may change free routing sockets, never a retained joint's socket or wall coverage.
                    let preservesJoints =
                        contacts |> List.forall (fun (pin,id,position) ->
                            let part = parts |> List.find (fun part -> part.Id=id)
                            WalkerStructural.engagedPorts pin part |> List.exists (fun (_,candidate) ->
                                Vec3.distance position candidate<1e-6 && WalkerConstruction.socketWallCovered pin part))
                    if preservesJoints && clear parts && WalkerMotionSpace.fitsFixed parts occupied then
                        Some {Parts=parts;Sockets=support.Sockets |> List.map (LDrawGeometry.rawPoint >> move >> point)}
                    else None)
                |> List.distinct
        let mutable visited = 0
        let rec arrangements selected remaining = seq {
            match remaining with
            | [] -> yield selected
            | support::rest when visited<maximumInterfaceStates ->
                for choice in alternatives support do
                    if visited<maximumInterfaceStates then
                        visited <- visited+1
                        let next = selected @ [choice]
                        if clear (next |> List.collect _.Parts) then
                            yield! arrangements next rest
            | _ -> ()
        }
        arrangements [] context.Supports |> Seq.truncate maximumInterfaceArrangements
        |> Seq.map (fun supports -> {context with Supports=supports;FixedParts=supports |> List.collect _.Parts})
        |> Seq.toList

    let internal refinements progress inspect request space acceptsDrive context =
        let retainedPins = context.KeptMounts |> List.filter (fun pin ->
            context.FixedParts |> List.filter (WalkerStructural.engaged pin) |> List.length = 2)
        let occupied = context.InterfacePins @ retainedPins
        jointInterfaces space acceptsDrive context
        |> Seq.collect (fun context ->
            plans request space context.Supports context.Prefix
            |> BoundedCandidates.toList
            |> Seq.map (refine progress inspect request space acceptsDrive context.FixedParts context.KeptMounts occupied))

    let planAndRefineProgressObserved progress inspect request =
        WalkerPackaging.validate request |> Result.bind (fun () ->
            Realization.screen request.Program 72 |> Result.bind (fun screened ->
                WalkerPackaging.motionSpace {request with Drive={request.Drive with Gears=[]}} screened
                |> Result.map (fun space -> refinements progress inspect request space (fun _ -> true) (interfaces request) |> Seq.toList)))

    let planAndRefine request = planAndRefineProgressObserved None None request
