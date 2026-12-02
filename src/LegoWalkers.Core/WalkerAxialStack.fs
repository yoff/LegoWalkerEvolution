namespace LegoWalkers

open System.Collections.Generic

type WalkerAxialStackPlanning = {
    Choices: BoundedCandidates<WalkerPackagingRequest>
    VisitedStates: int
    CompletedLayouts: int
    BoundReached: bool
    CompilerRejections: GateDecision list
    UnsupportedStacks: int
}

module WalkerAxialStack =
    let version = "joint-axial-stack-planning-v2"
    let maximumStates = 2048
    let maximumLayouts = 24
    let maximumAlternatives = 12
    let maximumConnectorStates = 128
    let private offsets = [0.0<ldu>;20.0<ldu>;-20.0<ldu>;40.0<ldu>;-40.0<ldu>]

    let plan (request: WalkerPackagingRequest) (screened: ScreenedMotion) =
        let source = request.Source
        let _,removed = WalkerPackaging.scaffold request
        let protectedBodies = WalkerStructural.protectedBodies request.Program
        let footParts = source.Feet |> List.collect WalkerFootChoice.contacts |> List.map _.Part |> Set.ofList
        let parts = source.Bodies |> List.collect _.Parts |> List.map (fun part -> part.Id,part) |> Map.ofList
        let center = source.Feet |> List.averageBy _.Depth
        let families =
            defaultArg source.LegFamilies [] |> List.collect (fun family ->
                family.Instances |> List.collect (fun instance ->
                    instance.Bodies |> List.map (fun binding -> binding.Body,(family.Id,binding.Role))))
            |> Map.ofList
        let groups = ResizeArray<(string * string) * (string * float) list>()
        for foot in request.Program.Feet |> List.sortBy _.Id do
            let members = WalkerLegFamilies.members request.Program foot.Id
            let contact = source.Feet |> List.find (fun choice -> choice.Foot=foot.Id)
            let direction = if contact.Depth<center then -1.0 else 1.0
            let passive =
                source.Bodies |> List.filter (fun body -> members.Contains body.Body)
                |> List.filter (fun body ->
                    not(protectedBodies.Contains body.Body)
                    && body.Parts |> List.forall (fun part -> not(removed.Contains part.Id))
                    && source.Connections |> List.filter (fun pivot ->
                        WalkerConstruction.members request.Program pivot |> List.contains body.Body)
                       |> List.forall (fun pivot -> (Catalog.get pivot.Placement.Part).Connector=Some FrictionlessPin)
                    && not(source.Mounts |> List.exists (fun pin -> body.Parts |> List.exists (WalkerStructural.engaged pin))))
            for body in passive do
                let key = Map.tryFind body.Body families |> Option.defaultValue (foot.Id,body.Body)
                groups.Add(key,body.Parts |> List.map (fun part -> part.Id,direction))
            let boundary =
                source.Connections |> List.filter (fun pivot ->
                    let bodies = WalkerConstruction.members request.Program pivot
                    bodies |> List.exists members.Contains
                    && bodies |> List.exists protectedBodies.Contains)
            let cranks =
                source.Bodies |> List.filter (fun body ->
                    protectedBodies.Contains body.Body && not(request.Program.Bodies |> List.find (fun motion -> motion.Id=body.Body) |> _.Grounded))
                |> List.collect _.Parts |> List.filter (fun part ->
                    not(removed.Contains part.Id) && (Catalog.gearTeeth part.Part).IsNone
                    && abs part.Rotation.Y.Z>0.999 && not(footParts.Contains part.Id)
                    && not(source.Mounts |> List.exists (fun pin -> WalkerStructural.engaged pin part))
                    && boundary |> List.exists (fun pivot ->
                        (Catalog.get pivot.Placement.Part).Connector=Some FrictionlessPin
                        && WalkerStructural.engaged pivot.Placement part))
            let family =
                defaultArg source.LegFamilies [] |> List.tryFind (fun family ->
                    family.Instances |> List.exists (fun instance -> instance.Foot=foot.Id))
                |> Option.map _.Id |> Option.defaultValue foot.Id
            if not cranks.IsEmpty then groups.Add((family,"@crank"),cranks |> List.map (fun part -> part.Id,direction))
        let groups =
            groups |> Seq.groupBy fst |> Seq.map (fun (key,entries) ->
                key,entries |> Seq.collect snd |> Seq.distinct |> Seq.toList)
            |> Seq.sortBy fst |> Seq.toList
        let movable = groups |> List.collect snd |> List.map fst |> Set.ofList
        let pinWalls =
            source.Connections |> List.filter (fun pivot -> (Catalog.get pivot.Placement.Part).Connector=Some FrictionlessPin)
            |> List.map (fun pivot ->
                pivot,source.Bodies |> List.collect _.Parts |> List.filter (WalkerStructural.engaged pivot.Placement))
        let maximumPinSpan =
            WalkerBuilder.defaultPolicy.PinOrder |> List.map (Catalog.shaftRange >> fun (low,high) -> high-low) |> List.max
        let feasible selected =
            pinWalls |> List.forall (fun (_,walls) ->
                let assigned =
                    walls |> List.choose (fun part ->
                        match Map.tryFind part.Id selected with
                        | Some depth -> Some(depth,Catalog.socketHalfThickness part.Part)
                        | None when not(movable.Contains part.Id) -> Some(part.Position.Z,Catalog.socketHalfThickness part.Part)
                        | None -> None)
                let separated =
                    assigned |> List.mapi (fun index (depth,half) ->
                        assigned |> List.skip (index+1) |> List.forall (fun (other,otherHalf) ->
                            abs(depth-other)>=half+otherHalf-1e-6)) |> List.forall id
                separated && (assigned.IsEmpty ||
                    (assigned |> List.map (fun (depth,half) -> depth+half) |> List.max)
                    - (assigned |> List.map (fun (depth,half) -> depth-half) |> List.min)<=maximumPinSpan+1e-6))
        let mutable visited,completed,unsupported = 0,0,0
        let mutable connectorBound,layerBound = false,false
        let errors = ResizeArray<GateDecision>()
        let layouts = ResizeArray<WalkerGenome>()
        let rebind (candidate: WalkerGenome) =
            let changed = candidate.Bodies |> List.collect _.Parts |> List.filter (fun part -> part<>parts[part.Id]) |> List.map _.Id |> Set.ofList
            let pivots = pinWalls |> List.filter (fun (_,walls) -> walls |> List.exists (fun part -> changed.Contains part.Id))
            let byId = candidate.Bodies |> List.collect _.Parts |> List.map (fun part -> part.Id,part) |> Map.ofList
            let mutable checkedStacks = 0
            let rec connect (remaining: (WalkerPivotChoice * WalkerPlacement list) list) (genome: WalkerGenome) =
                if checkedStacks>=maximumConnectorStates then connectorBound<-true;None else
                checkedStacks <- checkedStacks+1
                match remaining with
                | [] -> Some genome
                | (pivot,walls)::rest ->
                    let pending = rest |> List.map (fst >> _.Group) |> Set.ofList
                    WalkerConnectionGrammar.pinVariants request.Program source genome pivot
                    |> List.filter (fun choice ->
                        walls |> List.forall (fun part ->
                            WalkerStructural.engaged choice.Placement byId[part.Id]
                            && WalkerConstruction.socketWallCovered choice.Placement byId[part.Id]))
                    |> List.filter (fun choice ->
                        let occupied =
                            genome.Mounts @ (genome.Connections |> List.filter (fun other ->
                                other.Group<>choice.Group && not(pending.Contains other.Group)
                                && not(removed.Contains other.Placement.Id)) |> List.map _.Placement)
                        occupied |> List.forall (fun other ->
                            not(Catalog.shaftsOverlap choice.Placement.Part choice.Placement.Position choice.Placement.Rotation
                                    other.Part other.Position other.Rotation)))
                    |> List.truncate 4
                    |> List.tryPick (fun choice ->
                        let next =
                            {genome with
                                Connections=genome.Connections |> List.map (fun current ->
                                    if current.Group=choice.Group then choice else current)}
                        connect rest next)
            connect pivots candidate
        let rec search remaining selected layoutLimit =
            if visited<maximumStates && completed<layoutLimit then
                visited <- visited+1
                match remaining with
                | [] ->
                    completed <- completed+1
                    let bodies = source.Bodies |> List.map (fun body ->
                        {body with
                            Parts=body.Parts |> List.map (fun part ->
                                match Map.tryFind part.Id selected with
                                | Some depth -> {part with Position={part.Position with Z=depth}}
                                | None -> part)})
                    let feet =
                        selected |> Map.fold (fun feet id depth ->
                            feet |> List.map (WalkerFootChoice.shiftParts (Set.singleton id) (depth-parts[id].Position.Z))) source.Feet
                    match rebind {source with Bodies=bodies;Feet=feet} with
                    | None -> unsupported<-unsupported+1
                    | Some candidate ->
                        let depths = candidate.Feet |> List.collect WalkerFootChoice.contacts |> List.map _.Depth
                        if List.max depths-List.min depths<=1e-6 then
                            errors.Add {Gate="axial-stack-planning";Outcome="reject";Code="degenerate-axial-stance"
                                        Diagnostics=["A restacked stance must retain positive transverse width."]}
                        else
                            match WalkerRealization.compile screened candidate with
                            | Error gate -> errors.Add gate
                            | Ok _ -> layouts.Add candidate
                | (_,members)::rest ->
                    for offset in offsets do
                        let selected =
                            members |> List.fold (fun values (id,direction) ->
                                Map.add id (parts[id].Position.Z+direction*float offset) values) selected
                        let limit =
                            if remaining.Length=groups.Length then min maximumLayouts (completed+maximumLayouts/offsets.Length)
                            else layoutLimit
                        if feasible selected then search rest selected limit
            else layerBound <- true
        search groups Map.empty maximumLayouts
        let center = source.Feet |> List.averageBy _.Depth
        let compound = request.Drive.Gears |> List.countBy fst |> List.exists (fun (_,count) -> count>1)
        let planned =
            layouts |> Seq.collect (fun source ->
                let routes =
                    if compound then [request.Drive] else
                    request.Drive::([center;center-20.0;center+20.0] |> List.map (fun depth ->
                        {request.Drive with
                            Gears=request.Drive.Gears |> List.map (fun (body,gear) ->
                                body,{gear with Position={gear.Position with Z=depth}})}))
                routes |> List.collect (fun drive ->
                    WalkerPackaging.compactDriveStacks {request with Source=source;Drive=drive}))
            |> Seq.distinct |> Seq.toList
        // The inherited stack is reserved below; inheritance must not outrank axle reachability.
        let ranked =
            RankedCandidates.create (fun choice ->
                let unreachable,overlaps,span = WalkerPackaging.axialStackScore choice
                unreachable,overlaps,choice<>request,span) [planned;[request]]
        let crankIds = groups |> List.filter (fun ((_,role),_) -> role="@crank") |> List.collect snd |> List.map fst |> Set.ofList
        let crankKey (choice: WalkerPackagingRequest) =
            choice.Source.Bodies |> List.collect _.Parts |> List.filter (fun part -> crankIds.Contains part.Id)
            |> List.map (fun part -> part.Id,part.Position.Z)
        let representatives =
            ranked |> RankedCandidates.toList |> List.distinctBy crankKey
            |> List.truncate (maximumAlternatives-1)
        let choices = ranked |> RankedCandidates.bound maximumAlternatives (request::representatives |> List.distinct)
        {Choices=choices;VisitedStates=visited;CompletedLayouts=completed
         BoundReached=connectorBound || layerBound
         CompilerRejections=List.ofSeq errors;UnsupportedStacks=unsupported}
