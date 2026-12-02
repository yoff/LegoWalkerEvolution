namespace LegoWalkers

open LegoWalkers
open System.Text.Json
open System.Text.Json.Nodes
open System.Text.Json.Serialization.Metadata
open Microsoft.FSharp.Data.UnitSystems.SI.UnitSymbols
open Xunit

module WalkerPackagingTests =
    let private fixture () =
        let program,genome = WalkerSeeds.fourBar 2
        let unwrap result = Result.defaultWith (Realization.json >> failwith) result
        let screened = Realization.screen program 72 |> unwrap
        let realized = WalkerRealization.compile screened genome |> unwrap
        let shafts = program.Motor.Body::(program.Transmissions |> List.collect (fun t -> [t.Input;t.Output])) |> Set.ofList
        let gears = genome.Bodies |> List.collect (fun body ->
            body.Parts |> List.filter (fun p -> (Catalog.gearTeeth p.Part).IsSome)
            |> List.map (fun p -> body.Body,{p with Id="fresh-"+p.Id}))
        let bearings = genome.Connections |> List.filter (fun c -> (Catalog.get c.Placement.Part).Connector=Some Axle)
        let axles = bearings |> List.map (fun c ->
            let hinge = program.Hinges |> List.find (fun h -> h.Id=c.Hinges.Head)
            let body = if hinge.A.Body=realized.Assembly.Chassis then hinge.B.Body else hinge.A.Body
            body,{c.Placement with Id="fresh-"+c.Placement.Id})
        let removed =
            (genome.Bodies |> List.collect (fun b ->
                if shafts.Contains b.Body then
                    b.Parts |> List.filter (fun p -> (Catalog.gearTeeth p.Part).IsSome || p.Part="3713.dat" || p.Part="4265c.dat")
                    |> List.map _.Id
                else []))
            @ (bearings |> List.map (fun c -> c.Placement.Id))
        {Reference=program;Program=program;Source=genome
         Targets=genome.Bodies |> List.collect _.Parts |> List.filter (fun p ->
            List.contains p.Id ["payload-battery";"payload-receiver";genome.MotorPart])
                 |> List.map (fun p ->
                     let placed =
                         if p.Id=genome.MotorPart then {p with Position={p.Position with Z=p.Position.Z+20.0}}
                         elif p.Id="payload-receiver" then {p with Position={p.Position with Y=p.Position.Y-80.0}}
                         else p
                     {Placement=placed;ToleranceLdu=Vec3.zero})
         Drive={Root=program.Motor.Body;Gears=gears;Axles=axles;MotorClockScale=1.0;InternalCompoundBearings=false}
         ObsoletePartIds=removed;GroundClearance=None;FootConstructionGates=[];Balance=None}

    let private learnedConflictBefore forbidden request =
        let oracle = "checked-local-conflict"
        let initial = WalkerConstructionTheory.start request oracle 32 16
        let expand = WalkerConstructionTheory.expansion request oracle
        let rec select proof =
            Assert.True(proof.Steps.Length<initial.MaximumStates,"Expected a bounded producer-scoped conflict.")
            match expand proof (ConstructionSearch.knowledge initial) with
            | Branch(goal,choices) ->
                Assert.False(forbidden goal,$"Conflict was not detected before {goal}.")
                let choice =
                    if goal="axial-stack" then choices |> List.find (fun choice -> choice.Step.Choice=Export.sha256(Realization.json request))
                    else List.head choices
                select (ConstructionSearch.apply proof choice)
            | BlockedBy(gate,bindings) -> proof,gate,bindings
            | _ -> failwith "Expected a producer-scoped conflict."
        let proof,gate,bindings = select initial.Frontier.Head
        let learned,witness = ConstructionSearch.next expand {initial with Frontier=[proof]}
        Assert.True(witness.IsNone)
        let nogood = Assert.Single learned.Nogoods
        Assert.Equal("local-predicate",nogood.Feedback.Authority)
        Assert.Equal<(string * string) list>(bindings,nogood.Bindings)
        Assert.Equal(initial.Scope,nogood.Feedback.Scope)
        gate,bindings

    [<Fact>]
    let ``collar rims keep phase independent conservative clearance without hiding penetration`` () =
        let collar = {Id="collar";Part="3713.dat";Color=8;Position=Vec3.zero;Rotation=Rotation.identity}
        let beam x = {Id="bearing";Part="32523.dat";Color=7;Position=Vec3.create x 0 0
                      Rotation=Rotation.beam (Vec3.create 0 1 0)}
        for angle in [0.0;System.Math.PI/4.0;System.Math.PI/2.0;1.7] do
            let rotated = {collar with Rotation=Rotation.aroundZ angle}
            Assert.True(WalkerMotionSpace.fitsFixed [rotated] [beam 20.0])
            Assert.False(WalkerMotionSpace.fitsFixed [rotated] [beam 17.0])
            let envelope = WalkerMotionSpace.partEnvelope rotated
            Assert.InRange(envelope.High.X,9.0009,9.0011)

    [<Fact>]
    let ``bearing stack choices seat retained collars on actual coaxial frame walls`` () =
        let request = fixture ()
        let body,gear = request.Drive.Gears |> List.find (fun (body,_) -> body<>request.Drive.Root)
        let collar = request.Source.Bodies |> List.find (fun choice -> choice.Body=body) |> _.Parts
                     |> List.find (fun part -> part.Part="3713.dat" && part.Position.Z<gear.Position.Z)
        let wall = {Id="stack-bearing";Part="32523.dat";Color=7;Position={gear.Position with Z=5.0}
                    Rotation=Rotation.beam (Vec3.create 1 0 0)}
        let ground = request.Program.Bodies |> List.find _.Grounded |> _.Id
        let bodies = request.Source.Bodies |> List.map (fun choice ->
            if choice.Body=ground then {choice with Parts=[wall]}
            elif choice.Body=body then {choice with Parts=[collar]} else choice)
        let request =
            {request with
                Source={request.Source with Bodies=bodies}
                ObsoletePartIds=request.ObsoletePartIds |> List.filter ((<>) collar.Id)
                Drive={request.Drive with Gears=[body,gear]}}
        let options = WalkerPackaging.bearingStackOptions request
        Assert.Contains(request.Source,options)
        let collars = options |> List.map (fun source ->
            source.Bodies |> List.find (fun choice -> choice.Body=body) |> _.Parts |> List.find (fun part -> part.Id=collar.Id))
        Assert.Contains(collars,fun part -> part.Position.Z=25.0)
        Assert.Contains(collars,fun part -> part.Position.Z= -15.0)
        for part in collars |> List.filter ((<>) collar) do
            Assert.Equal(collar.Part,part.Part)
            Assert.Equal(collar.Rotation,part.Rotation)
            Assert.Equal(collar.Position.X,part.Position.X)
            Assert.Equal(collar.Position.Y,part.Position.Y)
            Assert.True(WalkerMotionSpace.fitsFixed [part] [wall;gear])
        let offAxis = {wall with Position={wall.Position with X=wall.Position.X+1.0}}
        let source =
            {request.Source with
                Bodies=request.Source.Bodies |> List.map (fun choice ->
                    if choice.Body=ground then {choice with Parts=[offAxis]} else choice)}
        Assert.Equal<WalkerGenome list>([source],WalkerPackaging.bearingStackOptions {request with Source=source})

    [<Fact>]
    let ``joint Jansen stacks open sampled axle clearance with real pins and unchanged planar motion`` () =
        let unwrap result = Result.defaultWith (Realization.json >> failwith) result
        let program,source = JansenSeeds.sharedWalker 4
        let screened = Realization.screen program 72 |> unwrap
        let request = WalkerPackaging.rebuildRequest screened source
        let planned = WalkerAxialStack.plan request screened
        let choices = planned.Choices |> BoundedCandidates.toList
        let original = source.Bodies |> List.collect _.Parts |> List.map (fun part -> part.Id,part) |> Map.ofList
        Assert.Contains(request,choices)
        Assert.InRange(planned.VisitedStates,1,WalkerAxialStack.maximumStates)
        Assert.InRange(planned.CompletedLayouts,1,WalkerAxialStack.maximumLayouts)
        Assert.InRange(choices.Length,2,WalkerAxialStack.maximumAlternatives)
        Assert.Contains(choices,fun choice ->
            choice.Source.Bodies |> List.collect _.Parts |> List.exists (fun part ->
                part.Part="6632.dat" && part.Position.Z<>original[part.Id].Position.Z))
        let ground = program.Bodies |> List.find _.Grounded |> _.Id
        let depths (pin: WalkerPlacement) (part: WalkerPlacement) =
            (Catalog.get part.Part).Ports |> List.choose (fun port ->
                let point = Vec3.add part.Position (Rotation.apply part.Rotation port.Position)
                let axis = Rotation.apply part.Rotation port.Axis
                if abs axis.Z>0.999 && abs(point.X-pin.Position.X)<1e-6 && abs(point.Y-pin.Position.Y)<1e-6 then
                    Some(Vec3.dot (Vec3.subtract point pin.Position) pin.Rotation.X)
                else None)
        for choice in choices do
            Assert.Equal(request.Program,choice.Program)
            Assert.Equal(source.Bodies |> List.find (fun body -> body.Body=ground),
                         choice.Source.Bodies |> List.find (fun body -> body.Body=ground))
            WalkerRealization.compile screened choice.Source |> unwrap |> ignore
            let parts = choice.Source.Bodies |> List.collect _.Parts |> List.map (fun part -> part.Id,part) |> Map.ofList
            for KeyValue(id,part) in parts do
                Assert.Equal({original[id] with Position={original[id].Position with Z=part.Position.Z}},part)
            for foot in choice.Source.Feet do
                let before = source.Feet |> List.find (fun original -> original.Foot=foot.Foot)
                Assert.Equal(parts[foot.Part].Position.Z-original[foot.Part].Position.Z,foot.Depth-before.Depth)
            for pivot in choice.Source.Connections |> List.filter (fun pivot -> (Catalog.get pivot.Placement.Part).Connector=Some FrictionlessPin) do
                let before = source.Connections |> List.find (fun original -> original.Group=pivot.Group)
                let oldLow,oldHigh = Catalog.shaftRange before.Placement.Part
                let low,high = Catalog.shaftRange pivot.Placement.Part
                let required =
                    original |> Map.toList |> List.filter (fun (_,part) ->
                        depths before.Placement part |> List.exists (fun depth -> depth>=oldLow-1e-6 && depth<=oldHigh+1e-6))
                for id,_ in required do
                    let half = Catalog.socketHalfThickness parts[id].Part
                    Assert.Contains(depths pivot.Placement parts[id],fun depth ->
                        depth-half>=low-1e-6 && depth+half<=high+1e-6)
        let axle = request.Drive.Axles |> List.find (fun (body,_) -> body="shaft-1") |> snd
        let axle = {axle with Part="44294.dat";Position={axle.Position with Z=60.0}}
        let oldSpace = WalkerMotionSpace.reserve screened source |> unwrap
        Assert.False(WalkerMotionSpace.fits oldSpace "shaft-1" [axle])
        Assert.Contains(choices,fun choice ->
            let space = WalkerMotionSpace.reserve screened choice.Source |> unwrap
            WalkerMotionSpace.fits space "shaft-1" [axle])

    [<Fact>]
    let ``full Jansen search reaches a drive with real axle domains in fewer than one hundred states`` () =
        let unwrap result = Result.defaultWith (Realization.json >> failwith) result
        let program,source = JansenSeeds.sharedWalker 4
        let request = WalkerPackaging.rebuildRequest (Realization.screen program 72 |> unwrap) source
        let request =
            {request with
                Targets=request.Targets |> List.map (fun target ->
                    let tolerance =
                        if target.Placement.Id=source.MotorPart then Vec3.create 0 0 240
                        else Vec3.create 240 240 240
                    {target with ToleranceLdu=tolerance})}
        let oracle = "bounded-drive-coverage"
        let expand = WalkerConstructionTheory.expansion request oracle
        let mutable state = WalkerConstructionTheory.start request oracle 99 64
        let mutable qualifying = None
        let observe (state: ConstructionSearchState) (proof: ConstructionProof) outcome =
            match outcome with
            // Frame production runs the selected drive's sampled, hardware-clear axle domains first.
            | Some(Branch("frame",choices)) when not choices.IsEmpty ->
                qualifying <- Some(state.Visited,proof)
            | _ -> ()
        while qualifying.IsNone && state.Visited<99 && (not state.Frontier.IsEmpty || not state.Deferred.IsEmpty) do
            let next,witness =
                ConstructionSearch.nextObserved observe expand {state with MaximumStates=state.Visited+1}
            Assert.True(witness.IsNone,"Coverage must be measured before completing the construction.")
            state <- next
        Assert.True(qualifying.IsSome,$"No axle-feasible selected drive after {state.Visited} actual states.")
        let visited,proof = qualifying.Value
        Assert.InRange(visited,1,99)
        Assert.Equal<string list>(["motor-layout";"axial-stack";"walking";"targets";"drive"],proof.Steps |> List.map _.Goal)
        let continued,_ = ConstructionSearch.next expand {state with MaximumStates=state.Visited+1}
        Assert.Contains(continued.Domains,fun domain -> domain.Goal="motor-mount")

    [<Fact>]
    let ``axial stance changes refresh the transverse support estimate`` () =
        let request = fixture ()
        let model =
            {TotalMassKg=0.5<kg>;CenterOfMassLdu=Vec3.create 100 -50 60
             SupportCenterLdu=Vec3.create 200 -50 60;SupportHalfSpanLdu=Vec3.create 200 0 135
             Components=[];ScaffoldComponents=None}
        let source = {request.Source with Feet=List.map2 (fun foot depth -> {foot with Depth=depth}) request.Source.Feet [20.0;100.0]}
        let corrected = WalkerScaffold.balanceForSource {request with Balance=Some model} source |> Option.get
        Assert.Equal(40.0,corrected.SupportHalfSpanLdu.Z)
        Assert.Equal(60.0,corrected.SupportCenterLdu.Z)

    [<Fact>]
    let ``retained collar load walls cannot be accepted beyond catalog axle reach`` () =
        let request = fixture ()
        let body,gear = request.Drive.Gears |> List.find (fun (body,_) -> body<>request.Drive.Root)
        let collar = {gear with Id="unreachable-collar";Part="3713.dat";Position={gear.Position with Z=600.0}}
        let source =
            {request.Source with
                Bodies=request.Source.Bodies |> List.map (fun choice ->
                    if choice.Body=body then {choice with Parts=collar::choice.Parts} else choice)}
        let attempts = WalkerPackaging.realize {request with Source=source} 1
        Assert.All(attempts,fun attempt -> Assert.True(attempt.Construction.IsNone))
        Assert.Contains(attempts |> List.collect _.Gates,fun gate -> gate.Code="unsupported-output-axle-span")

    [<Fact>]
    let ``unreachable later shaft learns its wall span before motor and earlier axle choices`` () =
        let request = fixture ()
        let body,gear = request.Drive.Gears |> List.find (fun (body,_) -> body<>request.Drive.Root)
        let load = {gear with Id="unreachable-later-load";Part="3713.dat";Position={gear.Position with Z=600.0}}
        let source =
            {request.Source with
                Bodies=request.Source.Bodies |> List.map (fun choice ->
                    if choice.Body=body then {choice with Parts=load::choice.Parts} else choice)}
        let request = {request with Source=source}
        let gate,bindings = learnedConflictBefore (fun goal -> goal="motor-mount" || goal.StartsWith "axle-") request
        Assert.Equal("unsupported-output-axle-span",gate.Code)
        Assert.Equal<Set<string>>(set ["motor-layout";"axial-stack";"walking";"targets";"drive"],bindings |> List.map fst |> Set.ofList)
        use details = JsonDocument.Parse gate.Diagnostics[1]
        Assert.Equal(body,details.RootElement.GetProperty("body").GetString())
        let minimum = details.RootElement.GetProperty("minimumLdu").GetDouble()
        let maximum = details.RootElement.GetProperty("maximumLdu").GetDouble()
        let reach = Catalog.axleParts |> List.map (Catalog.shaftRange >> fun (low,high) -> high-low) |> List.max
        Assert.True(maximum-minimum>reach)
        let wall =
            details.RootElement.GetProperty("walls").EnumerateArray()
            |> Seq.find (fun wall -> wall.GetProperty("part").GetString()=load.Id)
        let half = Catalog.socketHalfThickness load.Part
        let loadDepths = wall.GetProperty("depthsLdu").EnumerateArray() |> Seq.map _.GetDouble() |> Seq.toList
        Assert.Equal<float list>([load.Position.Z-half;load.Position.Z+half],loadDepths)
        Assert.True(minimum<=List.min loadDepths && maximum>=List.max loadDepths)

    [<Fact>]
    let ``retained interface overlap learns selected producers before motor and axle enumeration`` () =
        let request = fixture ()
        let screened = Realization.screen request.Program 72 |> Result.defaultWith (Realization.json >> failwith)
        let healthy = WalkerPackaging.walkingInterfaceConflicts request screened |> Result.defaultWith (Realization.json >> failwith)
        Assert.Empty healthy
        let ground = request.Program.Bodies |> List.find _.Grounded |> _.Id
        let moving = request.Source.Bodies |> List.filter (fun body -> body.Body<>ground) |> List.collect _.Parts
                     |> List.find (fun part ->
                         List.contains part.Part ["32523.dat";"32316.dat";"32524.dat";"32525.dat";"32526.dat";"32271.dat";"32063.dat";"6632.dat"])
        let collider = {moving with Id="fixed-interference"}
        let source =
            {request.Source with
                Bodies=request.Source.Bodies |> List.map (fun body ->
                    if body.Body=ground then {body with Parts=collider::body.Parts} else body)}
        let request = {request with Source=source}
        let gate,bindings = learnedConflictBefore (fun goal -> goal="motor-mount" || goal.StartsWith "axle-") request
        Assert.Equal("retained-interface-stock-overlap",gate.Code)
        Assert.Equal<Set<string>>(set ["motor-layout";"axial-stack";"targets";"drive";"frame";"walking"],bindings |> List.map fst |> Set.ofList)

    [<Fact>]
    let ``motor layout choices reroot only same signed rate shafts and preserve solved gait`` () =
        let program,genome = WalkerSeeds.fourBar 4
        let unwrap result = result |> Result.defaultWith (Realization.json >> failwith)
        let screened = Realization.screen program 72 |> unwrap
        let request = WalkerPackaging.rebuildRequest screened genome
        let layouts = WalkerConstructionTheory.motorLayoutOptions request
        Assert.Contains(request,layouts)
        Assert.True(layouts |> List.exists (fun layout -> layout.Drive.Root<>request.Drive.Root))
        Assert.Contains(layouts,fun layout ->
            (layout.Targets |> List.find (fun target -> target.Placement.Id=genome.MotorPart)).Placement.Rotation.Z.Z<0.0)
        for layout in layouts do
            Assert.Equal(request.Reference,layout.Reference)
            Assert.Equal(request.Source.Speed,layout.Source.Speed)
            Assert.Equal(request.Source.MaxTorque,layout.Source.MaxTorque)
            Assert.Equal(1.0,layout.Drive.MotorClockScale)
            Assert.Equal(Realization.mechanismId layout.Program,layout.Source.MechanismId)
            let solved = Realization.screen layout.Program 72 |> unwrap
            for before,after in List.zip screened.Frames solved.Frames do
                for body in program.Bodies do
                    Assert.True(Vec3.distance before.Poses[body.Id].Origin after.Poses[body.Id].Origin<1e-5)
                    let delta = before.Poses[body.Id].Angle-after.Poses[body.Id].Angle
                    Assert.True(abs(atan2 (sin delta) (cos delta))<1e-6)
        let targets = request.Targets |> List.map (fun target -> {target with ToleranceLdu=Vec3.zero})
        let pinned = {request with Targets=targets}
        Assert.Equal<WalkerPackagingRequest list>([pinned],WalkerConstructionTheory.motorLayoutOptions pinned)
        let gearedClock = {request with Drive={request.Drive with MotorClockScale=0.5}}
        Assert.Equal<WalkerPackagingRequest list>([gearedClock],WalkerConstructionTheory.motorLayoutOptions gearedClock)

    [<Fact>]
    let ``inherited motor layout competes by score rather than being appended last`` () =
        let program,genome = WalkerSeeds.fourBar 4
        let screened = Realization.screen program 72 |> Result.defaultWith (Realization.json >> failwith)
        let request = WalkerPackaging.rebuildRequest screened genome
        let original = genome.Bodies |> List.collect _.Parts |> List.find (fun p -> p.Id=genome.MotorPart)
        let massCenter = Vec3.add original.Position (Rotation.apply original.Rotation (Vec3.create 0 0 60))
        let targets = request.Targets |> List.map (fun target ->
            if target.Placement.Id=original.Id then
                {target with Placement={target.Placement with Position={original.Position with Z=0.0}}
                             ToleranceLdu=Vec3.create 0 0 1}
            else target)
        let model =
            {TotalMassKg=1.0<kg>;CenterOfMassLdu=massCenter
             SupportCenterLdu={original.Position with Z=60.0};SupportHalfSpanLdu=Vec3.create 100 0 100
             Components=[{Part=original.Id;MassKg=1.0<kg>;CenterLdu=massCenter}];ScaffoldComponents=None}
        let request = {request with Targets=targets;Balance=Some model}
        Assert.NotEmpty(WalkerConstructionTheory.motorDriveOptions request)
        let layouts = WalkerConstructionTheory.motorLayoutOptions request
        Assert.True(layouts.Length>1)
        Assert.Equal(request,layouts.Head)
        Assert.Equal(0.0,WalkerConstructionTheory.layoutScore request request.Targets,9)
        Assert.All(layouts.Tail,fun layout ->
            Assert.True(WalkerConstructionTheory.layoutScore layout layout.Targets>0.0))
        let blockedTargets = targets |> List.map (fun target ->
            if target.Placement.Id=original.Id then
                {target with Placement={target.Placement with Position=Vec3.add target.Placement.Position (Vec3.create 1 0 0)}}
            else target)
        let blocked =
            {request with Targets=blockedTargets
                          Balance=Some {model with SupportCenterLdu=Vec3.add model.SupportCenterLdu (Vec3.create 1 0 0)}}
        Assert.Empty(WalkerConstructionTheory.motorDriveOptions blocked)
        Assert.Equal(0.0,WalkerConstructionTheory.layoutScore blocked blocked.Targets,9)
        let blockedLayouts = WalkerConstructionTheory.motorLayoutOptions blocked
        Assert.Equal(layouts.Length,blockedLayouts.Length)
        Assert.Equal(blocked,List.last blockedLayouts)

    [<Fact>]
    let ``early motor facing ranking uses bounded drive compatible placements not nominal offsets`` () =
        let program,genome = WalkerSeeds.fourBar 4
        let screened = Realization.screen program 72 |> Result.defaultWith (Realization.json >> failwith)
        let request = WalkerPackaging.rebuildRequest screened genome
        let original = genome.Bodies |> List.collect _.Parts |> List.find (fun p -> p.Id=genome.MotorPart)
        let massCenter = Vec3.add original.Position (Rotation.apply original.Rotation (Vec3.create 0 0 60))
        let model =
            {TotalMassKg=1.0<kg>;CenterOfMassLdu=massCenter
             SupportCenterLdu={original.Position with Z=90.0};SupportHalfSpanLdu=Vec3.create 100 0 100
             Components=[{Part=original.Id;MassKg=1.0<kg>;CenterLdu=massCenter}];ScaffoldComponents=None}
        let request = {request with Balance=Some model}
        let layouts = WalkerConstructionTheory.motorLayoutOptions request
        let motor (layout: WalkerPackagingRequest) =
            layout.Targets |> List.find (fun target -> target.Placement.Id=original.Id) |> _.Placement
        let selected = layouts.Head
        Assert.Equal(request.Drive.Root,selected.Drive.Root)
        Assert.Equal(-1.0,(motor selected).Rotation.Z.Z)
        let forward = layouts |> List.find (fun layout ->
            layout.Drive.Root=selected.Drive.Root && (motor layout).Rotation.Z.Z=1.0)
        let forwardNominal = WalkerConstructionTheory.layoutScore forward forward.Targets
        let selectedNominal = WalkerConstructionTheory.layoutScore selected selected.Targets
        Assert.True(forwardNominal < selectedNominal)
        let best layout =
            WalkerConstructionTheory.targetOptions layout
            |> List.filter (fun targets ->
                not(List.isEmpty(WalkerConstructionTheory.motorDriveOptions {layout with Targets=targets})))
            |> List.minBy (WalkerConstructionTheory.layoutScore layout)
        let targets = best selected
        Assert.Equal(0.09,WalkerConstructionTheory.layoutScore selected targets,9)
        Assert.Equal(WalkerConstructionTheory.layoutScore forward (best forward),
                     WalkerConstructionTheory.layoutScore selected targets,9)
        Assert.NotEqual<WalkerComponentTarget list>(selected.Targets,targets)
        Assert.Equal(-30.0,(motor selected).Position.Z)
        Assert.Equal(Vec3.create 0 0 240,
                     (selected.Targets |> List.find (fun target -> target.Placement.Id=original.Id)).ToleranceLdu)

    [<Fact>]
    let ``compatibility propagation regenerates blocked truncated pools but reuses surviving routes`` () =
        let pin id x = {Id=id;Part="4459.dat";Color=8;Position=Vec3.create x 0 0
                        Rotation={X=Vec3.create 0 0 1;Y=Vec3.create 1 0 0;Z=Vec3.create 0 1 0}}
        let occupied,blocked,clear = pin "occupied" 0,pin "blocked" 0,pin "clear" 40
        let mutable regenerations = 0
        let domain routes = RankedCandidates.create (fun _ -> ()) [routes] |> RankedCandidates.bound 8 []
        let regenerate routes () = regenerations<-regenerations+1;domain routes
        Assert.True(WalkerPackaging.supportCandidatesCompatible [occupied] (domain [[],[clear]]) [] (regenerate []))
        Assert.Equal(0,regenerations)
        Assert.True(WalkerPackaging.supportCandidatesCompatible [occupied] (domain [[],[blocked]]) [] (regenerate [[],[clear]]))
        Assert.Equal(1,regenerations)
        Assert.False(WalkerPackaging.supportCandidatesCompatible [occupied] (domain [[],[blocked]]) [] (regenerate []))
        Assert.Equal(2,regenerations)
        Assert.False(WalkerPackaging.supportCandidatesCompatible [occupied] (domain [[],[clear]]) [blocked] (regenerate [[],[clear]]))
        Assert.Equal(2,regenerations)

    [<Fact>]
    let ``route inspection exposes constraint geometry while preserving bounded search`` () =
        let request = fixture ()
        let initial = WalkerConstructionTheory.start request "inspection-oracle" 16 16
        let expected,witness = WalkerConstructionTheory.advance request "inspection-oracle" initial
        let inspections = ResizeArray<WalkerConstructionInspection>()
        let progress = ResizeArray<WalkerConstructionProgress>()
        let actual,observed =
            ConstructionSearch.nextObserved (fun _ _ _ -> ())
                (WalkerConstructionTheory.expansionProgressObserved (Some progress.Add) None
                    (Some(fun produce -> inspections.Add(produce ()))) request "inspection-oracle") initial
        Assert.Equal(expected,actual)
        Assert.Equal(witness |> Option.map _.Realized.AssemblyId,observed |> Option.map _.Realized.AssemblyId)
        Assert.NotEmpty inspections
        Assert.True(inspections |> Seq.exists (fun entry -> entry.Goal.Contains "support" || entry.Rule.Contains "route"))
        Assert.True(inspections |> Seq.exists (fun entry -> not entry.Candidate.IsEmpty && not entry.Reserved.IsEmpty))
        Assert.True(inspections |> Seq.exists (fun entry -> entry.Rejected>0))
        Assert.Contains(progress,fun entry -> entry.Phase="preparing" && entry.Current.Contains "Sampling")
        Assert.Contains(progress,fun entry -> entry.Phase="enumerating" && entry.Checked>0 && entry.Current<>"")

    [<Fact>]
    let ``three beam support closes axial reach using legal covered friction pins`` () =
        let anchor,socket = Vec3.create 0 0 100,Vec3.create 120 0 210
        let routes = WalkerPackaging.supportRoutes 1 "extended" [anchor] [] socket socket.Z
        Assert.NotEmpty routes
        for parts,pins in routes do
            Assert.Equal(3,parts.Length)
            Assert.Equal(3,pins.Length)
            let sockets = anchor::(parts |> List.collect (fun part ->
                (Catalog.get part.Part).Ports |> List.map (fun port ->
                    Vec3.add part.Position (Rotation.apply part.Rotation port.Position))))
            for pin in pins do
                let low,high = Catalog.shaftRange pin.Part
                let engaged = sockets |> List.distinct |> List.filter (fun socket ->
                    let delta = Vec3.subtract socket pin.Position
                    Vec3.length(Vec3.cross delta pin.Rotation.X)<1e-6
                    && Vec3.dot delta pin.Rotation.X>=low && Vec3.dot delta pin.Rotation.X<=high)
                Assert.Equal(2,engaged.Length)
                for socket in engaged do
                    let along = Vec3.dot (Vec3.subtract socket pin.Position) pin.Rotation.X
                    Assert.True(along-10.0>=low-1e-6 && along+10.0<=high+1e-6)
                Assert.Equal(0,WalkerPackaging.contactCapacityDeficit pin parts 0)
        Assert.Empty(WalkerPackaging.supportRoutes 1 "too-far" [anchor] [] {socket with Z=320.0} 320.0)

    [<Fact>]
    let ``bounded support can turn away from an occupied anchor before reaching the bearing plane`` () =
        let anchor,socket = Vec3.create 0 0 120,Vec3.create 120 0 210
        let template = (fixture ()).Drive.Gears.Head |> snd
        let occupied = {template with
                            Part="4459.dat";Position=Vec3.create 0 0 155
                            Rotation={X=Vec3.create 0 0 1;Y=Vec3.create 1 0 0;Z=Vec3.create 0 1 0}}
        let routes = WalkerPackaging.supportRoutes 1 "around-pin" [anchor] [occupied] socket socket.Z
        Assert.NotEmpty routes
        for parts,pins in routes do
            Assert.InRange(parts.Length,4,5)
            Assert.Equal(parts.Length,pins.Length)
            for pin in pins do
                Assert.False(Catalog.shaftsOverlap pin.Part pin.Position pin.Rotation occupied.Part occupied.Position occupied.Rotation)

    [<Fact>]
    let ``extended bracket bonds include every bridge pin and mount the final beam`` () =
        let prefix = "packaging-payload-battery-0"
        let anchor,socket = Vec3.create 0 0 100,Vec3.create 120 0 210
        let parts,pins = WalkerPackaging.supportRoutes 1 prefix [anchor] [] socket socket.Z |> List.head
        let frame = {parts.Head with Id="frame-anchor";Position={parts.Head.Position with Z=anchor.Z}}
        let last = parts |> List.last
        let target = {last with Id="payload-battery";Position={last.Position with Z=230.0}}
        let mount = {pins.Head with
                        Id=prefix+"-mount-pin";Part="4459.dat";Position=Vec3.create 120 0 220}
        let bonds = WalkerConstructionTheory.bracketBonds prefix (parts @ pins @ [mount]) [frame] [target]
        Assert.Equal(pins.Length+1,bonds.Length)
        let mountBond = bonds |> List.find (fun b -> b.Connector=mount.Id)
        Assert.Equal(last.Id,mountBond.PartA)
        Assert.Equal(target.Id,mountBond.PartB)
        for pin in pins do Assert.Single(bonds |> List.filter (fun b -> b.Connector=pin.Id)) |> ignore

    [<Fact>]
    let ``bearing stack keeps existing collars instead of putting a beam through them`` () =
        let request = fixture ()
        let body,gear = request.Drive.Gears.Head
        let collar = {gear with Id="retained-stack-collar";Part="3713.dat";Position={gear.Position with Z=gear.Position.Z-20.0}}
        let source =
            {request.Source with
                Bodies=request.Source.Bodies |> List.map (fun b ->
                    if b.Body=body then {b with Parts=b.Parts @ [collar]} else b)}
        let request = {request with Source=source}
        let planes = WalkerPackaging.driveBearingPlanes request body [gear]
        Assert.Equal<float list>([gear.Position.Z-40.0;gear.Position.Z+20.0],planes)
        Assert.All(planes,fun plane -> Assert.True(abs(plane-collar.Position.Z)>=20.0-1e-6))
        Assert.Contains(collar,(request.Source.Bodies |> List.find (fun b -> b.Body=body)).Parts)

    [<Fact>]
    let ``wide reduction gear reserves clearance from bearing beam faces`` () =
        let gear = (fixture ()).Drive.Gears.Head |> snd
        let gears = [{gear with Part="3648b.dat";Position={gear.Position with Z=100.0}};
                     {gear with Id=gear.Id+"-compound";Part="3649.dat";Position={gear.Position with Z=220.0}}]
        Assert.Equal<float list>([80.0;120.0;190.0;250.0],WalkerPackaging.bearingPlanes false gears)
        Assert.Equal<float list>([120.0;190.0],WalkerPackaging.bearingPlanes true gears)
        Assert.Equal(10.0,220.0-10.0-(190.0+10.0))
        Assert.Throws<System.ArgumentException>(fun () ->
            WalkerPackaging.bearingPlanes true [gears[0];{gears[1] with Position={gears[1].Position with Z=160.0}}] |> ignore) |> ignore

    [<Fact>]
    let ``scoped motor reduction moves only the root mesh and preserves downstream gear ratio`` () =
        let request = fixture ()
        Assert.Equal(request,WalkerConstructionTheory.withMotorReduction 1 request)
        Assert.Throws<System.ArgumentException>(fun () -> WalkerConstructionTheory.withMotorReduction 2 request |> ignore) |> ignore
        let edge = request.Program.Transmissions |> List.find (fun t -> t.Input=request.Drive.Root)
        let root = request.Drive.Gears |> List.find (fun (body,_) -> body=edge.Input) |> snd
        let gears = request.Drive.Gears |> List.map (fun (body,gear) ->
            if body=edge.Input then body,{gear with Part="3648b.dat"}
            elif body=edge.Output then body,{gear with Part="3648b.dat";Position={root.Position with X=root.Position.X+60.0}}
            else body,gear)
        let request = {request with Drive={request.Drive with Gears=gears}}
        let reduced = WalkerConstructionTheory.withMotorReduction 5 request
        Assert.Equal(request.Reference,reduced.Reference)
        Assert.Equal(request.Source,reduced.Source)
        Assert.Equal<WalkerComponentTarget list>(request.Targets,reduced.Targets)
        Assert.Equal<(string * WalkerPlacement) list>(request.Drive.Axles,reduced.Drive.Axles)
        Assert.Equal(request.Drive.MotorClockScale*5.0,reduced.Drive.MotorClockScale)
        let replacement = reduced.Program.Transmissions |> List.find (fun t -> t.Input=edge.Input)
        Assert.Equal(edge.Ratio/5.0,replacement.Ratio)
        Assert.Equal<MotionTransmission list>(request.Program.Transmissions |> List.filter (fun t -> t<>edge),
                     reduced.Program.Transmissions |> List.filter (fun t -> t<>replacement))
        let reducedRoot = reduced.Drive.Gears |> List.find (fun (body,_) -> body=edge.Input) |> snd
        Assert.Equal("3647.dat",reducedRoot.Part)
        Assert.Equal(root.Position.Z+80.0,reducedRoot.Position.Z)
        let routes = WalkerConstructionTheory.driveOptions reduced @ WalkerConstructionTheory.motorDriveOptions reduced
                     |> List.distinctBy (fun route -> route.Drive)
        Assert.NotEmpty routes
        for route in routes do
            let root = route.Drive.Gears |> List.find (fun (body,_) -> body=edge.Input) |> snd
            let output = route.Drive.Gears |> List.filter (fun (body,_) -> body=edge.Output) |> List.map snd
            for gear in output do
                Assert.Equal((if abs(gear.Position.Z-root.Position.Z)<1e-6 then "3649.dat" else "3648b.dat"),gear.Part)
            for transmission in route.Program.Transmissions do
                let pairs = [for bodyA,a in route.Drive.Gears do
                                for bodyB,b in route.Drive.Gears do
                                    if bodyA=transmission.Input && bodyB=transmission.Output
                                       && Catalog.matchesSpurMesh transmission.Ratio a.Part a.Position b.Part b.Position then yield a,b]
                Assert.Single pairs |> ignore
        Assert.Throws<System.ArgumentException>(fun () -> WalkerConstructionTheory.withMotorReduction 5 reduced |> ignore) |> ignore

    [<Fact>]
    let ``axial motor alternatives respect tolerance and retain the original placement`` () =
        let request = fixture ()
        let motor = request.Targets |> List.find (fun t -> t.Placement.Id=request.Source.MotorPart)
        let placement = {motor.Placement with
                            Position=Vec3.create 0 0 120
                            Rotation={X=Vec3.create -1 0 0;Y=Vec3.create 0 1 0;Z=Vec3.create 0 0 -1}}
        let targets = request.Targets |> List.map (fun t ->
            if t.Placement.Id=motor.Placement.Id then {t with Placement=placement} else t)
        let gears = request.Drive.Gears |> List.mapi (fun index (body,part) ->
            let x = if body=request.Drive.Root then 0.0 else float(index+1)*500.0
            body,{part with Position=Vec3.create x 0 100})
        let request = {request with Targets=targets;Drive={request.Drive with Gears=gears}}
        Assert.Single(WalkerConstructionTheory.targetOptions request) |> ignore
        let request = {request with Targets=request.Targets |> List.map (fun t ->
                                        if t.Placement.Id=motor.Placement.Id then {t with ToleranceLdu=Vec3.create 0 0 60} else t)}
        let options = WalkerConstructionTheory.targetOptions request
        Assert.Contains(options,fun targets ->
            (targets |> List.find (fun t -> t.Placement.Id=motor.Placement.Id)).Placement.Position=Vec3.create 0 0 60)
        Assert.Contains(request.Targets,options)
        for targets in options do
            for target in targets do
                let original = request.Targets |> List.find (fun t -> t.Placement.Id=target.Placement.Id)
                Assert.Equal(original.Placement.Position.X,target.Placement.Position.X)
                Assert.Equal(original.Placement.Position.Y,target.Placement.Position.Y)
                Assert.True(abs(target.Placement.Position.Z-original.Placement.Position.Z)<=original.ToleranceLdu.Z)
                Assert.Equal(original.Placement.Rotation,target.Placement.Rotation)
        Assert.Equal(100.0,(request.Drive.Gears |> List.find (fun (body,_) -> body=request.Drive.Root) |> snd).Position.Z)

    [<Theory>]
    [<InlineData(1.0)>]
    [<InlineData(-1.0)>]
    let ``centered motor placement reroutes its mesh without changing shaft centers ratios or walking motion`` face =
        let request = fixture ()
        let motor = request.Targets |> List.find (fun t -> t.Placement.Id=request.Source.MotorPart)
        let placement = {motor.Placement with
                            Position={motor.Placement.Position with Z=if face>0.0 then 150.0 else -30.0}
                            Rotation={X=Vec3.create face 0 0;Y=Vec3.create 0 1 0;Z=Vec3.create 0 0 face}}
        let targets = request.Targets |> List.map (fun t ->
            if t.Placement.Id=motor.Placement.Id then {t with Placement=placement;ToleranceLdu=Vec3.create 0 0 240} else t)
        let request = {request with Targets=targets}
        let center = request.Source.Feet |> List.averageBy _.Depth
        let centered = WalkerConstructionTheory.targetOptions request |> List.head
        let selected = centered |> List.find (fun t -> t.Placement.Id=motor.Placement.Id) |> _.Placement
        let bounds = WalkerMotionSpace.partEnvelope selected
        Assert.Equal(center,(bounds.Low.Z+bounds.High.Z)/2.0,6)
        Assert.Equal(placement.Rotation,selected.Rotation)
        Assert.Contains(request.Targets,WalkerConstructionTheory.targetOptions request)
        let routes = WalkerConstructionTheory.motorDriveOptions {request with Targets=centered}
        Assert.NotEmpty routes
        for route in routes do
            Assert.Equal(request.Reference,route.Reference)
            Assert.Equal(request.Program,route.Program)
            Assert.Equal(request.Source,route.Source)
            Assert.Equal(request.Drive.MotorClockScale,route.Drive.MotorClockScale)
            for body,gear in route.Drive.Gears do
                let old = request.Drive.Gears |> List.find (fun (id,_) -> id=body) |> snd
                Assert.Equal(old.Position.X,gear.Position.X)
                Assert.Equal(old.Position.Y,gear.Position.Y)
            for edge in route.Program.Transmissions do
                let meshes = [for a,gearA in route.Drive.Gears do
                                  for b,gearB in route.Drive.Gears do
                                      if a=edge.Input && b=edge.Output
                                         && Catalog.matchesSpurMesh edge.Ratio gearA.Part gearA.Position gearB.Part gearB.Position then
                                          yield gearA,gearB]
                Assert.Single meshes |> ignore
            let root = route.Drive.Gears |> List.find (fun (body,_) -> body=route.Drive.Root) |> snd
            let original = request.Drive.Gears |> List.find (fun (body,_) -> body=request.Drive.Root) |> snd
            Assert.NotEqual(original.Position.Z,root.Position.Z)
            let bearings = WalkerPackaging.bearingPlanes route.Drive.InternalCompoundBearings [root]
            Assert.All(bearings,fun plane ->
                if face>0.0 then Assert.True(plane+10.0<=selected.Position.Z+20.0+1e-6)
                else Assert.True(plane-10.0>=selected.Position.Z-20.0-1e-6))
        let boundedTargets = request.Targets |> List.map (fun t ->
            if t.Placement.Id=motor.Placement.Id then {t with ToleranceLdu=Vec3.create 0 0 80} else t)
        let bounded = {request with Targets=boundedTargets}
        Assert.DoesNotContain(WalkerConstructionTheory.targetOptions bounded,fun targets ->
            (targets |> List.find (fun t -> t.Placement.Id=motor.Placement.Id)).Placement.Position=selected.Position)

    let private forwardFrame (request: WalkerPackagingRequest) =
        let bodies = request.Source.Bodies |> List.map (fun body ->
            if not(request.Program.Bodies |> List.exists (fun b -> b.Id=body.Body && b.Grounded)) then body
            else
                let parts = body.Parts |> List.map (fun p ->
                    if request.Targets |> List.exists (fun t -> t.Placement.Id=p.Id) then p
                    else {p with Position={p.Position with X=if p.Id="bridge-0" then 110.0 else p.Position.X+120.0}})
                {body with Parts=parts})
        {request with Source={request.Source with Bodies=bodies}}

    [<Fact>]
    let ``scaffold alternatives move the backbone without moving walking joints and reconnect using covered pins`` () =
        let program,source = Walker1Seeds.walker 2
        let screened = Realization.screen program 72 |> Result.defaultWith (Realization.json >> failwith)
        let request = WalkerPackaging.rebuildRequest screened source
        let rail = request.Source.Bodies |> List.collect _.Parts |> List.find (fun part -> part.Id.StartsWith "rail-")
        let bodies = request.Source.Bodies |> List.map (fun body ->
            let parts = body.Parts |> List.map (fun part ->
                if part.Id=rail.Id then {part with Id="scaffold-link-0-anchor-beam"} else part)
            {body with Parts=parts})
        let request = {request with Source={request.Source with Bodies=bodies}}
        let source = request.Source
        let domain = WalkerScaffold.candidateOptionsProgressObserved None None request screened
                     |> Result.defaultWith (Realization.json >> failwith)
        let alternatives = BoundedCandidates.toList domain
        Assert.InRange(alternatives.Length,2,WalkerScaffold.maximumAlternatives)
        Assert.Equal(1,domain.ReservedCount)
        Assert.Equal(WalkerScaffold.maximumAlternatives,domain.Limit)
        Assert.Contains(source,alternatives)
        for candidate in alternatives |> List.filter ((<>) source) do
            let ids = (candidate.Bodies |> List.collect _.Parts) @ candidate.Mounts @ (candidate.Connections |> List.map _.Placement) |> List.map _.Id
            Assert.Equal(ids.Length,(Set.ofList ids).Count)
            Assert.Equal<WalkerPivotChoice list>(source.Connections,candidate.Connections)
            Assert.Equal<WalkerFootChoice list>(source.Feet,candidate.Feet)
            let ground = program.Bodies |> List.find _.Grounded |> _.Id
            Assert.Equal<WalkerBodyChoice list>(source.Bodies |> List.filter (fun b -> b.Body<>ground),
                         candidate.Bodies |> List.filter (fun b -> b.Body<>ground))
            let parts = candidate.Bodies |> List.find (fun b -> b.Body=ground) |> _.Parts
            Assert.NotEqual<WalkerPlacement list>((source.Bodies |> List.find (fun b -> b.Body=ground)).Parts,parts)
            let generated = candidate.Mounts |> List.filter (fun p -> p.Id.StartsWith "scaffold-")
            Assert.NotEmpty generated
            let frame = parts |> List.filter (fun p ->
                p.Id.StartsWith "rail-" || p.Id.StartsWith "bridge-"
                || p.Id.Contains "frame-upright-" || p.Id.StartsWith "scaffold-")
            for pin in generated do
                let contacts = frame |> List.collect (fun part ->
                    (Catalog.get part.Part).Ports |> List.choose (fun port ->
                        let point = Vec3.add part.Position (Rotation.apply part.Rotation port.Position)
                        let axis = Rotation.apply part.Rotation port.Axis
                        let along = Vec3.dot (Vec3.subtract point pin.Position) pin.Rotation.X
                        let low,high = Catalog.shaftRange pin.Part
                        if abs(Vec3.dot axis pin.Rotation.X)>0.999
                           && Vec3.length(Vec3.cross (Vec3.subtract point pin.Position) pin.Rotation.X)<1e-6
                           && along>=low && along<=high then Some along else None))
                Assert.Equal(2,contacts.Length)
                for along in contacts do
                    let low,high = Catalog.shaftRange pin.Part
                    Assert.True(along-10.0>=low-1e-6 && along+10.0<=high+1e-6)

    [<Fact>]
    let ``measured balance masses retain the scalar JSON contract and enter current validation`` () =
        let request = fixture ()
        let wire =
            {| totalMassKg=0.5;centerOfMassLdu=Vec3.create 100 -50 60
               supportCenterLdu=Vec3.create 100 -50 60;supportHalfSpanLdu=Vec3.create 100 0 60
               components=request.Targets |> List.map (fun target ->
                   {| part=target.Placement.Id;massKg=0.05;centerLdu=target.Placement.Position |})
               scaffoldComponents=(None: WalkerComponentMass list option) |}
            |> Realization.json
        let jsonOptions =
            JsonSerializerOptions(PropertyNamingPolicy=JsonNamingPolicy.CamelCase,
                                  UnmappedMemberHandling=System.Text.Json.Serialization.JsonUnmappedMemberHandling.Disallow)
        let model = JsonSerializer.Deserialize<WalkerBalanceModel>(wire,jsonOptions)
        Assert.True(JsonNode.DeepEquals(JsonNode.Parse wire,JsonNode.Parse(Realization.json model)))
        WalkerConstructionTheory.start {request with Balance=Some model} "measured-balance-json" 8 4 |> ignore
        let invalid = {model with TotalMassKg= -model.TotalMassKg}
        Assert.Equal("invalid-balance-model",
                     (WalkerPackaging.realize {request with Balance=Some invalid} 1).Head.Gates.Head.Code)

    [<Fact>]
    let ``measured production balance retains rotated component arithmetic and ranking values exactly`` () =
        let request = fixture ()
        let originals = request.Source.Bodies |> List.collect _.Parts
        let masses = request.Targets |> List.mapi (fun index target ->
            let original = originals |> List.find (fun p -> p.Id=target.Placement.Id)
            {Part=original.Id;MassKg=(0.04+float index*0.013)*1.0<kg>
             CenterLdu=Vec3.add original.Position (Vec3.create 3.75 -8.125 11.5)})
        let model =
            {TotalMassKg=0.63<kg>;CenterOfMassLdu=Vec3.create 13.25 -61.5 44.75
             SupportCenterLdu=Vec3.create -7.5 0 19.25;SupportHalfSpanLdu=Vec3.create 137.5 0 63.75
             Components=masses;ScaffoldComponents=None}
        let targets = request.Targets |> List.mapi (fun index target ->
            {target with Placement={target.Placement with
                                       Position=Vec3.add target.Placement.Position (Vec3.create 17.25 -12.5 6.75)
                                       Rotation=Rotation.aroundZ (0.37+float index*0.21)}})
        let moved = List.zip masses targets |> List.map (fun (mass,target) ->
            let original = originals |> List.find (fun p -> p.Id=mass.Part)
            let offset = Vec3.subtract mass.CenterLdu original.Position
            let local = Vec3.create (Vec3.dot offset original.Rotation.X)
                                   (Vec3.dot offset original.Rotation.Y) (Vec3.dot offset original.Rotation.Z)
            {mass with CenterLdu=Vec3.add target.Placement.Position (Rotation.apply target.Placement.Rotation local)})
        let expected = List.zip masses moved |> List.fold (fun center (before,after) ->
            Vec3.add center (Vec3.scale (before.MassKg/model.TotalMassKg)
                (Vec3.subtract after.CenterLdu before.CenterLdu))) model.CenterOfMassLdu
        let request = {request with Balance=Some model}
        Assert.Equal(expected, WalkerConstructionTheory.estimatedCenter request targets |> Option.get)
        let x,z = (expected.X-model.SupportCenterLdu.X)/model.SupportHalfSpanLdu.X,
                  (expected.Z-model.SupportCenterLdu.Z)/model.SupportHalfSpanLdu.Z
        Assert.Equal(x*x+z*z, WalkerConstructionTheory.balanceScore request targets)
        let inertia = moved |> List.sumBy (fun mass ->
            let x,z = (mass.CenterLdu.X-expected.X)/model.SupportHalfSpanLdu.X,
                      (mass.CenterLdu.Z-expected.Z)/model.SupportHalfSpanLdu.Z
            mass.MassKg/model.TotalMassKg*(x*x+z*z))
        Assert.Equal(inertia, WalkerConstructionTheory.inertiaScore request targets)

    [<Fact>]
    let ``scaffold displacement adjusts measured mass before hardware balancing`` () =
        let request = fixture ()
        let ground = request.Program.Bodies |> List.find _.Grounded |> _.Id
        let rail = request.Source.Bodies |> List.find (fun b -> b.Body=ground) |> _.Parts |> List.find (fun p -> p.Id.StartsWith "rail-")
        let masses = request.Targets |> List.map (fun t ->
            {Part=t.Placement.Id;MassKg=0.05<kg>;CenterLdu=t.Placement.Position})
        let pin = request.Source.Connections.Head.Placement
        let model = {TotalMassKg=0.5<kg>;CenterOfMassLdu=Vec3.create 100 -50 60
                     SupportCenterLdu=Vec3.create 100 -50 60;SupportHalfSpanLdu=Vec3.create 100 0 60
                     Components=masses;ScaffoldComponents=Some [
                         {Part=rail.Id;MassKg=0.1<kg>;CenterLdu=rail.Position}
                         {Part=pin.Id;MassKg=0.05<kg>;CenterLdu=pin.Position}]}
        let bodies = request.Source.Bodies |> List.map (fun b ->
            {b with Parts=b.Parts |> List.map (fun p -> if p.Id=rail.Id then {p with Position=Vec3.add p.Position (Vec3.create 40 -24 20)} else p)})
        let connections = request.Source.Connections |> List.map (fun pivot ->
            if pivot.Placement.Id=pin.Id then {pivot with Placement={pin with Position=Vec3.add pin.Position (Vec3.create 0 0 20)}} else pivot)
        let source = {request.Source with Bodies=bodies;Connections=connections}
        let corrected = WalkerScaffold.balanceForSource {request with Balance=Some model} source |> Option.get
        Assert.Equal(Vec3.create 108 -54.8 66,corrected.CenterOfMassLdu)
        let removalModel =
            {model with ScaffoldComponents=Some [{Part=rail.Id;MassKg=0.1<kg>;CenterLdu=Vec3.create 0 -50 60}]}
        let removedBodies = request.Source.Bodies |> List.map (fun body ->
            {body with Parts=body.Parts |> List.filter (fun part -> part.Id<>rail.Id)})
        let withoutRail = {request.Source with Bodies=removedBodies}
        let removed = WalkerScaffold.balanceForSource {request with Balance=Some removalModel} withoutRail |> Option.get
        Assert.True(removed.TotalMassKg=0.4<kg>)
        Assert.Equal(Vec3.create 125 -50 60,removed.CenterOfMassLdu)
        Assert.Empty removed.ScaffoldComponents.Value

    [<Fact>]
    let ``bounded target assignments retain centered and nominal motor branches despite payload combinations`` () =
        let request = fixture () |> forwardFrame
        let targets = request.Targets |> List.map (fun t ->
            {t with ToleranceLdu=if t.Placement.Id=request.Source.MotorPart then Vec3.create 0 0 240 else Vec3.create 240 240 240})
        let request = {request with Targets=targets}
        let screened = Realization.screen request.Program 72 |> Result.defaultWith (Realization.json >> failwith)
        let domain = WalkerConstructionTheory.motionTargetCandidates request screened |> Result.defaultWith (Realization.json >> failwith)
        let options = domain |> BoundedCandidates.mapi (fun _ (_,targets) -> targets)
        let motor (targets: WalkerComponentTarget list) =
            targets |> List.find (fun t -> t.Placement.Id=request.Source.MotorPart) |> _.Placement
        Assert.Equal(32,domain.Limit)
        Assert.Equal(32,options.Length)
        Assert.True(domain.OmittedCount>0)
        Assert.Contains(options,fun targets -> motor targets=motor request.Targets)
        let center = request.Source.Feet |> List.averageBy _.Depth
        Assert.Contains(options,fun targets ->
            let bounds = motor targets |> WalkerMotionSpace.partEnvelope
            abs((bounds.Low.Z+bounds.High.Z)/2.0-center)<1e-6)
        Assert.True((options |> List.map motor |> List.distinct).Length>=5)
        Assert.Equal(domain.ReservedCount,(options |> List.map motor |> List.distinct).Length)

    [<Fact>]
    let ``centered motor branch rejects blocked later axles before chassis and mounting search`` () =
        let request = fixture () |> forwardFrame
        let targets = request.Targets |> List.map (fun t ->
            if t.Placement.Id=request.Source.MotorPart then {t with ToleranceLdu=Vec3.create 0 0 240} else t)
        let request = {request with Targets=WalkerConstructionTheory.targetOptions {request with Targets=targets} |> List.head}
        let request = {request with Targets=request.Targets |> List.map (fun t -> {t with ToleranceLdu=Vec3.zero})}
        let gate,bindings = learnedConflictBefore (fun goal ->
            goal="frame" || goal="motor-mount" || goal.StartsWith "axle-") request
        Assert.Equal("no-motion-clear-output-axle",gate.Code)
        use details = JsonDocument.Parse gate.Diagnostics[1]
        Assert.NotEqual<string>(request.Drive.Root,details.RootElement.GetProperty("body").GetString())
        Assert.Equal<Set<string>>(set ["motor-layout";"axial-stack";"walking";"targets";"drive"],bindings |> List.map fst |> Set.ofList)

    [<Fact>]
    let ``drive aware chassis routing protects selected gears before final packaging`` () =
        let request = fixture ()
        let screened = Realization.screen request.Program 72 |> Result.defaultWith (Realization.json >> failwith)
        let route,candidates =
            WalkerConstructionTheory.motorDriveOptions request |> List.pick (fun route ->
                match WalkerScaffold.driveCandidateOptionsProgressObserved None None route screened with
                | Ok choices ->
                    let candidates = choices |> BoundedCandidates.toList |> List.filter (fun source -> source<>route.Source)
                    if candidates.IsEmpty then None else Some(route,candidates)
                | Error _ -> None)
        let ground = request.Program.Bodies |> List.find _.Grounded |> _.Id
        let excluded = route.ObsoletePartIds @ (route.Targets |> List.map (fun target -> target.Placement.Id)) |> Set.ofList
        let stock (source: WalkerGenome) =
            ((source.Bodies |> List.find (fun body -> body.Body=ground) |> _.Parts) @ source.Mounts)
            |> List.filter (fun part -> not(excluded.Contains part.Id))
        let gears = route.Drive.Gears |> List.map snd
        for source in candidates do
            Assert.True(WalkerMotionSpace.fitsFixed (stock source) gears)

    [<Fact>]
    let ``centered motor cannot bypass retained frame and walking stock`` () =
        let request = fixture ()
        let targets = request.Targets |> List.map (fun t ->
            if t.Placement.Id=request.Source.MotorPart then {t with ToleranceLdu=Vec3.create 0 0 240} else t)
        let request = {request with Targets=targets}
        let centered = WalkerConstructionTheory.targetOptions request |> List.head
        let motor = centered |> List.find (fun t -> t.Placement.Id=request.Source.MotorPart) |> _.Placement
        let conflicts = ResizeArray<WalkerMotionSpace.Conflict>()
        let inspect produce =
            let inspection: WalkerConstructionInspection = produce ()
            if inspection.Candidate |> List.exists (fun box ->
                box.Part=motor.Id && box.Low=(WalkerMotionSpace.partEnvelope motor).Low) then
                conflicts.AddRange inspection.Conflicts
        let screened = Realization.screen request.Program 72 |> Result.defaultWith (Realization.json >> failwith)
        let options = WalkerConstructionTheory.motionTargetOptionsObserved (Some inspect) request screened
                      |> Result.defaultWith (Realization.json >> failwith)
        Assert.DoesNotContain(options,fun targets ->
            (targets |> List.find (fun t -> t.Placement.Id=motor.Id)).Placement=motor)
        Assert.Contains(conflicts,fun conflict -> conflict.Body="fixed-hardware")

    [<Fact>]
    let ``combined layout ranking penalizes compensated overhang quadratically`` () =
        let request = fixture ()
        let masses = request.Targets |> List.map (fun target ->
            let original = request.Source.Bodies |> List.collect _.Parts |> List.find (fun part -> part.Id=target.Placement.Id)
            {Part=original.Id;MassKg=1.0<kg>;CenterLdu=original.Position})
        let center = masses |> List.averageBy _.CenterLdu.X |> fun x ->
            Vec3.create x (masses |> List.averageBy _.CenterLdu.Y) (masses |> List.averageBy _.CenterLdu.Z)
        let model = {TotalMassKg=3.0<kg>;CenterOfMassLdu=center;SupportCenterLdu=center
                     SupportHalfSpanLdu=Vec3.create 100 0 100;Components=masses;ScaffoldComponents=None}
        let request = {request with Balance=Some model}
        let spread distance = request.Targets |> List.map (fun target ->
            let x = if target.Placement.Id=request.Source.MotorPart then distance
                    elif target.Placement.Id="payload-battery" then -distance else 0.0
            {target with Placement={target.Placement with Position=Vec3.add center (Vec3.create x 0 0)}})
        let compact = request.Targets |> List.map (fun target ->
            {target with Placement={target.Placement with Position=Vec3.add center (Vec3.create 20 0 0)}})
        let wide = spread 100.0
        Assert.True(WalkerConstructionTheory.balanceScore request wide < WalkerConstructionTheory.balanceScore request compact)
        Assert.True(WalkerConstructionTheory.layoutScore request compact < WalkerConstructionTheory.layoutScore request wide)
        Assert.Equal(4.0*WalkerConstructionTheory.inertiaScore request wide,
                     WalkerConstructionTheory.inertiaScore request (spread 200.0),9)

    [<Fact>]
    let ``balance ranks joint layouts before support routing and corrects battery for moved motor and receiver`` () =
        let request = fixture () |> forwardFrame
        let targets = request.Targets |> List.map (fun t ->
            {t with ToleranceLdu=if t.Placement.Id=request.Source.MotorPart then Vec3.create 0 0 240 else Vec3.create 240 240 240})
        let model =
            {TotalMassKg=0.5<kg>;CenterOfMassLdu=Vec3.create 80 -50 100
             SupportCenterLdu=Vec3.create 180 -50 60;SupportHalfSpanLdu=Vec3.create 150 0 100
             ScaffoldComponents=None
             Components=request.Targets |> List.map (fun t ->
                let mass = if t.Placement.Id="payload-battery" then 0.2<kg> elif t.Placement.Id=request.Source.MotorPart then 0.06<kg> else 0.025<kg>
                let original = request.Source.Bodies |> List.collect _.Parts |> List.find (fun p -> p.Id=t.Placement.Id)
                {Part=t.Placement.Id;MassKg=mass;CenterLdu=original.Position})}
        let request = {request with Targets=targets;Balance=Some model}
        let screened = Realization.screen request.Program 72 |> Result.defaultWith (Realization.json >> failwith)
        let legacy = WalkerConstructionTheory.motionTargetOptions {request with Balance=None} screened
                     |> Result.defaultWith (Realization.json >> failwith)
        let ranked = WalkerConstructionTheory.motionTargetOptions request screened |> Result.defaultWith (Realization.json >> failwith)
        Assert.InRange(ranked.Length,1,32)
        let first = WalkerConstructionTheory.layoutScore request ranked.Head
        Assert.True(first<WalkerConstructionTheory.layoutScore request legacy.Head)
        Assert.All(ranked |> List.pairwise,fun (before,after) ->
            Assert.True(WalkerConstructionTheory.layoutScore request before<=WalkerConstructionTheory.layoutScore request after+1e-9))
        let positions =
            request.Targets |> List.map (fun t ->
                let delta = if t.Placement.Id=request.Source.MotorPart then Vec3.create 0 0 20
                            elif t.Placement.Id="payload-receiver" then Vec3.create 20 0 0 else Vec3.zero
                {t with Placement={t.Placement with Position=Vec3.add t.Placement.Position delta}})
        let baseline = WalkerConstructionTheory.estimatedCenter request request.Targets |> Option.get
        let center = WalkerConstructionTheory.estimatedCenter request positions |> Option.get
        Assert.Equal(baseline.X+0.025/0.5*20.0,center.X,6)
        Assert.Equal(baseline.Z+0.06/0.5*20.0,center.Z,6)
        Assert.NotEqual<string>(WalkerConstructionTheory.scope request "balance",WalkerConstructionTheory.scope {request with Balance=None} "balance")
        let invalid = {model with TotalMassKg=0.1<kg>}
        Assert.Equal("invalid-balance-model",(WalkerPackaging.realize {request with Balance=Some invalid} 1).Head.Gates.Head.Code)
        for invalid in [Unchecked.defaultof<WalkerBalanceModel>
                        {model with TotalMassKg=System.Double.NaN*1.0<kg>}
                        {model with Components={model.Components.Head with MassKg=System.Double.PositiveInfinity*1.0<kg>}::model.Components.Tail}
                        {model with Components=Unchecked.defaultof<_>}
                        {model with Components=Unchecked.defaultof<_>::model.Components.Tail}] do
            Assert.Equal("invalid-balance-model",(WalkerPackaging.realize {request with Balance=Some invalid} 1).Head.Gates.Head.Code)

    [<Fact>]
    let ``shifted motor mount bonds refer to the selected placement rather than nominal targets`` () =
        let request = fixture ()
        let rootGear = request.Drive.Gears |> List.find (fun (body,_) -> body=request.Drive.Root) |> snd
        let targets = request.Targets |> List.map (fun t ->
            if t.Placement.Id=request.Source.MotorPart then
                let position = {rootGear.Position with Z=rootGear.Position.Z-20.0}
                let rotation = {X=Vec3.create -1 0 0;Y=Vec3.create 0 1 0;Z=Vec3.create 0 0 -1}
                let placed = {t.Placement with Position=position;Rotation=rotation}
                {t with Placement=placed;ToleranceLdu=Vec3.create 0 0 80}
            else t)
        let request = {request with Targets=targets}
        let state,witness =
            WalkerConstructionTheory.start request "shifted-mount-test" 4096 64
            |> WalkerConstructionTheory.advance request "shifted-mount-test"
        Assert.True(witness.IsSome,Realization.json state.Rejections)
        let construction = witness.Value
        let placed = construction.Realized.Assembly.Parts |> List.find (fun p -> p.Id=request.Source.MotorPart)
        let nominal = targets |> List.find (fun t -> t.Placement.Id=request.Source.MotorPart) |> _.Placement
        Assert.NotEqual(nominal.Position.Z,placed.Position.Z)
        let bonds = state.Pending.Value.Steps |> List.collect _.Bonds |> List.filter (fun b -> b.PartB=placed.Id)
        Assert.Equal(2,bonds.Length)
        for bond in bonds do
            Assert.Contains((Catalog.get placed.Part).Ports,fun port ->
                Vec3.distance bond.PositionB (Vec3.add placed.Position (Rotation.apply placed.Rotation port.Position))<1e-6)

    [<Fact>]
    let ``nominal shaft contact budget counts structural parts and future bearings`` () =
        let gear = (fixture ()).Drive.Gears.Head |> snd
        let parts = [100.0;120.0;160.0] |> List.mapi (fun index depth ->
            {gear with Id=string index;Position=Vec3.create 0 0 depth;Rotation=Rotation.identity})
        let axle = {gear with
                        Part="3705.dat"
                        Position=Vec3.create 0 0 130
                        Rotation={X=Vec3.create 0 0 1;Y=Vec3.create 1 0 0;Z=Vec3.create 0 1 0}}
        Assert.Equal(1,WalkerPackaging.contactCapacityDeficit axle parts 2)
        Assert.Equal(0,WalkerPackaging.contactCapacityDeficit {axle with Part="44294.dat"} parts 2)
        let pins = parts |> List.map (fun p -> {p with Position={p.Position with Z=130.0}})
        Assert.Equal(1,WalkerPackaging.contactCapacityDeficit {axle with Part="4459.dat"} pins 0)
        Assert.Equal(0,WalkerPackaging.contactCapacityDeficit {axle with Part="6558.dat"} pins 0)
        let nearby = pins |> List.map (fun p -> {p with Position={p.Position with X=2.5}})
        Assert.Equal(1,WalkerPackaging.contactCapacityDeficit {axle with Part="4459.dat"} nearby 0)
        let outside = pins |> List.map (fun p -> {p with Position={p.Position with X=3.1}})
        Assert.Equal(0,WalkerPackaging.contactCapacityDeficit {axle with Part="4459.dat"} outside 0)

    [<Fact>]
    let ``internal compound bearings allow a short shaft without relaxing gear wall coverage`` () =
        let gear = (fixture ()).Drive.Gears.Head |> snd
        let gears = [{gear with Position={gear.Position with Z=100.0}};
                     {gear with Id=gear.Id+"-compound";Position={gear.Position with Z=160.0}}]
        Assert.Equal<float list>([80.0;120.0;140.0;180.0],WalkerPackaging.bearingPlanes false gears)
        Assert.Equal<float list>([120.0;140.0],WalkerPackaging.bearingPlanes true gears)
        let low,high = Catalog.shaftRange "3705.dat"
        Assert.Equal(90.0,130.0+low)
        Assert.Equal(170.0,130.0+high)
        for center in [100.0;120.0;140.0;160.0] do
            Assert.True(130.0+low<=center-10.0 && 130.0+high>=center+10.0)
        Assert.True(130.0+high+8.0<195.0)
        Assert.Throws<System.ArgumentException>(fun () ->
            WalkerPackaging.bearingPlanes true [{gear with Position={gear.Position with Z=100.0}};
                                                {gear with Position={gear.Position with Z=140.0}}] |> ignore) |> ignore

    [<Fact>]
    let ``compound stages can move to the central shaft without moving loaded outputs or motor plane`` () =
        let request = fixture ()
        let gear = request.Drive.Gears.Head |> snd
        let bodies = ["motor-root";"shaft-2";"shaft-3";"shaft-4";"shaft-5";"shaft-6"]
        let gears = bodies |> List.mapi (fun index body ->
            let position = if body="motor-root" then Vec3.create 180 -60 160 else Vec3.create (float index*60.0) 0 160
            body,{gear with Id="gear-"+body;Position=position})
        let loads = ["shaft-2";"shaft-6"] |> List.map (fun body ->
            let placement = gears |> List.find (fun (id,_) -> id=body) |> snd
            {request.Source.Bodies.Head with Body=body;Parts=[{placement with Id="load-"+body;Position={placement.Position with Z=60.0}}]})
        let edges = ["motor-root","shaft-4";"shaft-4","shaft-3";"shaft-3","shaft-2";"shaft-4","shaft-5";"shaft-5","shaft-6"]
                    |> List.map (fun (input,output) ->
                        {request.Program.Transmissions.Head with Input=input;Output=output})
        let request = {request with Source={request.Source with Bodies=loads};ObsoletePartIds=[]
                                    Program={request.Program with Transmissions=edges}
                                    Drive={request.Drive with Root="motor-root";Gears=gears}}
        let pin = request.Source.Connections.Head
        let pivot = {pin.Placement with
                        Part="3673.dat"
                        Position=Vec3.create 120 0 170
                        Rotation={X=Vec3.create 0 0 1;Y=Vec3.create 1 0 0;Z=Vec3.create 0 1 0}}
        let request = {request with Source={request.Source with Connections=[{pin with Placement=pivot}]}}
        let options = WalkerConstructionTheory.driveOptions request
        let misplaced = gears |> List.map (fun (body,gear) ->
            if body="motor-root" then body,{gear with Position=Vec3.create 0 0 160} else body,gear)
        Assert.Empty(WalkerConstructionTheory.driveOptions {request with Drive={request.Drive with Gears=misplaced}})
        let centered = options |> List.find (fun route ->
            route.Drive.InternalCompoundBearings &&
            (route.Drive.Gears |> List.filter (fun (body,_) -> body="shaft-4") |> List.length)=2)
        let planes body = centered.Drive.Gears |> List.filter (fun (id,_) -> id=body) |> List.map (snd >> _.Position.Z) |> List.sort
        for body in ["shaft-2";"shaft-3";"shaft-5";"shaft-6"] do Assert.Equal<float list>([100.0],planes body)
        Assert.Equal<float list>([100.0;160.0],planes "shaft-4")
        Assert.Equal<float list>([160.0],planes "motor-root")
        Assert.Equal(request.Program,centered.Program)
        Assert.Equal(centered.Drive,options.Head.Drive)
        let low,high = Catalog.shaftRange "3705.dat"
        Assert.True(100.0+low<=70.0 && 100.0+high>=130.0)
        Assert.True(100.0+high+8.0<150.0)

    [<Fact>]
    let ``joint engagement feedback reaches the existing smooth pin repair grammar`` () =
        let request = fixture ()
        let screened = Realization.screen request.Reference 72 |> Result.defaultWith (Realization.json >> failwith)
        let pivot = request.Source.Connections |> List.find (fun c -> (Catalog.get c.Placement.Part).Connector=Some FrictionlessPin)
        let feedback = {Kind="joint-port-engagement";Parts=[pivot.Placement.Id];Bodies=[]}
        let choices = WalkerConstruction.repairs screened request.Source feedback 8
        let legacy = WalkerConstruction.repairs screened request.Source {feedback with Kind="rigid-body-partition"} 8
        Assert.Equal(Realization.json legacy,Realization.json choices)

    [<Fact>]
    let ``exported repair recompiles the parent and preserves owned repair candidates`` () =
        let request = fixture ()
        let _,witness = WalkerConstructionTheory.start request "exported-repair" 512 64
                        |> WalkerConstructionTheory.advance request "exported-repair"
        Assert.True witness.IsSome
        let construction = witness.Value
        let pivot = construction.Realized.Genome.Connections |> List.find (fun c ->
            (Catalog.get c.Placement.Part).Connector=Some FrictionlessPin)
        let feedback = {Kind="joint-port-engagement";Parts=[pivot.Placement.Id];Bodies=[]}
        let expected = WalkerPackaging.repair request construction feedback 8
        let restored = WalkerPackaging.repairExported request construction.Realized.Genome feedback 8
        Assert.NotEmpty expected
        Assert.Equal<string list>(expected |> List.map _.Realized.AssemblyId,restored |> List.map _.Realized.AssemblyId)
        let forged = {construction.Realized.Genome with MotorPart="missing-motor"}
        Assert.Throws<System.ArgumentException>(fun () ->
            WalkerPackaging.repairExported request forged feedback 8 |> ignore) |> ignore

    [<Fact>]
    let ``motor mounts use housing side sockets and perpendicular block witnesses`` () =
        let ports = Catalog.mountPorts "58121.dat"
        Assert.Equal(2,ports.Length)
        Assert.True(ports |> List.forall (fun p -> abs p.Axis.X=1.0 && p.Position.Z=10.0))
        let request = fixture ()
        let state,witness = WalkerConstructionTheory.start request "motor-mount-oracle" 512 64
                            |> WalkerConstructionTheory.advance request "motor-mount-oracle"
        Assert.True(witness.IsSome,Realization.json state.Rejections)
        let parts = witness.Value.Realized.Genome.Bodies |> List.collect _.Parts
        Assert.Equal(2,parts |> List.filter (fun p -> p.Part="6536.dat") |> List.length)
        let bonds = state.Pending.Value.Steps |> List.collect _.Bonds
        let motorBonds = bonds |> List.filter (fun b -> b.PartB=request.Source.MotorPart)
        Assert.Equal(2,motorBonds.Length)
        Assert.True(motorBonds |> List.forall (fun b ->
            b.PartA.EndsWith("-corner") && abs b.AxisB.X>0.999 && b.Connector.EndsWith("-side-pin")))
        let proof = state.Pending.Value
        let kinds = proof.Goals |> List.map (fun goal -> goal.Id,goal.Kind) |> Map.ofList
        let axles = proof.Steps |> List.filter (fun step -> kinds[step.Goal]="axle-stock") |> List.map _.Goal
        let mutable prior = []
        for step in proof.Steps do
            if kinds[step.Goal]="mount-and-bearing" then
                Assert.True(axles @ prior |> List.forall (fun id -> List.contains id step.Dependencies))
                prior <- prior @ [step.Goal]

    [<Fact>]
    let ``shared theory opens actual stock and support decisions before external admission`` () =
        let request = fixture ()
        let initial = WalkerConstructionTheory.start request "test-oracle-and-library" 512 64
        let expand = WalkerConstructionTheory.expansion request "test-oracle-and-library"
        let foreignKnowledge = ConstructionSearch.knowledge {initial with Scope="different-oracle"}
        Assert.Throws<System.ArgumentException>(fun () -> expand initial.Frontier.Head foreignKnowledge |> ignore) |> ignore
        let state,witness = WalkerConstructionTheory.advance request "test-oracle-and-library" initial
        Assert.True(witness.IsSome,$"{state.Status}; {state.Visited} states; {Realization.json(state.Rejections |> List.truncate 5)}")
        let proof = state.Pending.Value
        let motorMount = proof.Steps |> List.find (fun s -> s.Goal="motor-mount")
        Assert.Equal("select-stock-motor-mount-motif",motorMount.Rule)
        Assert.Empty(motorMount.Parts)
        Assert.True(proof.Steps |> List.exists (fun s -> s.Rule="stock-axle-wall-coverage"))
        Assert.True(proof.Steps |> List.exists (fun s -> s.Rule="two-beam-covered-pin-bracket"))
        Assert.Equal("oracle",(ConstructionSearch.openGoals proof).Head.Id)
        Assert.Contains(ConstructionSearch.openGoals proof,fun g -> g.Id="library-connectivity")
        let walking = proof.Steps |> List.find (fun s -> s.Goal="walking")
        let frameStep = proof.Steps |> List.find (fun s -> s.Goal="frame")
        let preserved = proof.Goals |> List.filter (fun g -> g.Kind="exact-joint-preservation")
        let expectedPivots = witness.Value.Realized.Genome.Connections |> List.filter (fun c -> List.contains c.Placement.Id walking.Parts)
        Assert.Equal<Set<string>>(expectedPivots |> List.map (fun c -> c.Placement.Id) |> Set.ofList,
                                  preserved |> List.map _.Subject |> Set.ofList)
        Assert.NotEmpty(preserved)
        for goal in preserved do
            Assert.Contains(goal.Id,frameStep.Introduced)
            Assert.True(goal.External)
            for producer in proof.Steps |> List.filter (fun s -> not s.Parts.IsEmpty) do
                Assert.Contains(producer.Goal,goal.Requires)
        Assert.True(proof.Steps |> List.exists (fun s -> not s.Bonds.IsEmpty))
        let chassis = witness.Value.Realized.Assembly.Chassis
        let frame = proof.Steps |> List.find (fun s -> s.Goal="frame") |> _.Parts |> Set.ofList
        let placements =
            (witness.Value.Realized.Genome.Bodies |> List.collect _.Parts) @ witness.Value.Realized.Genome.Mounts
            |> List.map (fun part -> part.Id,part) |> Map.ofList
        let retained = witness.Value.RetainedFramePartIds |> List.map (fun id -> placements[id])
        let targets = request.Targets |> List.map (fun target -> placements[target.Placement.Id])
        let supports = proof.Steps |> List.filter (fun step ->
            proof.Goals |> List.exists (fun goal -> goal.Id=step.Goal && goal.Kind="mount-and-bearing"))
        for step in supports do
            let parts = step.Parts |> List.map (fun id -> placements[id])
            Assert.True((WalkerConstructionTheory.supportRouteGate step.Goal parts retained targets).IsNone)
        let selected = supports.Head
        let parts = selected.Parts |> List.map (fun id -> placements[id])
        let broken = parts |> List.map (fun part ->
            if part.Id=selected.Goal+"-anchor-pin" then {part with Position=Vec3.add part.Position (Vec3.create 2000 0 0)}
            else part)
        let rejected = WalkerConstructionTheory.supportRouteGate selected.Goal broken retained targets
        Assert.True(rejected.IsSome)
        Assert.Equal("unproved-rigid-pin-bond",rejected.Value.Code)
        let newStructural =
            witness.Value.Realized.Genome.Bodies |> List.find (fun b -> b.Body=chassis) |> _.Parts
            |> List.map _.Id |> Set.ofList |> fun parts -> Set.difference parts frame
        Assert.Equal<Set<string>>(newStructural,
            proof.Goals |> List.filter (fun g -> g.Kind="rigid-path-to-frame") |> List.map _.Subject |> Set.ofList)
        Assert.Throws<System.ArgumentException>(fun () -> ConstructionSearch.accept "ordinary-load-only-report" state |> ignore) |> ignore
        Assert.Throws<System.ArgumentException>(fun () ->
            ConstructionSearch.acceptVerified "report" ["oracle";"library-connectivity"] state |> ignore) |> ignore
        let _,accepted = ConstructionSearch.acceptVerified "report" (ConstructionSearch.openGoals proof |> List.map _.Id) state
        Assert.Empty(ConstructionSearch.openGoals accepted)
        Assert.Equal<Set<string>>(witness.Value.Realized.Assembly.Parts |> List.map _.Id |> Set.ofList,
                                  proof.Steps |> List.collect _.Parts |> Set.ofList)
        Assert.Throws<System.ArgumentException>(fun () ->
            WalkerConstructionTheory.advance request "different-library" state |> ignore) |> ignore

    [<Fact>]
    let ``packaging validates bounded search budget`` () =
        let request = fixture ()
        Assert.Throws<System.ArgumentException>(fun () -> WalkerPackaging.realize request 0 |> ignore) |> ignore
        Assert.Throws<System.ArgumentException>(fun () -> WalkerPackaging.realize request 3 |> ignore) |> ignore

    [<Fact>]
    let ``three L friction pins are genuine alternatives when a two L pin fits`` () =
        let request = fixture ()
        let oracle = "pin-stock-oracle"
        let initial = WalkerConstructionTheory.start request oracle 512 64
        let state,original = WalkerConstructionTheory.advance request oracle initial
        Assert.True(original.IsSome)
        let proof = state.Pending.Value
        let expand = WalkerConstructionTheory.expansion request oracle
        let originalParts =
            (original.Value.Realized.Genome.Bodies |> List.collect _.Parts)
            @ original.Value.Realized.Genome.Mounts
            |> List.map (fun p -> p.Id,p) |> Map.ofList
        let longer =
            proof.Steps |> List.indexed |> List.filter (fun (_,s) -> s.Rule="two-beam-covered-pin-bracket")
            |> List.tryPick (fun (index,selected) ->
                let prefix =
                    proof.Steps |> List.take index
                    |> List.fold (fun prefix step ->
                        let introduced = step.Introduced |> List.map (fun id -> proof.Goals |> List.find (fun goal -> goal.Id=id))
                        ConstructionSearch.apply prefix {Step=step;Introduces=introduced}) initial.Frontier.Head
                let choices =
                    match expand prefix (ConstructionSearch.knowledge initial) with
                    | Branch(_,choices) -> choices
                    | _ -> failwith "Expected an open bracket production."
                let parts = selected.Parts |> List.map (fun id -> originalParts[id])
                parts |> List.filter (fun p -> p.Part="4459.dat")
                |> List.tryPick (fun pin ->
                    let upgraded = parts |> List.map (fun p -> if p.Id=pin.Id then {p with Part="6558.dat"} else p)
                    let key = Export.sha256(Realization.json upgraded)
                    choices |> List.tryFind (fun c -> c.Step.Choice=key)
                    |> Option.map (fun choice -> prefix,choice)))
        Assert.True(longer.IsSome,"Expected a same-geometry 2L-to-3L pin stock alternative.")
        let prefix,choice = longer.Value
        let frontier = ConstructionSearch.apply prefix choice
        let next = {initial with Frontier=[frontier]}
        let _,alternative = ConstructionSearch.next expand next
        Assert.True(alternative.IsSome)
        Assert.True(alternative.Value.Realized.Genome.Mounts |> List.exists (fun pin ->
            match Map.tryFind pin.Id originalParts with
            | Some old -> old.Part="4459.dat" && pin.Part="6558.dat" && old.Position=pin.Position && old.Rotation=pin.Rotation
            | None -> false))

    [<Fact>]
    let ``missing targets and duplicate drive stock are explicit gates`` () =
        let request = fixture ()
        let missing = WalkerPackaging.realize {request with Targets=request.Targets.Tail} 1
        Assert.Equal("invalid-component-targets",missing.Head.Gates.Head.Code)
        Assert.True(missing.Head.Construction.IsNone)
        let duplicate = WalkerPackaging.realize {request with Drive={request.Drive with Gears=request.Drive.Gears.Head::request.Drive.Gears}} 1
        Assert.Equal("incomplete-drive-stock",duplicate.Head.Gates.Head.Code)

    [<Fact>]
    let ``invalid tolerances and obsolete references are explicit gates`` () =
        let request = fixture ()
        let targets = request.Targets |> List.map (fun t -> {t with ToleranceLdu=Vec3.create -1 0 0})
        Assert.Equal("invalid-component-targets",(WalkerPackaging.realize {request with Targets=targets} 1).Head.Gates.Head.Code)
        Assert.Equal("invalid-obsolete-parts",(WalkerPackaging.realize {request with ObsoletePartIds=["unknown"]} 1).Head.Gates.Head.Code)

    [<Fact>]
    let ``changing feet or motor clock is rejected before building`` () =
        let request = fixture ()
        let badFeet = {request with Program={request.Program with Feet=request.Program.Feet.Tail}}
        Assert.Equal("changed-walking-requirements",(WalkerPackaging.realize badFeet 1).Head.Gates.Head.Code)
        let badClock = {request with Drive={request.Drive with MotorClockScale=2.0}}
        Assert.Equal("changed-walking-requirements",(WalkerPackaging.realize badClock 1).Head.Gates.Head.Code)

    [<Fact>]
    let ``realization emits physical supports and preserves target and foot definitions`` () =
        let request = fixture ()
        let attempts = WalkerPackaging.realize request 2
        let results = attempts |> List.choose _.Construction
        Assert.True(not results.IsEmpty,Realization.json(attempts |> List.map _.Gates))
        let jsonOptions =
            JsonSerializerOptions(PropertyNamingPolicy=JsonNamingPolicy.CamelCase,TypeInfoResolver=DefaultJsonTypeInfoResolver())
        let properties =
            jsonOptions.GetTypeInfo(typeof<WalkerPackagingConstruction>).Properties
            |> Seq.filter (fun property -> not(isNull property.Get))
            |> Seq.map (fun property -> property.Name) |> Set.ofSeq
        Assert.Equal<Set<string>>(
            set ["screened";"realized";"addedPartIds";"retainedFramePartIds";"removedPartIds";"derivation";"clearance"],properties)
        Assert.Throws<System.NotSupportedException>(fun () ->
            JsonSerializer.Deserialize<WalkerPackagingConstruction>("{}",jsonOptions)
            |> ignore) |> ignore
        for result in results do
            Assert.True(result.AddedPartIds.Length>0)
            Assert.True(result.RetainedFramePartIds.Length>0)
            Assert.True(Grammar.validateAssembly result.Realized.Assembly |> List.isEmpty)
            Assert.Equal<WalkerFootChoice list>(request.Source.Feet,result.Realized.Genome.Feet)
            for target in request.Targets do
                let actual = result.Realized.Genome.Bodies |> List.collect _.Parts |> List.find (fun p -> p.Id=target.Placement.Id)
                Assert.Equal(target.Placement,actual)
            for part in result.Realized.Assembly.Parts do
                if List.contains part.Id request.ObsoletePartIds then
                    Assert.Equal(Some Axle,(Catalog.get part.Part).Connector)
                    Assert.Contains(part.Id,result.AddedPartIds)
            for axle in result.Realized.Genome.Connections |> List.filter (fun c -> (Catalog.get c.Placement.Part).Connector=Some Axle) do
                let low,high = Catalog.shaftRange axle.Placement.Part
                let body = result.Screened.Program.Hinges |> List.find (fun h -> h.Id=axle.Hinges.Head)
                let driven = if body.A.Body=result.Realized.Assembly.Chassis then body.B.Body else body.A.Body
                let gear = result.Realized.Genome.Bodies |> List.find (fun b -> b.Body=driven) |> _.Parts
                           |> List.find (fun p -> (Catalog.gearTeeth p.Part).IsSome)
                Assert.True(axle.Placement.Position.Z+low<=gear.Position.Z-30.0+1e-6)
                Assert.True(axle.Placement.Position.Z+high>=gear.Position.Z+30.0-1e-6)
                if driven=request.Drive.Root then
                    let motor = request.Targets |> List.find (fun t -> t.Placement.Id=request.Source.MotorPart) |> _.Placement
                    if motor.Rotation.Z.Z>0.0 then Assert.True(axle.Placement.Position.Z+high<=motor.Position.Z+20.0+1e-6)
                    else Assert.True(axle.Placement.Position.Z+low>=motor.Position.Z-20.0-1e-6)
