namespace LegoWalkers

open System.IO
open System.Text.Json
open Xunit

module WalkerScaffoldTests =
    let private unwrap result = Result.defaultWith (Realization.json >> failwith) result

    let private unmountedInterfaces () =
        let program,source = Walker1Seeds.walker 2
        let screened = Realization.screen program 72 |> unwrap
        let request = WalkerPackaging.rebuildRequest screened source
        let source =
            {request.Source with
                Bodies=request.Source.Bodies |> List.map (fun body ->
                    let parts = body.Parts |> List.filter (fun part ->
                        not(part.Id.StartsWith "battery-support-" || part.Id="motor-spacer" || part.Id="motor-bracket"))
                    {body with Parts=parts})
                Mounts=request.Source.Mounts |> List.filter (fun pin -> not(pin.Id.Contains "frame-upright-pin-"))}
        {request with Source=source},screened

    let private contacts (pin: WalkerPlacement) (part: WalkerPlacement) =
        let low,high = Catalog.shaftRange pin.Part
        (Catalog.get part.Part).Ports |> List.choose (fun port ->
            let point = Vec3.add part.Position (Rotation.apply part.Rotation port.Position)
            let delta = Vec3.subtract point pin.Position
            let along = Vec3.dot delta pin.Rotation.X
            if abs(Vec3.dot (Rotation.apply part.Rotation port.Axis) pin.Rotation.X)>0.999
               && Vec3.length(Vec3.cross delta pin.Rotation.X)<1e-6
               && along>=low-1e-6 && along<=high+1e-6 then Some along
            else None)

    [<Fact>]
    let ``central drive chassis refines anchored joints and retains a common stock axle per shaft`` () =
        use fixture =
            JsonDocument.Parse(File.ReadAllText(Path.Combine(__SOURCE_DIRECTORY__,"../fixtures/jansen-central-drive-chassis.json")))
        let options = JsonSerializerOptions(PropertyNamingPolicy=JsonNamingPolicy.CamelCase)
        let request = fixture.RootElement.GetProperty("request").Deserialize<WalkerPackagingRequest>(options)
        let screened = Realization.screen request.Program 72 |> unwrap
        let ground = request.Program.Bodies |> List.find _.Grounded |> _.Id
        let removed = Set.ofList request.ObsoletePartIds
        let hardware = request.Targets |> List.map _.Placement
        let targetIds = hardware |> List.map _.Id |> Set.ofList
        let stock (source: WalkerGenome) =
            ((source.Bodies |> List.find (fun body -> body.Body=ground) |> _.Parts) @ source.Mounts)
            |> List.filter (fun part -> not(removed.Contains part.Id || targetIds.Contains part.Id))
        let walking =
            {request.Source with
                Bodies=request.Source.Bodies |> List.map (fun body ->
                    {body with
                        Parts=(body.Parts |> List.filter (fun part -> not(removed.Contains part.Id) && (Catalog.gearTeeth part.Part).IsNone))
                              @ (request.Drive.Gears |> List.filter (fun (id,_) -> id=body.Body) |> List.map snd)})
                Connections=request.Source.Connections |> List.filter (fun connection -> not(removed.Contains connection.Placement.Id))}
        let space = WalkerMotionSpace.reserveWithGround request.GroundClearance screened walking |> unwrap
        let covers (axle: WalkerPlacement) part =
            let engaged = contacts axle part
            let low,high = Catalog.shaftRange axle.Part
            not engaged.IsEmpty && engaged |> List.forall (fun along ->
                let wall = Catalog.socketHalfThickness part.Part
                along-wall>=low-1e-6 && along+wall<=high+1e-6)
        let axleDomains =
            fixture.RootElement.GetProperty("axles").EnumerateArray() |> Seq.map (fun domain ->
                let body = domain.GetProperty("body").GetString()
                let axles = domain.GetProperty("options").Deserialize<WalkerPlacement list>(options)
                Assert.NotEmpty axles
                for axle in axles do
                    let low,high = Catalog.shaftRange axle.Part
                    Assert.True(axle.Position.Z+low<=domain.GetProperty("minimum").GetDouble()+1e-6)
                    Assert.True(axle.Position.Z+high>=domain.GetProperty("maximum").GetDouble()-1e-6)
                    Assert.True(WalkerMotionSpace.fits space body [axle])
                    Assert.True(WalkerMotionSpace.fitsFixed [axle] hardware)
                body,axles) |> Seq.toList
        let retainsAxles parts =
            axleDomains |> List.forall (fun (_,axles) ->
                axles |> List.exists (fun axle ->
                    WalkerMotionSpace.fitsFixed [axle] (parts |> List.filter (covers axle >> not))))
        Assert.False(retainsAxles (stock request.Source))
        let candidates =
            WalkerScaffold.driveCandidateOptionsProgressObserved None None request screened |> unwrap
            |> BoundedCandidates.toList |> List.filter ((<>) request.Source)
        Assert.NotEmpty candidates
        let driven = request.Program.Motor.Body::(request.Program.Transmissions |> List.collect (fun edge -> [edge.Input;edge.Output])) |> Set.ofList
        let joints =
            request.Source.Connections |> List.filter (fun connection ->
                connection.Hinges |> List.exists (fun id ->
                    request.Program.Hinges |> List.exists (fun hinge ->
                        hinge.Id=id && ((hinge.A.Body=ground && not(driven.Contains hinge.B.Body))
                                        || (hinge.B.Body=ground && not(driven.Contains hinge.A.Body))))))
            |> List.map _.Placement
        for candidate in candidates do
            let parts = stock candidate
            let structural,pins = parts |> List.partition (fun part -> (Catalog.get part.Part).Connector.IsNone)
            Assert.True(retainsAxles parts)
            Assert.True(WalkerMotionSpace.fits space ground parts)
            Assert.True(WalkerMotionSpace.fitsFixed parts (parts @ hardware @ joints))
            Assert.Equal<WalkerPivotChoice list>(request.Source.Connections,candidate.Connections)
            Assert.Equal<WalkerFootChoice list>(request.Source.Feet,candidate.Feet)
            let originals = stock request.Source
            let anchored = originals |> List.filter (fun part -> joints |> List.exists (fun pin -> not((contacts pin part).IsEmpty)))
            Assert.Contains(anchored,fun original -> structural |> List.exists (fun part -> part.Id=original.Id && part<>original))
            for original in anchored do
                let refined = structural |> List.find (fun part -> part.Id=original.Id)
                for pin in joints do
                    Assert.Equal<float list>(contacts pin original,contacts pin refined)
            for pin in pins do
                Assert.Equal(2,structural |> List.filter (fun part -> not((contacts pin part).IsEmpty)) |> List.length)
                Assert.All(structural |> List.filter (fun part -> not((contacts pin part).IsEmpty)),
                           fun part -> Assert.True(covers pin part))
            let rec connected reached remaining =
                let neighbors,rest = remaining |> List.partition (fun part ->
                    pins |> List.exists (fun pin ->
                        not((contacts pin part).IsEmpty) && reached |> List.exists (fun other -> not((contacts pin other).IsEmpty))))
                if neighbors.IsEmpty then rest.IsEmpty else connected (reached @ neighbors) rest
            Assert.True(connected [structural.Head] structural.Tail)

    let private withoutFreeSocket index (request: WalkerPackagingRequest) =
        let id = $"leg-{index}-frame-upright-0"
        let bodies = request.Source.Bodies |> List.map (fun body ->
            let parts = body.Parts |> List.map (fun part ->
                if part.Id<>id then part
                else
                    let pivotSocket = Vec3.add part.Position (Rotation.apply part.Rotation (Vec3.create 0 0 40))
                    {part with Part="60483.dat"
                               Position=Vec3.subtract pivotSocket (Rotation.apply part.Rotation (Vec3.create 0 0 20))})
            {body with Parts=parts})
        {request with Source={request.Source with Bodies=bodies}}

    [<Fact>]
    let ``every independent unmounted walking interface is routed without changing its pivot`` () =
        let request,screened = unmountedInterfaces ()
        let ground = request.Program.Bodies |> List.find _.Grounded |> _.Id
        let sourceParts = request.Source.Bodies |> List.find (fun body -> body.Body=ground) |> _.Parts
        let fixedParts = sourceParts |> List.filter (fun part -> part.Id.Contains "frame-upright-")
        Assert.Equal(2,fixedParts.Length)
        let domain = WalkerScaffold.candidateOptionsProgressObserved None None request screened |> unwrap
        let candidates = BoundedCandidates.toList domain
        Assert.InRange(candidates.Length,2,WalkerScaffold.maximumAlternatives)
        Assert.Equal(1,domain.ReservedCount)
        Assert.Contains(request.Source,candidates)
        for candidate in candidates |> List.filter ((<>) request.Source) do
            Assert.Equal<WalkerPivotChoice list>(request.Source.Connections,candidate.Connections)
            Assert.Equal<WalkerFootChoice list>(request.Source.Feet,candidate.Feet)
            let parts = candidate.Bodies |> List.find (fun body -> body.Body=ground) |> _.Parts
            let pins = candidate.Mounts |> List.filter (fun pin -> pin.Id.StartsWith "scaffold-link-")
            for fixedPart in fixedParts do
                Assert.Contains(fixedPart,parts)
                Assert.Contains(pins,fun pin -> contacts pin fixedPart |> List.isEmpty |> not)
            for pin in pins do
                let engaged = parts |> List.filter (fun part -> contacts pin part |> List.isEmpty |> not)
                Assert.Equal(2,engaged.Length)
                Assert.Equal(0,WalkerPackaging.contactCapacityDeficit pin parts 0)
                let low,high = Catalog.shaftRange pin.Part
                for part in engaged do
                    for along in contacts pin part do
                        let wall = Catalog.socketHalfThickness part.Part
                        Assert.True(along-wall>=low-1e-6 && along+wall<=high+1e-6)

    [<Theory>]
    [<InlineData(0)>]
    [<InlineData(1)>]
    let ``no relocated candidate survives when any independent interface has no free round socket`` index =
        let request,screened = unmountedInterfaces ()
        let request = withoutFreeSocket index request
        let candidates = WalkerScaffold.options request screened |> unwrap
        Assert.Equal<WalkerGenome list>([request.Source],candidates)
        Assert.Empty(WalkerChassis.planAndRefine request |> unwrap)

    [<Fact>]
    let ``planned stock chassis replaces inherited rails while leaving independent admission open`` () =
        let request,screened = unmountedInterfaces ()
        let retained = {Id="retained-nonbackbone-mount";Part="4459.dat";Color=0
                        Position=Vec3.create 1000 1000 1000;Rotation=Rotation.shaft 0.0}
        let request = {request with Source={request.Source with Mounts=retained::request.Source.Mounts}}
        let refinements = WalkerChassis.planAndRefine request |> unwrap
        let candidate = refinements |> List.choose _.Candidate |> List.head
        let ground = request.Program.Bodies |> List.find _.Grounded |> _.Id
        let parts = candidate.Source.Bodies |> List.find (fun body -> body.Body=ground) |> _.Parts
        let structural = parts |> List.filter (fun part ->
            part.Id.Contains "frame-upright-" || part.Id.StartsWith "scaffold-link-")
        let pins = candidate.Source.Mounts |> List.filter (fun pin -> pin.Id.StartsWith "scaffold-link-")
        Assert.DoesNotContain(parts,fun part -> part.Id.StartsWith "rail-" || part.Id.StartsWith "bridge-")
        Assert.Contains(parts,fun part -> part.Id.Contains "-rail-beam-")
        Assert.Contains(pins,fun pin -> pin.Id.Contains "-splice-")
        Assert.Equal<WalkerPivotChoice list>(request.Source.Connections,candidate.Source.Connections)
        Assert.Equal<WalkerFootChoice list>(request.Source.Feet,candidate.Source.Feet)
        Assert.Contains(retained,candidate.Source.Mounts)
        Assert.Contains(ConstructionSearch.openGoals candidate.Proof,fun goal -> goal.External && goal.Id="independent-admission")
        ConstructionSearch.validate candidate.Proof |> ignore
        for pin in pins do
            let engaged = structural |> List.filter (fun part -> contacts pin part |> List.isEmpty |> not)
            Assert.Equal(2,engaged.Length)
            let low,high = Catalog.shaftRange pin.Part
            for part in engaged do
                for along in contacts pin part do
                    let wall = Catalog.socketHalfThickness part.Part
                    Assert.True(along-wall>=low-1e-6 && along+wall<=high+1e-6)
        Assert.True(WalkerMotionSpace.fitsFixed (structural @ pins) (structural @ pins))
        let interfaces = request.Source.Connections |> List.filter (fun connection ->
            not(List.contains connection.Placement.Id request.ObsoletePartIds)
            && request.Program.Hinges |> List.exists (fun hinge ->
                List.contains hinge.Id connection.Hinges && (hinge.A.Body=ground || hinge.B.Body=ground)))
                         |> List.map _.Placement
        Assert.True(WalkerMotionSpace.fitsFixed (structural @ pins) interfaces)
        let frameDomain = WalkerScaffold.options request screened |> unwrap
        Assert.Contains(candidate.Source,frameDomain)
        for refinement in refinements do
            Assert.InRange(refinement.Search.Visited,1,WalkerChassis.maximumRefinementStates)

    [<Fact>]
    let ``stepped stock supports bridge interfaces beyond one pin reach`` () =
        let request,_ = unmountedInterfaces ()
        let ids = request.Source.Bodies |> List.collect _.Parts |> List.filter (fun part -> part.Id.StartsWith "leg-1-") |> List.map _.Id |> Set.ofList
        let shift (part: WalkerPlacement) =
            {part with Position={part.Position with Z=part.Position.Z+80.0}}
        let source =
            {request.Source with
                Bodies=request.Source.Bodies |> List.map (fun body ->
                    {body with Parts=body.Parts |> List.map (fun part -> if ids.Contains part.Id then shift part else part)})
                Connections=request.Source.Connections |> List.map (fun connection ->
                    if connection.Hinges |> List.exists (fun hinge -> hinge.StartsWith "leg-1-") then
                        {connection with Placement=shift connection.Placement}
                    else connection)
                Mounts=request.Source.Mounts |> List.map (fun part -> if part.Id.StartsWith "leg-1-" then shift part else part)
                Feet=request.Source.Feet |> List.map (WalkerFootChoice.shiftParts ids 80.0)}
        let candidate =
            WalkerChassis.planAndRefine {request with Source=source} |> unwrap
            |> List.choose _.Candidate |> List.head
        let support = candidate.Source.Bodies |> List.collect _.Parts
                      |> List.filter (fun part -> part.Id.Contains "-support-1-beam-")
        Assert.True(support.Length>1)
        let planes = support |> List.map _.Position.Z
        Assert.True((List.max planes)-(List.min planes)>=40.0)
        Assert.Equal<WalkerPivotChoice list>(source.Connections,candidate.Source.Connections)
        Assert.True(WalkerMotionSpace.fitsFixed (support @ candidate.Source.Mounts) support)

    [<Fact>]
    let ``Jansen chassis jointly selects inward bent supports and backtracks globally on conflicts`` () =
        let program,source = JansenSeeds.sharedWalker 4
        let screened = Realization.screen program 72 |> unwrap
        let original = WalkerPackaging.rebuildRequest screened source
        let request = {original with Source=WalkerPackaging.bearingStackOptions original |> List.last}
        let refinements = WalkerChassis.planAndRefine request |> unwrap
        let refinement = refinements |> List.find (fun result -> result.Candidate.IsSome)
        let candidate = refinement.Candidate.Value
        let ground = program.Bodies |> List.find _.Grounded |> _.Id
        let frame = candidate.Source.Bodies |> List.find (fun body -> body.Body=ground) |> _.Parts
        let stock = frame |> List.filter (fun part ->
            part.Id.StartsWith "scaffold-link-" || part.Id.StartsWith "jansen-")
        let pins = candidate.Source.Mounts |> List.filter (fun pin -> pin.Id.StartsWith "scaffold-link-")
        let retained = request.Source.Connections |> List.filter (fun connection ->
            not(List.contains connection.Placement.Id request.ObsoletePartIds)) |> List.map _.Placement
        let occupied = retained @ (request.Drive.Axles |> List.map snd)
        let walking =
            {request.Source with
                Bodies=request.Source.Bodies |> List.map (fun body ->
                    {body with
                        Parts=body.Parts |> List.filter (fun part ->
                            not(List.contains part.Id request.ObsoletePartIds) && (Catalog.gearTeeth part.Part).IsNone)})
                Connections=request.Source.Connections |> List.filter (fun connection ->
                    not(List.contains connection.Placement.Id request.ObsoletePartIds))}
        let space = WalkerMotionSpace.reserveWithGround request.GroundClearance screened walking |> unwrap
        Assert.True(WalkerMotionSpace.fits space ground (stock @ pins))
        Assert.True(WalkerMotionSpace.fitsFixed (stock @ pins) (stock @ pins @ retained))
        Assert.Equal<WalkerPivotChoice list>(request.Source.Connections,candidate.Source.Connections)
        Assert.Equal<WalkerFootChoice list>(request.Source.Feet,candidate.Source.Feet)
        Assert.Contains(ConstructionSearch.openGoals candidate.Proof,fun goal -> goal.External)
        for index in 0..3 do
            Assert.Contains(candidate.Proof.Steps,fun step -> step.Goal = $"support-{index}")
        let fixedPart = stock |> List.find (fun part -> part.Id="jansen-0-1-part-ground")
        let mount = pins |> List.find (fun pin -> pin.Id.Contains "-support-1-bent-mount-pin")
        Assert.NotEmpty(contacts mount fixedPart)
        Assert.True(mount.Position.Z<fixedPart.Position.Z)
        let bent = stock |> List.filter (fun part -> part.Id.Contains "-support-1-bent-")
        Assert.True(bent.Length>=2)
        Assert.Contains(bent,fun beam -> Vec3.length(Vec3.cross beam.Rotation.Z bent.Head.Rotation.Z)>1e-6)
        for pin in pins do
            let engaged = stock |> List.filter (fun part -> not(List.isEmpty(contacts pin part)))
            Assert.Equal(2,engaged.Length)
            Assert.Equal(0,WalkerPackaging.contactCapacityDeficit pin stock 0)
            let low,high = Catalog.shaftRange pin.Part
            for part in engaged do
                for along in contacts pin part do
                    let wall = Catalog.socketHalfThickness part.Part
                    Assert.True(along-wall>=low-1e-6 && along+wall<=high+1e-6)
            Assert.DoesNotContain(occupied,fun other ->
                pin.Id<>other.Id && Catalog.shaftsOverlap pin.Part pin.Position pin.Rotation other.Part other.Position other.Rotation)
        for result in refinements do
            Assert.InRange(result.Search.Visited,1,WalkerChassis.maximumRefinementStates)
            for domain in result.Search.Domains |> List.filter (fun domain -> domain.Goal.StartsWith "support-") do
                Assert.InRange(domain.Choices.Length,1,WalkerChassis.maximumRoutesPerSupport)
        let backtracked =
            refinements |> List.find (fun result ->
                result.Candidate.IsSome && result.Search.Rejections |> List.exists (fun gate -> gate.Code="incompatible-chassis-stock"))
        Assert.Contains((ConstructionSearch.knowledge backtracked.Search).Conflicts,fun conflict -> conflict.Bindings.Length>2)
        let backtrackedSource = backtracked.Candidate.Value.Source
        let frame = backtrackedSource.Bodies |> List.find (fun body -> body.Body=ground) |> _.Parts
        let stock = frame |> List.filter (fun part -> part.Id.StartsWith "scaffold-link-" || part.Id.StartsWith "jansen-")
        let pins = backtrackedSource.Mounts |> List.filter (fun pin -> pin.Id.StartsWith "scaffold-link-")
        Assert.True(WalkerMotionSpace.fitsFixed (stock @ pins) (stock @ pins @ retained))

    [<Fact>]
    let ``exhausted local shifts also attempt a grid relocation above the complete swept envelope`` () =
        let request,screened = unmountedInterfaces ()
        let request = withoutFreeSocket 0 request
        let inspections = ResizeArray<WalkerConstructionInspection>()
        let candidates =
            WalkerScaffold.optionsObserved (Some(fun produce -> inspections.Add(produce ()))) request screened |> unwrap
        Assert.Equal<WalkerGenome list>([request.Source],candidates)
        let ground = request.Program.Bodies |> List.find _.Grounded |> _.Id
        let backbone =
            request.Source.Bodies |> List.find (fun body -> body.Body=ground) |> _.Parts
            |> List.filter (fun part -> part.Id.StartsWith "rail-" || part.Id.StartsWith "bridge-")
        let original = backbone.Head
        Assert.Contains(inspections,fun inspection ->
            let moved = inspection.Candidate |> List.find (fun envelope -> envelope.Part=original.Id)
            let before = WalkerMotionSpace.partEnvelope original
            let shift = moved.High.Y-before.High.Y
            let sweptTop = inspection.Reserved |> List.minBy _.Low.Y |> _.Low.Y
            let backboneBottom =
                inspection.Candidate |> List.filter (fun envelope -> backbone |> List.exists (fun part -> part.Id=envelope.Part))
                |> List.maxBy _.High.Y |> _.High.Y
            shift < -72.0 && abs(shift/20.0-round(shift/20.0))<1e-6
            && backboneBottom<=sweptTop-20.0+1e-6)
