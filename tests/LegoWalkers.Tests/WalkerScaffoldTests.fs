namespace LegoWalkers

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
