namespace LegoWalkers

open System.Collections.Generic

module WalkerScaffold =
    let maximumAlternatives = 12

    let balanceForSource (request: WalkerPackagingRequest) (source: WalkerGenome) =
        request.Balance |> Option.map (fun model ->
            let original = (request.Source.Bodies |> List.collect _.Parts) @ request.Source.Mounts
                           @ (request.Source.Connections |> List.map _.Placement)
                           |> List.map (fun p -> PartId.ofString p.Id,p) |> Map.ofList
            let selected = (source.Bodies |> List.collect _.Parts) @ source.Mounts
                           @ (source.Connections |> List.map _.Placement)
                           |> List.map (fun p -> PartId.ofString p.Id,p) |> Map.ofList
            let point raw : Point3<InstanceSpace> = LDrawGeometry.point raw
            let mass,momentX,momentY,momentZ =
                Option.defaultValue [] model.ScaffoldComponents
                |> List.fold (fun (total,mx,my,mz) measured ->
                    let center = point measured.CenterLdu
                    match Map.tryFind (PartId.ofString measured.Part) selected with
                    | None ->
                        total-measured.MassKg,
                        mx-measured.MassKg*Point3.x center,
                        my-measured.MassKg*Point3.y center,
                        mz-measured.MassKg*Point3.z center
                    | Some placed ->
                        let previous = original[PartId.ofString measured.Part]
                        let before : RigidTransform<PartSpace, InstanceSpace> =
                            RigidTransform.create (point previous.Position) previous.Rotation
                        let after : RigidTransform<PartSpace, InstanceSpace> =
                            RigidTransform.create (point placed.Position) placed.Rotation
                        let moved = center |> RigidTransform.inversePoint before |> RigidTransform.transformPoint after
                        let delta = Point3.difference moved center
                        total,mx+measured.MassKg*Displacement3.x delta,
                        my+measured.MassKg*Displacement3.y delta,mz+measured.MassKg*Displacement3.z delta)
                    (model.TotalMassKg,model.TotalMassKg*Point3.x (point model.CenterOfMassLdu),
                     model.TotalMassKg*Point3.y (point model.CenterOfMassLdu),model.TotalMassKg*Point3.z (point model.CenterOfMassLdu))
            let supportCenter,supportHalfSpan =
                if source.Feet=request.Source.Feet then model.SupportCenterLdu,model.SupportHalfSpanLdu else
                let depths = source.Feet |> List.collect WalkerFootChoice.contacts |> List.map _.Depth
                let low,high = List.min depths,List.max depths
                if high-low<=1e-6 then invalidArg "source" "An axial stack must retain nondegenerate stance width."
                {model.SupportCenterLdu with Z=(low+high)/2.0},{model.SupportHalfSpanLdu with Z=(high-low)/2.0}
            {model with TotalMassKg=mass
                        CenterOfMassLdu=Point3.create ((1.0/mass)*momentX) ((1.0/mass)*momentY) ((1.0/mass)*momentZ) |> LDrawGeometry.rawPoint
                        SupportCenterLdu=supportCenter;SupportHalfSpanLdu=supportHalfSpan
                        ScaffoldComponents=model.ScaffoldComponents |> Option.map (List.filter (fun c -> selected.ContainsKey (PartId.ofString c.Part)))})

    let private candidateOptionsInSpace progress inspect (request: WalkerPackagingRequest) space acceptsDrive =
        let context = WalkerChassis.interfaces request
        let namespacePrefix,ground = context.Prefix,context.Ground
        let sourceGround,removed = context.SourceGround,context.Removed
        let interfaces,fixedParts,backbone = context.InterfacePins,context.FixedParts,context.Backbone
        let keptMounts = context.KeptMounts
        let attachments = context.Supports |> List.map (fun support -> support.Sockets |> List.map LDrawGeometry.rawPoint)
        let candidates () =
            let checkedParts = Dictionary<WalkerPlacement,bool>()
            let mutable examined,rejected,hits = 0,0,0
            let report (part: WalkerPlacement) =
                progress |> Option.iter (fun report ->
                    report {Phase="enumerating";Goal="frame";Rule="relocate-backbone-and-route-walking-sockets"
                            Checked=examined;Rejected=rejected;CacheHits=hits
                            Current = $"{part.Id} ({part.Part})"})
            let clear part =
                report part
                let accepted =
                    match checkedParts.TryGetValue part with
                    | true,accepted -> hits<-hits+1;accepted
                    | _ ->
                        let accepted = WalkerMotionSpace.fits space ground [part] && acceptsDrive [part]
                        checkedParts.Add(part,accepted)
                        examined<-examined+1
                        if not accepted then rejected<-rejected+1
                        accepted
                report part
                accepted
            let covered = WalkerChassis.covered
            let reserved = WalkerMotionSpace.envelopes space
            let topShifts =
                if reserved.IsEmpty || backbone.IsEmpty then []
                else
                    let sweptTop = reserved |> List.minBy _.Low.Y |> _.Low.Y
                    let backboneBottom = backbone |> List.map WalkerMotionSpace.partEnvelope |> List.maxBy _.High.Y |> _.High.Y
                    let shift = 20.0 * System.Math.Floor((sweptTop-20.0-backboneBottom)/20.0)
                    [Vec3.create 0 (min -20.0 shift) 0]
            let shifts =
                [Vec3.create 0 -24 0;Vec3.create 0 -48 0;Vec3.create 0 -72 0
                 Vec3.create -40 -24 0;Vec3.create 40 -24 0
                 Vec3.create 0 -24 -40;Vec3.create 0 -24 40]
                @ topShifts |> List.distinct
            let alternatives = seq {
                if not backbone.IsEmpty && not fixedParts.IsEmpty && not attachments.IsEmpty then
                    for delta in shifts do
                        for side in [1;-1] do
                            let moved = backbone |> List.map (fun p -> {p with Position=Vec3.add p.Position delta})
                            let mounts = keptMounts |> List.map (fun p ->
                                             if backbone |> List.exists (WalkerStructural.engaged p) then
                                                 {p with Position=Vec3.add p.Position delta}
                                             else p)
                            let anchors = moved |> List.collect WalkerChassis.sockets |> List.distinct
                            let parts,pins = ResizeArray<WalkerPlacement>(),ResizeArray<WalkerPlacement>()
                            let mutable possible = (moved @ fixedParts @ mounts) |> List.forall clear
                            for index,socketChoices in List.indexed attachments do
                                if possible then
                                    let prefix = $"{namespacePrefix}-{index}"
                                    let fixedStock = moved @ fixedParts @ List.ofSeq parts
                                    let occupied = mounts @ List.ofSeq pins @ interfaces
                                    let accepts (beams,connectors) =
                                        (beams @ connectors) |> List.forall (fun p ->
                                            clear p && WalkerMotionSpace.fitsFixed [p] (fixedStock @ occupied))
                                        && acceptsDrive (fixedStock @ List.ofSeq pins @ beams @ connectors)
                                    let route =
                                        RankedCandidates.create (fun socket ->
                                            anchors |> List.map (Vec3.distance socket) |> List.min)
                                            [socketChoices]
                                        |> RankedCandidates.tryPick (fun socket ->
                                            let center = request.Source.Feet |> List.averageBy _.Depth
                                            let plane = socket.Z+(if socket.Z<center then -20.0 else 20.0)
                                            WalkerPackaging.motionSupportCandidatesWithPruning accepts side prefix anchors occupied socket plane
                                            |> BoundedCandidates.tryPick (fun (beams,connectors) ->
                                                match WalkerPackaging.pin (prefix+"-mount-pin") socket {socket with Z=plane} with
                                                | Error _ -> None
                                                | Ok mount ->
                                                    let allPins = connectors @ [mount]
                                                    let structural = fixedStock @ beams
                                                    if clear mount && WalkerMotionSpace.fitsFixed [mount] (fixedStock @ occupied)
                                                       && List.ofSeq pins @ allPins |> List.forall (covered structural) then
                                                        Some(beams,allPins)
                                                    else None))
                                    match route with
                                    | None -> possible<-false
                                    | Some(beams,connectors) -> parts.AddRange beams;pins.AddRange connectors
                            inspect |> Option.iter (fun report -> report (fun () ->
                                {Goal="frame";Rule="relocate-backbone-and-route-walking-sockets"
                                 Fixed=fixedParts |> List.map WalkerMotionSpace.partEnvelope
                                 Candidate=(moved @ List.ofSeq parts) |> List.map WalkerMotionSpace.partEnvelope
                                 Reserved=reserved;Conflicts=[]
                                 Checked=examined;Rejected=rejected;CacheHits=hits}))
                            if possible && pins |> Seq.forall (covered (moved @ fixedParts @ List.ofSeq parts)) then
                                let kept = sourceGround.Parts |> List.filter (fun p -> removed.Contains p.Id || request.Targets |> List.exists (fun t -> t.Placement.Id=p.Id))
                                yield {request.Source with
                                           Bodies=request.Source.Bodies |> List.map (fun b ->
                                               if b.Body=ground then {b with Parts=kept @ fixedParts @ moved @ List.ofSeq parts} else b)
                                           Mounts=(request.Source.Mounts |> List.filter (fun p -> removed.Contains p.Id)) @ mounts @ List.ofSeq pins}
            }
            let candidates = alternatives |> RankedCandidates.prefix (maximumAlternatives-1) (fun _ -> ())
                                          |> RankedCandidates.bound (maximumAlternatives-1) []
            let planned =
                WalkerChassis.refinements progress inspect request space acceptsDrive context
                |> Seq.choose _.Candidate |> Seq.truncate WalkerChassis.maximumCandidates |> Seq.map _.Source |> Seq.toList
            let fixedLayout = request.Targets |> List.forall (fun t -> t.ToleranceLdu=Vec3.zero)
            let rank source = (if (source=request.Source)=fixedLayout then 0 else 1),(if List.contains source planned then 0 else 1)
            RankedCandidates.merge rank
                [RankedCandidates.create rank [planned];RankedCandidates.ofBounded candidates;RankedCandidates.create rank [[request.Source]]]
            |> RankedCandidates.bound maximumAlternatives [request.Source]
        candidates ()

    let candidateOptionsProgressObserved progress inspect (request: WalkerPackagingRequest) screened =
        let walking = {request with Drive={request.Drive with Gears=[]}}
        WalkerPackaging.motionSpace walking screened
        |> Result.map (fun space -> candidateOptionsInSpace progress inspect request space (fun _ -> true))

    let driveCandidateOptionsProgressObserved progress inspect request screened =
        WalkerPackaging.plannedDriveSpace request screened
        |> Result.map (fun (space,accepts) ->
            candidateOptionsInSpace progress inspect request space accepts
            |> BoundedCandidates.toList |> List.filter (fun source ->
                let frame,removed = WalkerPackaging.scaffold {request with Source=source}
                let stock = frame @ (source.Mounts |> List.filter (fun part -> not(removed.Contains part.Id)))
                source=request.Source ||
                (WalkerMotionSpace.fits space (request.Program.Bodies |> List.find _.Grounded |> _.Id) stock && accepts stock))
            |> List.singleton |> RankedCandidates.create (fun _ -> ())
            |> RankedCandidates.bound maximumAlternatives [])

    let optionsProgressObserved progress inspect request screened =
        candidateOptionsProgressObserved progress inspect request screened |> Result.map BoundedCandidates.toList

    let optionsObserved inspect request screened = optionsProgressObserved None inspect request screened

    let options request screened = optionsObserved None request screened
