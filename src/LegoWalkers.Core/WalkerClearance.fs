namespace LegoWalkers

open System
open System.IO

type WalkerClearanceContact = {
    Parts: string list
    Bodies: string list
    InputAngleRadians: float
    FirstInputAngleRadians: float
    ClearanceLdu: float
    PointA: Vec3
    PointB: Vec3
}

type WalkerClearanceReport = {
    Version: string
    Status: string
    Score: float
    RodRadiusLdu: float
    WarningMarginLdu: float
    SampledPoses: int
    RefinedIntervals: int
    MotorTurnsCovered: float
    EndpointRepeats: bool
    SamplingFailure: string option
    SuspectPairs: int
    Contacts: WalkerClearanceContact list
    UnmodeledParts: string list
    DynamicTrials: int
    Limitations: string list
}

module WalkerClearance =
    let version = "kinematic-clearance-v1"
    let rodRadius = 3.0
    let warningMargin = 2.0
    let private clamp low high value = max low (min high value)

    let segmentDistanceMeasured (a: Point3<'Space>) (b: Point3<'Space>) (c: Point3<'Space>) (d: Point3<'Space>) =
        let u,v,w = Point3.difference b a,Point3.difference d c,Point3.difference a c
        let aa,bb,cc = Displacement3.dot u u,Displacement3.dot u v,Displacement3.dot v v
        let dd,ee = Displacement3.dot u w,Displacement3.dot v w
        let s,t =
            if aa < 1e-12<ldu^2> && cc < 1e-12<ldu^2> then 0.0,0.0
            elif aa < 1e-12<ldu^2> then 0.0,clamp 0.0 1.0 (ee/cc)
            elif cc < 1e-12<ldu^2> then clamp 0.0 1.0 (-dd/aa),0.0
            else
                let determinant = aa*cc-bb*bb
                let s = if determinant > 1e-12<ldu^4> then clamp 0.0 1.0 ((bb*ee-cc*dd)/determinant) else 0.0
                let t = (bb*s+ee)/cc
                if t < 0.0 then clamp 0.0 1.0 (-dd/aa),0.0
                elif t > 1.0 then clamp 0.0 1.0 ((bb-dd)/aa),1.0
                else s,t
        let p,q = Point3.translate a (Displacement3.scale s u),Point3.translate c (Displacement3.scale t v)
        Point3.distance p q,p,q

    /// Raw LDraw compatibility boundary; the distance kernel retains frame and length information.
    let segmentDistance a b c d =
        let point raw : Point3<WorldSpace> = LDrawGeometry.point raw
        let distance,p,q = segmentDistanceMeasured (point a) (point b) (point c) (point d)
        float distance,LDrawGeometry.rawPoint p,LDrawGeometry.rawPoint q

    let segmentBoxDistanceMeasured (a: Point3<'Space>) (b: Point3<'Space>) (low: Point3<'Space>) (high: Point3<'Space>) =
        let coordinates p = [Point3.x p;Point3.y p;Point3.z p]
        let offset = Point3.difference b a
        let start,delta = coordinates a,[Displacement3.x offset;Displacement3.y offset;Displacement3.z offset]
        let axes = List.zip (List.zip start delta) (List.zip (coordinates low) (coordinates high))
        let breaks =
            [0.0;1.0] @ (axes |> List.collect (fun ((origin,d),(lo,hi)) ->
                if abs d < 1e-12<ldu> then []
                else [(lo-origin)/d;(hi-origin)/d] |> List.filter (fun t -> t > 0.0 && t < 1.0)))
            |> List.distinct |> List.sort
        let candidates = breaks @ [
            for left,right in List.pairwise breaks do
                let middle = (left+right)/2.0
                let active = axes |> List.choose (fun ((origin,d),(lo,hi)) ->
                    let point = origin+middle*d
                    if point < lo then Some (d,origin-lo)
                    elif point > hi then Some (d,origin-hi)
                    else None)
                let aa = active |> List.sumBy (fun (d,_) -> d*d)
                if aa > 1e-12<ldu^2> then
                    let bb = active |> List.sumBy (fun (d,offset) -> d*offset)
                    yield clamp left right (-bb/aa)
        ]
        candidates |> List.map (fun t ->
            let p = Point3.translate a (Displacement3.scale t (Point3.difference b a))
            let q = Point3.create (clamp (Point3.x low) (Point3.x high) (Point3.x p))
                                 (clamp (Point3.y low) (Point3.y high) (Point3.y p))
                                 (clamp (Point3.z low) (Point3.z high) (Point3.z p))
            Point3.distance p q,p,q) |> List.minBy (fun (distance,_,_) -> distance)

    let segmentBoxDistance a b low high =
        let point raw : Point3<PartSpace> = LDrawGeometry.point raw
        let distance,p,q = segmentBoxDistanceMeasured (point a) (point b) (point low) (point high)
        float distance,LDrawGeometry.rawPoint p,LDrawGeometry.rawPoint q

    let private linkParts = Set.ofList ["32523.dat";"60483.dat";"32316.dat";"32524.dat";"32525.dat";
                                        "32526.dat";"32271.dat";"32063.dat";"6632.dat"]
    let internal bounds part =
        // Local housing envelopes measured from the pinned LDraw library, not exact collision surfaces.
        match part with
        | "58123.dat" -> Some (Vec3.create -40 -73.7777 -40,Vec3.create 40 24 40)
        | "58119.dat" -> Some (Vec3.create -110 -89 -40,Vec3.create 110 70 40)
        | "58121.dat" -> Some (Vec3.create -50 -49.36 0,Vec3.create 50 49.36 120)
        | "6632.dat" -> Some (Vec3.create -9 -5 -9,Vec3.create 9 5 49)
        | part -> Realization.bounds part

    let internal initialEnvelope (p: WalkerPlacement) =
            let local : Bounds3<PartSpace> option =
                match Catalog.gearTeeth p.Part with
                | Some teeth ->
                    let radius = float teeth * 1.25<ldu> + 4.0<ldu>
                    Some(Bounds3.create (Point3.create -radius -radius -10.0<ldu>) (Point3.create radius radius 10.0<ldu>))
                | None when (Catalog.get p.Part).Connector.IsSome ->
                    let low,high = Catalog.shaftRange p.Part
                    Some(Bounds3.create (Point3.create (low*1.0<ldu>) -10.0<ldu> -10.0<ldu>)
                                        (Point3.create (high*1.0<ldu>) 10.0<ldu> 10.0<ldu>))
                | None -> bounds p.Part |> Option.map LDrawGeometry.bounds
            local |> Option.map (fun bounds ->
                let placement : RigidTransform<PartSpace, InstanceSpace> =
                    RigidTransform.create (LDrawGeometry.point p.Position) p.Rotation
                bounds |> Bounds3.corners
                |> List.map (RigidTransform.transformPoint placement) |> Bounds3.ofPoints)
    let internal envelopeOverlapRisk (a: Bounds3<InstanceSpace> option) (b: Bounds3<InstanceSpace> option) =
        match a,b with
        | Some a,Some b -> Bounds3.overlapDepth a b
        | _ -> 0.0<ldu>

    let internal initialOverlapRisk a b =
        envelopeOverlapRisk (initialEnvelope a) (initialEnvelope b)

    let internal initialFootFloor (g: WalkerGenome) =
        let feet = g.Feet |> List.collect WalkerFootChoice.contacts |> List.map _.Part |> Set.ofList
        let envelopes =
            g.Bodies |> List.collect _.Parts |> List.filter (fun p -> feet.Contains p.Id)
            |> List.map (fun p -> p.Id,initialEnvelope p)
        if envelopes.Length<>feet.Count || envelopes |> List.exists (snd >> Option.isNone) then
            invalidArg "feet" "Initial foot clearance requires bounded envelopes for every physical foot."
        envelopes |> List.map (snd >> Option.get >> Bounds3.high >> Point3.y) |> List.max

    let internal initialGroundIntrusion floor (p: WalkerPlacement) =
        initialEnvelope p |> Option.map (fun bounds -> max 0.0<ldu> (Point3.y (Bounds3.high bounds)-floor))
        |> Option.defaultWith (fun () -> invalidArg "part" $"No bounded initial envelope for {p.Id}.")

    let writeInitialGround directory (g: WalkerGenome) =
        let floor = initialFootFloor g
        let feet = g.Feet |> List.collect WalkerFootChoice.contacts |> List.map _.Part |> Set.ofList
        let parts = g.Bodies |> List.collect _.Parts
        let modeled,unmodeled = parts |> List.partition (fun p -> (initialEnvelope p).IsSome)
        let intrusions =
            modeled |> List.filter (fun p -> not (feet.Contains p.Id))
            |> List.map (fun p -> {| part = p.Id; intrusionLdu = initialGroundIntrusion floor p |> float |})
            |> List.filter (fun p -> p.intrusionLdu>1e-6) |> List.sortByDescending _.intrusionLdu
        File.WriteAllText(Path.Combine(directory,"initial-ground-clearance.json"),Realization.json {|
            version = "initial-foot-clearance-v1"; authority = "advisory-only"
            footEnvelopeFloorYLdu = float floor; intrusions = intrusions
            unmodeledParts = unmodeled |> List.map _.Id; dynamicTrials = 0
            limitations = ["Initial LDraw pose only; positive Y points down."
                           "Conservative housing/part envelopes, not exact permitted contact surfaces."
                           "No static-balance or whole-gait support requirement; exact reconstruction and simulation remain mandatory."]
        |}+"\n")

    let private pose (value: MotionPose) : RigidTransform<BodySpace, InstanceSpace> =
        RigidTransform.create (LDrawGeometry.point value.Origin) (Rotation.aroundZ value.Angle)

    let private relative (origin: MotionPose) (point: Point3<InstanceSpace>) : Point3<BodySpace> =
        let inverseRotation : RigidTransform<InstanceSpace, BodySpace> =
            RigidTransform.create (Point3.create 0.0<ldu> 0.0<ldu> 0.0<ldu>) (Rotation.aroundZ -origin.Angle)
        let offset = Point3.difference point (LDrawGeometry.point origin.Origin)
        let rotated = RigidTransform.transformDisplacement inverseRotation offset
        Point3.create (Displacement3.x rotated) (Displacement3.y rotated) (Displacement3.z rotated)

    let internal sweptEnvelope (initial: MotionFrame) (frames: MotionFrame list) body (part: WalkerPlacement) =
        let origin = initial.Poses[body]
        let offset = relative origin (LDrawGeometry.point part.Position)
        let boxes = frames |> List.choose (fun frame ->
            let current = frame.Poses[body]
            let rotate = Rotation.apply (Rotation.aroundZ (current.Angle-origin.Angle))
            initialEnvelope {part with Position=RigidTransform.transformPoint (pose current) offset |> LDrawGeometry.rawPoint
                                       Rotation={X=rotate part.Rotation.X;Y=rotate part.Rotation.Y;Z=rotate part.Rotation.Z}})
        if boxes.IsEmpty then None
        else
            boxes |> List.collect (fun bounds -> [Bounds3.low bounds;Bounds3.high bounds]) |> Bounds3.ofPoints |> Some

    type private Shape = {
        Part: WalkerPlacement
        Body: BodyId
        Rods: (Point3<PartSpace> * Point3<PartSpace>) list
        Box: Bounds3<PartSpace> option
    }

    let private shapes (s: ScreenedMotion) (g: WalkerGenome) =
        let grounded = s.Program.Bodies |> List.filter _.Grounded |> List.map _.Id |> Set.ofList
        g.Bodies |> List.collect (fun body ->
            body.Parts |> List.map (fun part ->
                let rods =
                    if not (grounded.Contains body.Body) && linkParts.Contains part.Part then
                        let points = (Catalog.get part.Part).Ports |> List.map (_.Position >> LDrawGeometry.point) |> List.distinct
                        let reduced = points |> List.fold (fun acc point ->
                            let collinear previous last =
                                let a,b = Point3.difference last previous,Point3.difference point last
                                let x,y,z = Displacement3.cross a b
                                sqrt (x*x+y*y+z*z) < 1e-8<ldu^2> && Displacement3.dot a b > 0.0<ldu^2>
                            match acc with
                            | last::previous::rest when collinear previous last ->
                                point::previous::rest
                            | _ -> point::acc) [] |> List.rev
                        List.pairwise reduced
                    else []
                { Part = part; Body = BodyId.ofString body.Body; Rods = rods
                  Box = if rods.IsEmpty then bounds part.Part |> Option.map LDrawGeometry.bounds else None }))

    let private world (s: ScreenedMotion) (frame: MotionFrame) shape (local: Point3<PartSpace>) =
        let id = BodyId.value shape.Body
        let initial = s.Frames.Head.Poses[id]
        let placement : RigidTransform<PartSpace, InstanceSpace> =
            RigidTransform.create (LDrawGeometry.point shape.Part.Position) shape.Part.Rotation
        local |> RigidTransform.transformPoint placement |> relative initial
        |> RigidTransform.transformPoint (pose frame.Poses[id])

    let private local (s: ScreenedMotion) (frame: MotionFrame) shape point =
        let id = BodyId.value shape.Body
        let initial,current = s.Frames.Head.Poses[id],frame.Poses[id]
        let placement : RigidTransform<PartSpace, InstanceSpace> =
            RigidTransform.create (LDrawGeometry.point shape.Part.Position) shape.Part.Rotation
        point |> relative current |> RigidTransform.transformPoint (pose initial)
        |> RigidTransform.inversePoint placement

    let private envelope s frame shape =
        let radius = if shape.Rods.IsEmpty then 0.0<ldu> else rodRadius*1.0<ldu>
        let points =
            match shape.Box with
            | Some bounds -> Bounds3.corners bounds |> List.map (world s frame shape)
            | None -> shape.Rods |> List.collect (fun (a,b) -> [world s frame shape a;world s frame shape b])
        Bounds3.ofPoints points |> Bounds3.expand radius

    let private jointRegions (s: ScreenedMotion) (g: WalkerGenome) frame a b =
        g.Connections |> List.collect (fun pivot ->
            if not (WalkerStructural.engaged pivot.Placement a.Part && WalkerStructural.engaged pivot.Placement b.Part) then []
            else
                s.Program.Hinges |> List.choose (fun hinge ->
                    if List.contains hinge.Id pivot.Hinges
                       && ([hinge.A.Body;hinge.B.Body] |> List.map BodyId.ofString |> Set.ofList) = Set.ofList [a.Body;b.Body] then
                        let joint : Point3<InstanceSpace> =
                            Motion.position s.Graph frame hinge.A |> Result.defaultWith invalidOp |> LDrawGeometry.point
                        let lo,hi = Catalog.shaftRange pivot.Placement.Part
                        let origin : Point3<InstanceSpace> = LDrawGeometry.point pivot.Placement.Position
                        let originZ = Point3.z origin
                        let depths = [originZ+lo*1.0<ldu>*pivot.Placement.Rotation.X.Z
                                      originZ+hi*1.0<ldu>*pivot.Placement.Rotation.X.Z]
                        Some (joint,List.min depths-rodRadius*1.0<ldu>,List.max depths+rodRadius*1.0<ldu>)
                    else None))

    let private trimJoints regions segments =
        regions |> List.fold (fun remaining ((joint: Point3<InstanceSpace>),low,high) ->
            remaining |> List.collect (fun (a,b) ->
                let delta,offset = Point3.difference b a,Point3.difference a joint
                let dx,dy = Displacement3.x delta,Displacement3.y delta
                let x,y = Displacement3.x offset,Displacement3.y offset
                let aa,bb,cc = dx*dx+dy*dy,2.0*(x*dx+y*dy),x*x+y*y-144.0<ldu^2>
                let discriminant = bb*bb-4.0*aa*cc
                if min (Point3.z a) (Point3.z b) < low || max (Point3.z a) (Point3.z b) > high || discriminant < 0.0<ldu^4> then [a,b]
                elif aa < 1e-12<ldu^2> then if cc <= 0.0<ldu^2> then [] else [a,b]
                else
                    let left = max 0.0 ((-bb-sqrt discriminant)/(2.0*aa))
                    let right = min 1.0 ((-bb+sqrt discriminant)/(2.0*aa))
                    let at t = Point3.translate a (Displacement3.scale t (Point3.difference b a))
                    if left >= right then [a,b]
                    else [if left > 1e-9 then yield a,at left
                          if right < 1.0-1e-9 then yield at right,b])) segments

    let private distances s g frame a b =
        let regions = jointRegions s g frame a b
        let rods shape =
            shape.Rods |> List.map (fun (x,y) -> world s frame shape x,world s frame shape y)
            |> trimJoints regions
        let rodsA,rodsB = rods a,rods b
        seq {
            for x,y in rodsA do
                for u,v in rodsB do
                    let distance,p,q = segmentDistanceMeasured x y u v
                    yield distance-2.0*rodRadius*1.0<ldu>,p,q
                match b.Box with
                | Some bounds ->
                    let distance,p,q = segmentBoxDistanceMeasured (local s frame b x) (local s frame b y) (Bounds3.low bounds) (Bounds3.high bounds)
                    yield distance-rodRadius*1.0<ldu>,world s frame b p,world s frame b q
                | None -> ()
            if a.Box.IsSome then
                let bounds = a.Box.Value
                for u,v in rodsB do
                    let distance,q,p = segmentBoxDistanceMeasured (local s frame a u) (local s frame a v) (Bounds3.low bounds) (Bounds3.high bounds)
                    yield distance-rodRadius*1.0<ldu>,world s frame a p,world s frame a q
        }

    let private scan s g modeled frame =
        let placed = modeled |> List.map (fun shape -> shape,envelope s frame shape) |> List.toArray
        [for i in 0..placed.Length-1 do
            let a,aBounds = placed[i]
            for j in i+1..placed.Length-1 do
                let b,bBounds = placed[j]
                if a.Body <> b.Body && not (a.Rods.IsEmpty && b.Rods.IsEmpty)
                   && Bounds3.within 10.0<ldu> aBounds bBounds then
                    let candidates = distances s g frame a b |> Seq.filter (fun (distance,_,_) ->
                        distance <= 10.0<ldu>) |> Seq.toList
                    if not candidates.IsEmpty then
                        let distance,p,q = candidates |> List.minBy (fun (d,_,_) -> d)
                        yield { Parts = [a.Part.Id;b.Part.Id]; Bodies = [BodyId.value a.Body;BodyId.value b.Body]
                                InputAngleRadians = frame.InputAngle; FirstInputAngleRadians = frame.InputAngle
                                ClearanceLdu = float distance; PointA = LDrawGeometry.rawPoint p; PointB = LDrawGeometry.rawPoint q }]

    let private repeats (s: ScreenedMotion) (frames: MotionFrame list) =
        let first,last = frames.Head,List.last frames
        s.Program.Bodies |> List.forall (fun body ->
            let a,b = first.Poses[body.Id],last.Poses[body.Id]
            Point3.distance (LDrawGeometry.point a.Origin : Point3<InstanceSpace>) (LDrawGeometry.point b.Origin) < 1e-5<ldu>
            && abs (atan2 (sin (a.Angle-b.Angle)) (cos (a.Angle-b.Angle))) < 1e-6)

    let internal completeFrames (s: ScreenedMotion) =
        let steps = min 72 (s.Frames.Length-1)
        let mutable frames =
            if s.Frames.Length-1 <= 72 then s.Frames
            else
                let source = List.toArray s.Frames
                [for n in 0..steps -> source[int (Math.Round(float n*float (source.Length-1)/float steps))]]
        let mutable previous = List.last frames
        let mutable turns = 1
        let mutable failure = None
        while turns < 32 && failure.IsNone && not (repeats s frames) do
            let extra = [
                for index in 1..steps do
                    if failure.IsNone then
                        let angle = float (turns*steps+index)*2.0*Math.PI/float steps
                        match Motion.solve s.Graph angle (Some previous) with
                        | Ok next -> previous <- next; yield next
                        | Error error -> failure <- Some $"Sampling stopped at motor angle {angle:G8}: {error}"
            ]
            frames <- frames @ extra
            turns <- turns+1
        frames,failure

    let evaluateFrames s frames g refinedIntervals =
        let all = shapes s g
        let modeled = all |> List.filter (fun shape -> not shape.Rods.IsEmpty || shape.Box.IsSome)
        let minimums =
            frames |> List.collect (scan s g modeled)
            |> List.groupBy _.Parts |> List.map (fun (_,contacts) ->
                let worst = contacts |> List.minBy _.ClearanceLdu
                let suspect = contacts |> List.filter (fun c -> c.ClearanceLdu <= warningMargin)
                let first = if suspect.IsEmpty then worst.InputAngleRadians else (suspect |> List.minBy _.InputAngleRadians).InputAngleRadians
                { worst with FirstInputAngleRadians = first })
            |> List.filter (fun contact -> contact.ClearanceLdu <= warningMargin)
            |> List.sortBy (fun contact -> contact.ClearanceLdu,contact.Parts,contact.InputAngleRadians)
        { Version = version; Status = if minimums.IsEmpty then "no-suspect-at-sampled-poses" else "warning"
          Score = minimums |> List.sumBy (fun contact -> pown (warningMargin-contact.ClearanceLdu) 2)
          RodRadiusLdu = rodRadius; WarningMarginLdu = warningMargin; SampledPoses = frames.Length
          RefinedIntervals = refinedIntervals; MotorTurnsCovered = (List.last frames).InputAngle/(2.0*Math.PI)
          EndpointRepeats = repeats s frames; SuspectPairs = minimums.Length; Contacts = minimums |> List.truncate 32
          SamplingFailure = None
          UnmodeledParts = (all |> List.filter (fun shape -> shape.Rods.IsEmpty && shape.Box.IsNone) |> List.map _.Part.Id)
                           @ (g.Mounts |> List.map _.Id) @ (g.Connections |> List.map (fun c -> c.Placement.Id))
          DynamicTrials = 0
          Limitations = ["Advisory thin link cores and housing/structural boxes, not real collision meshes or a safety certificate."
                         "Local supported hinge contacts are excluded; other contacts between connected links remain checked."
                         "No box-box, connector, gear-tooth, ground, deformation or load-dependent collision checks."
                         "At most 72 primary intervals per turn and 32 motor turns; an unrepeated endpoint means incomplete cycle coverage."
                         "Up to eight near-contact intervals refined at three interior phases; between-sample collisions can be missed."
                         "Lower score only ranks approximate layouts. All existing physical and dynamics gates remain mandatory."] }

    let inspect s g =
        let frames,failure = completeFrames s
        let modeled = shapes s g |> List.filter (fun shape -> not shape.Rods.IsEmpty || shape.Box.IsSome)
        let near = frames |> List.map (fun frame ->
            scan s g modeled frame |> List.map _.ClearanceLdu |> function [] -> Double.PositiveInfinity | values -> List.min values)
        let intervals =
            List.zip (List.pairwise frames) (List.pairwise near)
            |> List.filter (fun (_, (a,b)) -> min a b <= 10.0)
            |> List.sortBy (fun ((a,_),(x,y)) -> min x y,a.InputAngle) |> List.truncate 8
        let mutable refinementFailure = None
        let extra = intervals |> List.collect (fun ((a,b),_) ->
            let mutable previous = a
            [for fraction in [0.25;0.5;0.75] do
                let angle = a.InputAngle+fraction*(b.InputAngle-a.InputAngle)
                match Motion.solve s.Graph angle (Some previous) with
                | Ok frame -> previous <- frame; yield frame
                | Error error -> refinementFailure <- Some $"Refinement unavailable at motor angle {angle:G8}: {error}"])
        let sampled = frames @ extra |> List.sortBy _.InputAngle
        let report = evaluateFrames s sampled g intervals.Length
        let samplingFailure = failure |> Option.orElse refinementFailure
        sampled,{ report with SamplingFailure = samplingFailure
                              Status = if samplingFailure.IsSome || not report.EndpointRepeats then "incomplete-sampling-warning" else report.Status }

    let write directory report =
        File.WriteAllText(Path.Combine(directory,"motion-clearance.json"),Realization.json report+"\n")

    let writePhases directory (s: ScreenedMotion) (r: RealizedWalker) frames (report: WalkerClearanceReport) =
        File.WriteAllText(Path.Combine(directory,"motion-phases.json"),Realization.json {|
            version = "prescribed-motion-phases-v1"; mechanismId = s.MechanismId
            genotypeId = r.GenotypeId; assemblyId = r.AssemblyId
            endpointRepeats = report.EndpointRepeats; samplingFailure = report.SamplingFailure
            parts = r.Assembly.Parts |> List.map _.Id |> List.sort
            frames = frames |> List.map (fun (frame: MotionFrame) -> {|
                inputAngleRadians = frame.InputAngle
                bodies = frame.Poses |> Map.toList |> List.map (fun (id,pose) -> {|
                    id = id; originLdu = [pose.Origin.X;pose.Origin.Y;pose.Origin.Z]; angleRadians = pose.Angle
                |})
            |})
            limitations = ["Prescribed closed-chain poses, not simulated motion or walking qualification."
                           "Finite phase samples; between-sample collisions and load-dependent deformation remain possible."]
        |}+"\n")

    let writeRealization directory s (r: RealizedWalker) =
        let destination = WalkerRealization.write directory s r
        let frames,report = inspect s r.Genome
        write destination report
        writePhases destination s r frames report
        writeInitialGround destination r.Genome
        destination
