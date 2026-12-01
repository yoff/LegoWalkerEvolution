namespace LegoWalkers

open System

type MotionGroundClearance = {
    MinimumNonFootClearanceLdu: float
    MaximumRollRadians: float
    MaximumPitchRadians: float
    StanceToleranceLdu: float
}

type MotionGroundPhase = {
    InputAngleRadians: float
    GroundYLdu: float
    SupportCenter: Vec3
    NominalBodyHeightLdu: float
    StanceFeet: string list
    SwingClearanceLdu: (string * float) list
}

type WalkerGroundPlan = {
    MechanismId: string
    Requirements: MotionGroundClearance
    Phases: MotionGroundPhase list
    FootStacks: WalkerFootStack list
}

module WalkerMotionSpace =
    let version = "sampled-motion-ground-reservation-v4"
    let toleranceLdu = 0.25
    let defaultGroundClearance = {
        MinimumNonFootClearanceLdu=8.0;MaximumRollRadians=0.0;MaximumPitchRadians=0.0;StanceToleranceLdu=1.0
    }

    type private Box = {
        Center: Point3<InstanceSpace>
        Axes: Direction3<InstanceSpace> list
        Half: float<ldu> list
        Bounds: Bounds3<InstanceSpace>
    }
    type private Obstacle = {
        Part: WalkerPlacement; Body: BodyId; Poses: (float * Box list) list
        Bounds: Bounds3<InstanceSpace>
    }
    type Space = private {
        JointBodies: Map<PartId,Set<BodyId>>
        Obstacles: Obstacle list
        Samples: int
        Turns: float
        Grounded: Set<BodyId>
        GroundPlan: WalkerGroundPlan option
    }
    type Conflict = { Part: string; Obstacle: string; Body: string; InputAngleRadians: float }
    type Envelope = { Part: string; Body: string; Low: Vec3; High: Vec3 }

    let envelopes space =
        space.Obstacles |> List.map (fun obstacle ->
            {Part=obstacle.Part.Id;Body=BodyId.value obstacle.Body
             Low=Bounds3.low obstacle.Bounds |> LDrawGeometry.rawPoint
             High=Bounds3.high obstacle.Bounds |> LDrawGeometry.rawPoint})

    let private box (center: Point3<InstanceSpace>) (axes: Direction3<InstanceSpace> list) (half: float<ldu> list) =
        let zero = Displacement3.create 0.0<ldu> 0.0<ldu> 0.0<ldu>
        let extent = List.zip axes half |> List.fold (fun total (axis,h) ->
            Displacement3.add total (Displacement3.create (abs (Direction3.x axis)*h) (abs (Direction3.y axis)*h) (abs (Direction3.z axis)*h))) zero
        {Center=center;Axes=axes;Half=half;Bounds=Bounds3.create (Point3.subtractDisplacement center extent) (Point3.translate center extent)}

    let private stockBoxes (part: WalkerPlacement) =
        let placement : RigidTransform<PartSpace, InstanceSpace> =
            RigidTransform.create (LDrawGeometry.point part.Position) part.Rotation
        let at point = RigidTransform.transformPoint placement point
        let axes = [part.Rotation.X;part.Rotation.Y;part.Rotation.Z] |> List.map LDrawGeometry.direction
        let worldAxes : Direction3<InstanceSpace> list =
            [Vec3.create 1 0 0;Vec3.create 0 1 0;Vec3.create 0 0 1] |> List.map LDrawGeometry.direction
        let bounds (low: Point3<PartSpace>) high =
            [box (at (Point3.midpoint low high)) axes
                 [(Point3.x high-Point3.x low)/2.0;(Point3.y high-Point3.y low)/2.0;(Point3.z high-Point3.z low)/2.0]]
        let links = ["32523.dat";"60483.dat";"32316.dat";"32524.dat";"32525.dat";"32526.dat";"32271.dat";"32063.dat";"6632.dat"]
        if List.contains part.Part links then
            let thickness = Catalog.socketHalfThickness part.Part*1.0<ldu>
            let points = (Catalog.get part.Part).Ports |> List.map (_.Position >> LDrawGeometry.point) |> List.distinct
            List.pairwise points |> List.map (fun (a,b) ->
                let delta = Point3.difference b a
                let length = Displacement3.length delta
                let along = Displacement3.normalize delta
                let across = Direction3.cross (LDrawGeometry.direction (Vec3.create 0 1 0)) along
                box (at (Point3.midpoint a b))
                    [RigidTransform.transformDirection placement along;LDrawGeometry.direction part.Rotation.Y;RigidTransform.transformDirection placement across]
                    [length/2.0+9.0<ldu>;thickness;9.0<ldu>])
        else
            match Catalog.gearTeeth part.Part,(Catalog.get part.Part).Connector with
            | Some teeth,_ ->
                let radius = float teeth * 1.25<ldu> + 4.0<ldu>
                [box (LDrawGeometry.point part.Position) worldAxes [radius;radius;10.0<ldu>]]
            | _,Some connector ->
                let rawLow,rawHigh = Catalog.shaftRange part.Part
                let low,high = rawLow*1.0<ldu>,rawHigh*1.0<ldu>
                let radius = if connector=Axle then 6.0<ldu> else 8.001<ldu>
                if abs part.Rotation.X.Z>0.999 then
                    [box (at (Point3.create ((low+high)/2.0) 0.0<ldu> 0.0<ldu>))
                         [worldAxes[2];worldAxes[0];worldAxes[1]] [(high-low)/2.0;radius;radius]]
                else bounds (Point3.create low -radius -radius) (Point3.create high radius radius)
            | _ when List.contains part.Part ["3713.dat";"4265c.dat"] ->
                // A collar's circular rim does not acquire rotating square corners.
                let axis = part.Rotation.Z
                let reference = if abs axis.Y<0.9 then Vec3.create 0 1 0 else Vec3.create 1 0 0
                let across = Vec3.cross reference axis |> Vec3.normalize
                let radial = Vec3.cross axis across
                let half = if part.Part="3713.dat" then 10.0<ldu> else 5.0<ldu>
                [box (LDrawGeometry.point part.Position)
                     ([across;radial;axis] |> List.map LDrawGeometry.direction)
                     [9.001<ldu>;9.001<ldu>;half]]
            | _ ->
                let local =
                    if part.Part="3460.dat" then Some(Vec3.create -80 -4 -10,Vec3.create 80 8 10)
                    else WalkerClearance.bounds part.Part
                match local with
                | Some(low,high) -> bounds (LDrawGeometry.point low) (LDrawGeometry.point high)
                | None -> invalidArg "part" $"No motion-reservation envelope for {part.Id} ({part.Part})."

    let partEnvelope (part: WalkerPlacement) =
        let boxes = stockBoxes part
        let bounds = boxes |> List.collect (fun b -> [Bounds3.low b.Bounds;Bounds3.high b.Bounds]) |> Bounds3.ofPoints
        {Part=part.Id;Body="candidate"
         Low=Bounds3.low bounds |> LDrawGeometry.rawPoint
         High=Bounds3.high bounds |> LDrawGeometry.rawPoint}

    let private boundsOverlap a b = Bounds3.overlapDepth a b > toleranceLdu*1.0<ldu>

    let private overlaps (a: Box) (b: Box) =
        boundsOverlap a.Bounds b.Bounds &&
            let delta = Point3.difference b.Center a.Center
            let axes = a.Axes @ b.Axes @ [for x in a.Axes do for y in b.Axes -> Direction3.cross x y]
            axes |> List.forall (fun axis ->
                let length = Direction3.length axis
                if length<1e-10 then true else
                let axis = Direction3.normalize axis
                let radius shape = List.zip shape.Axes shape.Half |> List.sumBy (fun (v,h) -> abs(Direction3.dot v axis)*h)
                radius a+radius b-abs(Direction3.projection delta axis)>toleranceLdu*1.0<ldu>)

    let private obstacle body part (poses: (float * Box list) list) =
        let boxes = poses |> List.collect snd
        let bounds = boxes |> List.collect (fun b -> [Bounds3.low b.Bounds;Bounds3.high b.Bounds]) |> Bounds3.ofPoints
        {Part=part;Body=body;Poses=poses;Bounds=bounds}

    let private movePoint (initial: MotionPose) (current: MotionPose) (point: Point3<InstanceSpace>) =
        let inverseRotation : RigidTransform<InstanceSpace, BodySpace> =
            RigidTransform.create (Point3.create 0.0<ldu> 0.0<ldu> 0.0<ldu>) (Rotation.aroundZ -initial.Angle)
        let local = Point3.difference point (LDrawGeometry.point initial.Origin)
                    |> RigidTransform.transformDisplacement inverseRotation
        let localPoint = Point3.create (Displacement3.x local) (Displacement3.y local) (Displacement3.z local)
        let pose : RigidTransform<BodySpace, InstanceSpace> =
            RigidTransform.create (LDrawGeometry.point current.Origin) (Rotation.aroundZ current.Angle)
        RigidTransform.transformPoint pose localPoint

    let reserve (s: ScreenedMotion) (g: WalkerGenome) =
        let frames,failure = WalkerClearance.completeFrames s
        let first,last = frames.Head,List.last frames
        let repeats = s.Program.Bodies |> List.forall (fun body ->
            let a,b = first.Poses[body.Id],last.Poses[body.Id]
            Point3.distance (LDrawGeometry.point a.Origin : Point3<InstanceSpace>) (LDrawGeometry.point b.Origin)<1e-5<ldu>
            && abs(atan2 (sin(a.Angle-b.Angle)) (cos(a.Angle-b.Angle)))<1e-6)
        if failure.IsSome || not repeats then
            Error {Gate="motion-space";Outcome="reject";Code="incomplete-reserved-gait"
                   Diagnostics=[defaultArg failure "Body poses do not repeat within the 32-turn sampling bound."]}
        else
            let grounded = s.Program.Bodies |> List.filter _.Grounded |> List.map _.Id |> Set.ofList
            let moving = [
                for body in g.Bodies do
                    if not(grounded.Contains body.Body) then
                        for part in body.Parts do yield body.Body,part
                for pivot in g.Connections do
                    let hinges = s.Program.Hinges |> List.filter (fun h -> List.contains h.Id pivot.Hinges)
                    let owner =
                        if (Catalog.get pivot.Placement.Part).Connector=Some Axle then
                            hinges |> List.collect (fun h -> [h.A.Body;h.B.Body])
                            |> List.tryFind (grounded.Contains >> not)
                        else hinges |> List.tryHead |> Option.map (fun h -> h.B.Body)
                    match owner with
                    | Some body when not(grounded.Contains body) -> yield body,pivot.Placement
                    | _ -> ()
            ]
            let obstacles = moving |> List.map (fun (body,part) ->
                let initial = s.Frames.Head.Poses[body]
                let poses = frames |> List.map (fun frame ->
                    let pose = frame.Poses[body]
                    let rotate = Rotation.apply (Rotation.aroundZ (pose.Angle-initial.Angle))
                    let placed = {part with Position=movePoint initial pose (LDrawGeometry.point part.Position) |> LDrawGeometry.rawPoint
                                            Rotation={X=rotate part.Rotation.X;Y=rotate part.Rotation.Y;Z=rotate part.Rotation.Z}}
                    frame.InputAngle,stockBoxes placed)
                obstacle (BodyId.ofString body) part poses)
            let jointBodies =
                s.Program.Hinges |> List.collect (fun h ->
                    let ids = ("pivot-"+h.Id) :: (g.Connections |> List.filter (fun c -> List.contains h.Id c.Hinges) |> List.map _.Placement.Id)
                    ids |> List.map (fun id -> PartId.ofString id,[h.A.Body;h.B.Body] |> List.map BodyId.ofString |> Set.ofList))
                |> List.groupBy fst
                |> List.map (fun (id,members) -> id,members |> List.map snd |> Set.unionMany)
                |> Map.ofList
            Ok {JointBodies=jointBodies;Obstacles=obstacles;Samples=frames.Length;Turns=last.InputAngle/(2.0*Math.PI)
                Grounded=grounded |> Set.map BodyId.ofString;GroundPlan=None}

    let private placed (s: ScreenedMotion) (frame: MotionFrame) body (part: WalkerPlacement) =
        let initial,pose = s.Frames.Head.Poses[body],frame.Poses[body]
        let rotate = Rotation.apply (Rotation.aroundZ (pose.Angle-initial.Angle))
        {part with Position=movePoint initial pose (LDrawGeometry.point part.Position) |> LDrawGeometry.rawPoint
                   Rotation={X=rotate part.Rotation.X;Y=rotate part.Rotation.Y;Z=rotate part.Rotation.Z}}

    let private corners (shape: Box) = [
        for x in [-1.0;1.0] do
            for y in [-1.0;1.0] do
                for z in [-1.0;1.0] do
                    yield List.zip3 shape.Axes shape.Half [x;y;z]
                          |> List.fold (fun point (axis,half,sign) -> Point3.translate point (Direction3.scale (half*sign) axis)) shape.Center
    ]

    let groundPlan (requirements: MotionGroundClearance) (s: ScreenedMotion) (g: WalkerGenome) =
        let valid value = Double.IsFinite value && value>=0.0
        if not(List.forall valid [requirements.MinimumNonFootClearanceLdu;requirements.StanceToleranceLdu;
                                 requirements.MaximumRollRadians;requirements.MaximumPitchRadians])
           || requirements.MaximumRollRadians>=Math.PI/2.0 || requirements.MaximumPitchRadians>=Math.PI/2.0 then
            invalidArg "ground-clearance" "Finite nonnegative clearance and stance tolerance, and attitude bounds below 90 degrees, are required."
        let frames,failure = WalkerClearance.completeFrames s
        if failure.IsSome then invalidArg "ground-clearance" failure.Value
        let parts = g.Bodies |> List.collect (fun body -> body.Parts |> List.map (fun part -> PartId.ofString part.Id,(body.Body,part))) |> Map.ofList
        let physical: PartInstance list = parts |> Map.toList |> List.map (fun (_, (body,part)) ->
            {Id=part.Id;Part=part.Part;Color=part.Color;Position=part.Position;Rotation=part.Rotation;Body=Some body})
        let byId = physical |> List.map (fun part -> PartId.ofString part.Id,part) |> Map.ofList
        let stacks = g.Feet |> List.collect (fun foot ->
            let output = s.Program.Feet |> List.find (fun output -> output.Id=foot.Foot)
            WalkerFootChoice.contacts foot |> List.choose (fun contact ->
                let part = byId[PartId.ofString contact.Part]
                if part.Part<>"3710.dat" then None else
                if part.Body<>Some output.Port.Body || not(Double.IsFinite contact.Depth)
                   || abs(part.Position.Z*1.0<ldu> - contact.Depth*1.0<ldu>)>1e-6<ldu> || abs(abs part.Rotation.Z.Z-1.0)>1e-6 then
                    invalidArg "foot-stack" $"Contact {contact.Part} must be transverse and on its declared foot output and depth."
                WalkerFootStack.tryCreate physical part
                |> Option.orElseWith (fun () ->
                    invalidArg "foot-stack" $"Contact {contact.Part} requires one or two aligned plates mounted on a 3701 brick.")))
        let ground = s.Program.Bodies |> List.find _.Grounded |> _.Id
        let phases = frames |> List.map (fun frame ->
            let soles = g.Feet |> List.map (fun foot ->
                let points = WalkerFootChoice.contacts foot |> List.collect (fun contact ->
                    let body,part = parts[PartId.ofString contact.Part]
                    let position = placed s frame body part
                    let placement : RigidTransform<PartSpace, InstanceSpace> =
                        RigidTransform.create (LDrawGeometry.point position.Position) position.Rotation
                    match Catalog.soleUnderside part.Part with
                    | Some height ->
                        [for x in [-40.0<ldu>;40.0<ldu>] do
                            for z in [-10.0<ldu>;10.0<ldu>] ->
                                RigidTransform.transformPoint placement (Point3.create x (height*1.0<ldu>) z)]
                    | None ->
                        let output = s.Program.Feet |> List.find (fun f -> f.Id=foot.Foot)
                        let point = Motion.position s.Graph frame output.Port |> Result.defaultWith invalidOp |> LDrawGeometry.point
                        [Point3.create (Point3.x point) (Point3.y point+output.Radius*1.0<ldu>) (foot.Depth*1.0<ldu>)])
                foot.Foot,points)
            let groundY = soles |> List.collect snd |> List.map Point3.y |> List.max
            let bottom = soles |> List.collect snd |> List.filter (fun point -> Point3.y point>=groundY-1e-6<ldu>)
            let sumX,sumY,sumZ = bottom |> List.fold (fun (x,y,z) point -> x+Point3.x point,y+Point3.y point,z+Point3.z point)
                                                   (0.0<ldu>,0.0<ldu>,0.0<ldu>)
            let scale = 1.0/float bottom.Length
            let center : Point3<InstanceSpace> = Point3.create (scale*sumX) (scale*sumY) (scale*sumZ)
            let heights = soles |> List.map (fun (id,points) -> id,groundY-(points |> List.map Point3.y |> List.max))
            {InputAngleRadians=frame.InputAngle;GroundYLdu=float groundY;SupportCenter=LDrawGeometry.rawPoint center
             NominalBodyHeightLdu=float (groundY-frame.Poses[ground].Origin.Y*1.0<ldu>)
             StanceFeet=heights |> List.choose (fun (id,lift) -> if lift<=requirements.StanceToleranceLdu*1.0<ldu> then Some id else None)
             SwingClearanceLdu=heights |> List.map (fun (id,lift) -> id,float lift)})
        {MechanismId=s.MechanismId;Requirements=requirements;Phases=phases;FootStacks=stacks}

    let reserveWithGround requirements s g =
        reserve s g |> Result.map (fun space ->
            {space with GroundPlan=requirements |> Option.map (fun requirements -> groundPlan requirements s g)})

    let private groundViolations (plan: WalkerGroundPlan) =
        let r,p = plan.Requirements.MaximumRollRadians,plan.Requirements.MaximumPitchRadians
        let cr,cp,sr,sp = cos r,cos p,sin r,sin p
        let stackParts = plan.FootStacks |> List.collect _.PartIds |> List.map PartId.ofString |> Set.ofList
        fun (phase: MotionGroundPhase) (placedCorners: (PartId * Point3<InstanceSpace> list) list) ->
            seq {
                for part,points in placedCorners do
                    let height point =
                        let delta = Point3.difference point (LDrawGeometry.point phase.SupportCenter)
                        -Displacement3.y delta*cr*cp-abs (Displacement3.x delta)*sp-abs (Displacement3.z delta)*sr
                    let low = points.Tail |> List.fold (fun low point -> min low (height point)) (height points.Head)
                    let minimum = if stackParts.Contains part then 0.0<ldu> else plan.Requirements.MinimumNonFootClearanceLdu*1.0<ldu>
                    if low<minimum-1e-6<ldu> then
                        yield {Part=PartId.value part;Obstacle="planned-ground-clearance";Body="ground";InputAngleRadians=phase.InputAngleRadians}
            }

    let retainedGroundConflicts (space: Space) (nonFootParts: Set<string>) =
        let nonFootParts = nonFootParts |> Set.map PartId.ofString
        match space.GroundPlan with
        | None -> []
        | Some plan ->
            let samples = space.Obstacles |> List.filter (fun obstacle -> nonFootParts.Contains (PartId.ofString obstacle.Part.Id))
                          |> List.map (fun obstacle ->
                              if obstacle.Poses.Length<>plan.Phases.Length ||
                                 List.exists2 (fun (angle,_) (phase: MotionGroundPhase) -> angle<>phase.InputAngleRadians) obstacle.Poses plan.Phases then
                                  invalidArg "ground-plan" "Reserved parts must cover the exact prescribed ground phases."
                              PartId.ofString obstacle.Part.Id,obstacle.Poses |> List.map (fun (_,boxes) -> boxes |> List.collect corners) |> List.toArray)
            let check = groundViolations plan
            plan.Phases |> List.indexed |> List.collect (fun (index,phase) ->
                samples |> List.map (fun (part,points) -> part,points[index]) |> check phase |> Seq.toList)

    let auditGround (plan: WalkerGroundPlan) (s: ScreenedMotion) (g: WalkerGenome) =
        if plan.MechanismId<>s.MechanismId then invalidArg "ground-plan" "The ground plan belongs to a different mechanism."
        let frames,_ = WalkerClearance.completeFrames s
        if frames.Length<>plan.Phases.Length
           || List.exists2 (fun (frame: MotionFrame) (phase: MotionGroundPhase) ->
                frame.InputAngle<>phase.InputAngleRadians) frames plan.Phases then
            invalidArg "ground-plan" "The ground plan must cover the exact complete prescribed gait."
        if plan<>groundPlan plan.Requirements s g then
            invalidArg "ground-plan" "The ground plan must match the current physical soles and finite nominal stance geometry."
        let permitted = g.Feet |> List.collect WalkerFootChoice.contacts |> List.map (_.Part >> PartId.ofString) |> Set.ofList
        let checkGround = groundViolations plan
        List.zip frames plan.Phases |> List.collect (fun (frame,phase) ->
            let physical =
                (g.Bodies |> List.collect (fun body ->
                    body.Parts |> List.filter (fun part -> not(permitted.Contains (PartId.ofString part.Id)))
                    |> List.map (placed s frame body.Body)))
                @ g.Mounts
                @ (g.Connections |> List.map (fun pivot ->
                    let hinge = s.Program.Hinges |> List.find (fun h -> List.contains h.Id pivot.Hinges)
                    let owner = if (Catalog.get pivot.Placement.Part).Connector=Some Axle then hinge.B.Body else hinge.A.Body
                    placed s frame owner pivot.Placement))
            let vertices = physical |> List.map (fun part -> PartId.ofString part.Id,stockBoxes part |> List.collect corners)
            checkGround phase vertices |> Seq.toList)

    let private intendedJoint (space: Space) owner (part: WalkerPlacement) (obstacle: Obstacle) =
        let declared (connector: WalkerPlacement) (memberPart: WalkerPlacement) body =
            (Catalog.get connector.Part).Connector.IsSome
            && (space.JointBodies |> Map.tryFind (PartId.ofString connector.Id) |> Option.exists (Set.contains body))
            && WalkerStructural.engaged connector memberPart
        declared part obstacle.Part obstacle.Body || declared obstacle.Part part owner

    let private intersections space owner parts =
        let owner = BodyId.ofString owner
        seq {
            let boxed = parts |> List.map (fun part -> part,stockBoxes part)
            if space.Grounded.Contains owner then
                match space.GroundPlan with
                | Some plan ->
                    let vertices = boxed |> List.map (fun (part,boxes) -> PartId.ofString part.Id,boxes |> List.collect corners)
                    let checkGround = groundViolations plan
                    for phase in plan.Phases do yield! checkGround phase vertices
                | None -> ()
            for part,boxes in boxed do
                for obstacle in space.Obstacles do
                    if part.Id<>obstacle.Part.Id && owner<>obstacle.Body
                       && (boxes |> List.exists (fun b -> boundsOverlap b.Bounds obstacle.Bounds))
                       && not(intendedJoint space owner part obstacle) then
                        match obstacle.Poses |> List.tryFind (fun (_,placed) ->
                            boxes |> List.exists (fun a -> placed |> List.exists (overlaps a))) with
                        | Some(angle,_) -> yield {Part=part.Id;Obstacle=obstacle.Part.Id;Body=BodyId.value obstacle.Body;InputAngleRadians=angle}
                        | None -> ()
        }

    let conflicts space owner parts = intersections space owner parts |> Seq.toList
    let firstConflicts limit space owner parts = intersections space owner parts |> Seq.truncate limit |> Seq.toList
    let fits space owner parts = intersections space owner parts |> Seq.isEmpty

    let private fixedIntersections parts hardware =
        seq {
            for part in parts do
                let boxes = stockBoxes part
                for other in hardware do
                    let engagement =
                        ((Catalog.get part.Part).Connector.IsSome && WalkerStructural.engaged part other)
                        || ((Catalog.get other.Part).Connector.IsSome && WalkerStructural.engaged other part)
                    if part.Id<>other.Id && not engagement
                       && (stockBoxes other |> List.exists (fun b -> boxes |> List.exists (fun a -> overlaps a b))) then
                        yield {Part=part.Id;Obstacle=other.Id;Body="fixed-hardware";InputAngleRadians=0.0}
        }

    let fixedConflicts parts hardware = fixedIntersections parts hardware |> Seq.toList
    let fitsFixed parts hardware = fixedIntersections parts hardware |> Seq.isEmpty

    let addBearingAxis space body part =
        {space with Obstacles=space.Obstacles @ [obstacle (BodyId.ofString body) part [0.0,stockBoxes part]]}

    let bearingAxisSpace space body part =
        addBearingAxis {space with Obstacles=[];GroundPlan=None} body part

    let describe space = {|
        version=version;sampledPoses=space.Samples;motorTurnsCovered=space.Turns
        groundPlan=space.GroundPlan
        movingParts=space.Obstacles.Length;penetrationToleranceLdu=toleranceLdu;dynamicTrials=0
        authority="Conservative stock-envelope placement constraint, not exact mesh or continuous clearance certification."
        limitations=["Finite prescribed samples; exact complete-assembly phase screening remains mandatory."
                     "Declared connector/socket engagement is allowed; foreign links are not exempted."
                     "Ground clearance uses nominal stance-derived height and explicit conservative attitude bounds, not a predicted dynamic body pose."
                     "Swing clearance is sampled reach, not verified obstacle negotiation."
                     "No ground-support, settling, deformation or walking qualification."]
    |}
