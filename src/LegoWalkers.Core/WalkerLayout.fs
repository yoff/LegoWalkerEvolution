namespace LegoWalkers

open System

module WalkerLayout =
    let private near a b = abs (a-b) < 1e-6
    let private nearLength (a: float<ldu>) b = abs (a-b) < 1e-6<ldu>
    let private point raw : Point3<InstanceSpace> = LDrawGeometry.point raw
    let private placementPose (p: WalkerPlacement) : RigidTransform<PartSpace, InstanceSpace> =
        RigidTransform.create (point p.Position) p.Rotation
    let private rotatedOffset rotation (local: Point3<PartSpace>) : Displacement3<InstanceSpace> =
        let pose : RigidTransform<PartSpace, InstanceSpace> =
            RigidTransform.create (Point3.create 0.0<ldu> 0.0<ldu> 0.0<ldu>) rotation
        RigidTransform.transformDisplacement pose (Point3.difference local (Point3.create 0.0<ldu> 0.0<ldu> 0.0<ldu>))
    let private coordinates (p: Vec3) = [p.X;p.Y;p.Z]
    let private shifted (delta: Displacement3<InstanceSpace>) (p: WalkerPlacement) =
        { p with Position = Point3.translate (LDrawGeometry.point p.Position) delta |> LDrawGeometry.rawPoint }
    let private relocatePoint (before: WalkerPlacement) (after: WalkerPlacement) point =
        let oldPose : RigidTransform<PartSpace, InstanceSpace> =
            RigidTransform.create (LDrawGeometry.point before.Position) before.Rotation
        let newPose : RigidTransform<PartSpace, InstanceSpace> =
            RigidTransform.create (LDrawGeometry.point after.Position) after.Rotation
        LDrawGeometry.point point |> RigidTransform.inversePoint oldPose
        |> RigidTransform.transformPoint newPose |> LDrawGeometry.rawPoint
    let private chassis (s: ScreenedMotion) (g: WalkerGenome) =
        let id = s.Program.Bodies |> List.find _.Grounded |> _.Id
        g.Bodies |> List.find (fun b -> b.Body = id)

    let batteryEdits (s: ScreenedMotion) (g: WalkerGenome) = [
        let frame = chassis s g
        match frame.Parts |> List.tryFind (fun p -> p.Id = "payload-battery" && p.Part = "58119.dat") with
        | None -> ()
        | Some battery ->
            let batteryPoint = point battery.Position
            let supports = frame.Parts |> List.filter (fun p -> p.Id.StartsWith "battery-support-")
            let pins = g.Mounts |> List.filter (fun pin -> WalkerStructural.engaged pin battery)
            let top = int (Math.Round(-Point3.y batteryPoint/24.0<ldu>))
            let column plane = supports |> List.filter (fun p -> nearLength (point p.Position |> Point3.z) plane)
                               |> List.sortByDescending (fun p -> point p.Position |> Point3.y)
            let supported =
                pins.Length = 4 && top >= 3 && top <= 6 && nearLength (Point3.y batteryPoint) (-24.0<ldu>*float top)
                && battery.Rotation = Rotation.identity && supports.Length = 2*(top-1)
                && [0.0<ldu>;120.0<ldu>] |> List.forall (fun plane ->
                    let ps = column plane
                    ps.Length = top-1 && ps |> List.mapi (fun i p ->
                        p.Part = "3703.dat" && p.Rotation = Rotation.identity
                        && nearLength (point p.Position |> Point3.x) (Point3.x batteryPoint)
                        && nearLength (point p.Position |> Point3.y) (-10.0<ldu> - 24.0<ldu>*float(i+2))) |> List.forall id)
            if supported then
                let ids = supports |> List.map _.Id |> Set.ofList
                let pinIds = pins |> List.map _.Id |> Set.ofList
                let baseRails = frame.Parts |> List.filter (fun p -> p.Part = "3703.dat" && nearLength (point p.Position |> Point3.y) -34.0<ldu>)
                for dx,level in [-20.0<ldu>,top;20.0<ldu>,top;-40.0<ldu>,top;40.0<ldu>,top;0.0<ldu>,top-1;0.0<ldu>,top+1] do
                    let position = Point3.create (Point3.x batteryPoint+dx) (-24.0<ldu>*float level) (Point3.z batteryPoint)
                    let anchored = [0.0<ldu>;120.0<ldu>] |> List.forall (fun plane ->
                        baseRails |> List.exists (fun p ->
                            nearLength (point p.Position |> Point3.z) plane && abs (Point3.x position-(point p.Position |> Point3.x)) <= 140.0<ldu>))
                    if level >= 3 && level <= 6 && anchored then
                        let delta = Point3.difference position batteryPoint
                        let columns = [
                            for plane in [0.0<ldu>;120.0<ldu>] do
                                let prototype = (column plane).Head
                                for n in 2..level do
                                    yield { prototype with Id = $"battery-support-{plane}-{n}"
                                                           Position = Point3.create (Point3.x position) (-10.0<ldu> - 24.0<ldu>*float n) plane |> LDrawGeometry.rawPoint }
                        ]
                        let parts =
                            frame.Parts |> List.filter (fun p -> not (ids.Contains p.Id))
                            |> List.map (fun p -> if p.Id = battery.Id then { p with Position = LDrawGeometry.rawPoint position } else p)
                        let genome = {
                            g with
                                Bodies = g.Bodies |> List.map (fun b ->
                                    if b.Body = frame.Body then { b with Parts = parts @ columns } else b)
                                Mounts = g.Mounts |> List.map (fun p -> if pinIds.Contains p.Id then shifted delta p else p)
                        }
                        yield { Program = s.Program; Genome = genome; Operation = "battery-layout"
                                Changes = [("hardware/battery/position",coordinates battery.Position,coordinates (LDrawGeometry.rawPoint position))
                                           ("hardware/battery/support-bricks",[float supports.Length],[float columns.Length])] }
    
    ]

    let receiverEdits (s: ScreenedMotion) (g: WalkerGenome) = [
        let frame = chassis s g
        match frame.Parts |> List.tryFind (fun p -> p.Id = "payload-receiver" && p.Part = "58123.dat") with
        | None -> ()
        | Some receiver ->
            let pins = g.Mounts |> List.filter (fun pin -> WalkerStructural.engaged pin receiver)
            let ports : Point3<PartSpace> list = (Catalog.get receiver.Part).Ports |> List.map (_.Position >> LDrawGeometry.point)
            let supported =
                pins.Length = 2 && pins |> List.forall (fun pin -> pin.Part = "6558.dat")
                && receiver.Rotation.Y = Vec3.create 0 1 0
                && near (abs receiver.Rotation.Z.Z) 1.0
                && ports |> List.forall (fun port ->
                    let position = RigidTransform.transformPoint (placementPose receiver) port
                    pins |> List.exists (fun pin -> Point3.distance position (point pin.Position) < 1e-6<ldu>))
            if supported then
                let anchored = frame.Parts |> List.filter (fun p -> p.Id <> receiver.Id)
                let holes =
                    anchored |> List.collect (fun part ->
                        (Catalog.get part.Part).Ports |> List.choose (fun port ->
                            let position = RigidTransform.transformPoint (placementPose part) (LDrawGeometry.point port.Position)
                            let axis = Rotation.apply part.Rotation port.Axis
                            if port.Kind = RoundHole && near (abs axis.Z) 1.0
                               && nearLength (Point3.y position) (Point3.y (point receiver.Position)+10.0<ldu>) then
                                Some position
                            else None)) |> List.distinct
                let pinIds = pins |> List.map _.Id |> Set.ofList
                let occupied = (g.Mounts |> List.filter (fun pin -> not (pinIds.Contains pin.Id)))
                               @ (g.Connections |> List.map _.Placement)
                if not holes.IsEmpty then
                    for rotation in [receiver.Rotation
                                     { receiver.Rotation with X = Vec3.scale -1.0 receiver.Rotation.X
                                                              Z = Vec3.scale -1.0 receiver.Rotation.Z }] do
                        let plane = (if rotation.Z.Z < 0.0 then holes |> List.minBy Point3.z else holes |> List.maxBy Point3.z) |> Point3.z
                        let facing : Displacement3<InstanceSpace> = LDrawGeometry.direction rotation.Z |> Direction3.scale 20.0<ldu>
                        let positions =
                            holes |> List.filter (fun position -> nearLength (Point3.z position) plane)
                            |> List.map (fun position ->
                                Point3.subtractDisplacement (Point3.translate position facing) (rotatedOffset rotation ports.Head))
                            |> List.distinct
                            |> List.filter (fun position -> Point3.distance position (point receiver.Position) > 1e-6<ldu> || rotation <> receiver.Rotation)
                            |> List.sortBy (fun position -> abs (Point3.x position-Point3.x (point receiver.Position)),Point3.x position,Point3.z position)
                        let edits = positions |> List.choose (fun position ->
                            let rawPosition = LDrawGeometry.rawPoint position
                            let rotate vector =
                                Vec3.create (Vec3.dot vector receiver.Rotation.X) (Vec3.dot vector receiver.Rotation.Y) (Vec3.dot vector receiver.Rotation.Z)
                                |> Rotation.apply rotation
                            let transform (pin: WalkerPlacement) =
                                { pin with Position = relocatePoint receiver {receiver with Position=rawPosition;Rotation=rotation} pin.Position
                                           Rotation = { X = rotate pin.Rotation.X; Y = rotate pin.Rotation.Y; Z = rotate pin.Rotation.Z } }
                            let moved = pins |> List.map transform
                            let supported =
                                ports |> List.forall (fun port ->
                                    let anchor = Point3.subtractDisplacement (Point3.translate position (rotatedOffset rotation port)) facing
                                    holes |> List.exists (fun position -> Point3.distance anchor position < 1e-6<ldu>))
                            let clear = moved |> List.forall (fun pin ->
                                occupied |> List.forall (fun other ->
                                    not (Catalog.shaftsOverlap pin.Part pin.Position pin.Rotation other.Part other.Position other.Rotation)))
                            if not supported || not clear then None
                            else
                                let parts = frame.Parts |> List.map (fun part ->
                                    if part.Id = receiver.Id then { part with Position = rawPosition; Rotation = rotation } else part)
                                let genome = {
                                    g with
                                        Bodies = g.Bodies |> List.map (fun body ->
                                            if body.Body = frame.Body then { body with Parts = parts } else body)
                                        Mounts = g.Mounts |> List.map (fun pin -> if pinIds.Contains pin.Id then transform pin else pin)
                                }
                                Some { Program = s.Program; Genome = genome; Operation = "receiver-layout"
                                       Changes = [("hardware/receiver/position",coordinates receiver.Position,coordinates rawPosition)
                                                  ("hardware/receiver/facing",coordinates receiver.Rotation.Z,coordinates rotation.Z)
                                                  ("hardware/receiver/mounts",pins |> List.collect (fun p -> coordinates p.Position),
                                                                              moved |> List.collect (fun p -> coordinates p.Position))] })
                        yield! edits |> List.truncate 12
    ]

    let internal reroot (program: MotionProgram) root =
        let rec visit visited todo edges =
            match todo with
            | [] -> if List.length edges = program.Transmissions.Length then Some edges else None
            | current::rest ->
                let next =
                    program.Transmissions |> List.choose (fun t ->
                        if t.Input = current && not (Set.contains t.Output visited) then Some t
                        elif t.Output = current && not (Set.contains t.Input visited) then
                            Some { Input = t.Output; Output = t.Input; Ratio = 1.0/t.Ratio; Phase = -t.Phase/t.Ratio }
                        else None)
                let reached = next |> List.fold (fun ids t -> Set.add t.Output ids) visited
                visit reached (rest @ (next |> List.map _.Output)) (edges @ next)
        visit (Set.singleton root) [root] []

    let motorEdits (s: ScreenedMotion) (g: WalkerGenome) = [
        let frame = chassis s g
        match frame.Parts |> List.tryFind (fun p -> p.Id = g.MotorPart && p.Part = "58121.dat") with
        | None -> ()
        | Some motor ->
            let pins = g.Mounts |> List.filter (fun pin -> WalkerStructural.engaged pin motor)
            let supports = frame.Parts |> List.filter (fun p ->
                p.Part = "32523.dat" && pins |> List.forall (fun pin -> WalkerStructural.engaged pin p))
            if pins.Length = 2 && supports.Length = 1 then
                let movingIds = (motor::supports) |> List.map _.Id |> Set.ofList |> Set.add "motor-bracket"
                let bracketPins = g.Mounts |> List.filter (fun pin ->
                    WalkerStructural.engaged pin supports.Head || pin.Id.StartsWith "motor-brace-")
                let pinIds = bracketPins |> List.map _.Id |> Set.ofList
                let anchoredParts = frame.Parts |> List.filter (fun p -> not (movingIds.Contains p.Id))
                let rec rate seen id =
                    if Set.contains id seen then None
                    elif id = s.Program.Motor.Body then Some 1.0
                    else
                        s.Program.Transmissions |> List.tryFind (fun t -> t.Output = id)
                        |> Option.bind (fun t -> rate (Set.add id seen) t.Input |> Option.map ((*) t.Ratio))
                let driven = s.Program.Motor.Body::(s.Program.Transmissions |> List.collect (fun t -> [t.Input;t.Output])) |> List.distinct
                let footCenter =
                    s.Program.Feet |> List.map (fun f ->
                        Motion.position s.Graph s.Frames.Head f.Port |> Result.defaultWith invalidOp)
                    |> List.averageBy (point >> Point3.x)
                let candidates = driven |> List.sortBy (fun id -> abs (Point3.x (point s.Frames.Head.Poses[id].Origin)-footCenter),id)
                for id in candidates do
                    let body = g.Bodies |> List.find (fun b -> b.Body = id)
                    let free = body.Parts |> List.forall (fun p ->
                        (Catalog.gearTeeth p.Part).IsSome || List.contains p.Part ["3713.dat";"4265c.dat"])
                    let bearings = g.Connections |> List.filter (fun c ->
                        (Catalog.get c.Placement.Part).Connector = Some Axle
                        && c.Hinges |> List.exists (fun name ->
                            let h = s.Program.Hinges |> List.find (fun h -> h.Id = name)
                            Set.ofList [h.A.Body;h.B.Body] = Set.ofList [frame.Body;id]))
                    match rate Set.empty id, bearings, reroot s.Program id with
                    | Some speed,[bearing],Some transmissions when near speed 1.0 && free ->
                        for face in [1.0;-1.0] do
                            let pose = s.Frames.Head.Poses[id]
                            let origin = point pose.Origin
                            let position = Point3.create (Point3.x origin) (Point3.y origin) (if face > 0.0 then 150.0<ldu> else -30.0<ldu>)
                            let rawPosition = LDrawGeometry.rawPoint position
                            let rotation = { X = Vec3.create face 0 0; Y = Vec3.create 0 1 0; Z = Vec3.create 0 0 face }
                            let rotate vector =
                                Vec3.create (Vec3.dot vector motor.Rotation.X) (Vec3.dot vector motor.Rotation.Y) (Vec3.dot vector motor.Rotation.Z)
                                |> Rotation.apply rotation
                            let transform (p: WalkerPlacement) =
                                { p with Position = relocatePoint motor {motor with Position=rawPosition;Rotation=rotation} p.Position
                                         Rotation = { X = rotate p.Rotation.X; Y = rotate p.Rotation.Y; Z = rotate p.Rotation.Z } }
                            let movedPins = pins |> List.map (fun p ->
                                let moved = transform p
                                { moved with Position = { moved.Position with Z = float (Point3.z position-20.0<ldu>*face) } })
                            let connections = g.Connections |> List.map (fun c ->
                                if c.Group = bearing.Group then
                                    { c with Placement = { c.Placement with Part = "3708.dat"; Position = { c.Placement.Position with Z = 60.0 } } }
                                else c)
                            let occupied =
                                (g.Mounts |> List.filter (fun p -> not (pinIds.Contains p.Id)))
                                @ (connections |> List.map _.Placement) @ movedPins
                            let braces = [
                                for sign,label in [-1.0,"left";1.0,"right"] do
                                    let available =
                                        [80.0<ldu>;60.0<ldu>;100.0<ldu>;40.0<ldu>] |> List.tryPick (fun distance ->
                                            let pin = {
                                                pins.Head with
                                                    Id = $"motor-brace-{label}"; Part = "4459.dat"
                                                    Position = Point3.translate position
                                                                   (rotatedOffset rotation (Point3.create (sign*distance) 0.0<ldu> -40.0<ldu>))
                                                               |> LDrawGeometry.rawPoint
                                                    Rotation = { X = rotation.Z; Y = rotation.Y; Z = Vec3.create -face 0 0 }
                                            }
                                            if anchoredParts |> List.exists (WalkerStructural.engaged pin)
                                               && occupied |> List.forall (fun existing ->
                                                   not (Catalog.shaftsOverlap pin.Part pin.Position pin.Rotation
                                                                                  existing.Part existing.Position existing.Rotation)) then Some pin
                                            else None)
                                    match available with Some pin -> yield pin | None -> ()
                            ]
                            let anchored = braces |> List.forall (fun pin -> anchoredParts |> List.exists (WalkerStructural.engaged pin))
                            if braces.Length = 2 && anchored && (Point3.distance position (point motor.Position) > 1e-6<ldu> || rotation <> motor.Rotation) then
                                let bracket = { transform supports.Head with
                                                    Id = "motor-bracket"; Part = "32525.dat"
                                                    Position = Point3.translate position
                                                                   (rotatedOffset rotation (Point3.create 0.0<ldu> 0.0<ldu> -50.0<ldu>))
                                                               |> LDrawGeometry.rawPoint }
                                let parts = (frame.Parts |> List.filter (fun p -> p.Id <> bracket.Id)
                                             |> List.map (fun p -> if movingIds.Contains p.Id then transform p else p)) @ [bracket]
                                let program = { s.Program with Motor = { Body = id; Phase = pose.Angle }; Transmissions = transmissions }
                                let genome = {
                                    g with
                                        Bodies = g.Bodies |> List.map (fun b ->
                                            if b.Body = frame.Body then { b with Parts = parts }
                                            else
                                                let nearSide = if face > 0.0 then 100.0<ldu> else 20.0<ldu>
                                                let moved = b.Parts |> List.map (fun p ->
                                                    if p.Part = "3713.dat" && nearLength (point p.Position |> Point3.z) nearSide
                                                       && nearLength (point p.Position |> Point3.y) (Point3.y position)
                                                       && abs (Point3.x (point p.Position)-Point3.x position) <= 100.0<ldu> then
                                                        { p with Position = { p.Position with Z = float (nearSide-20.0<ldu>*face) } }
                                                    else p)
                                                { b with Parts = moved })
                                        Mounts = (g.Mounts |> List.filter (fun p -> not (pinIds.Contains p.Id)))
                                                 @ movedPins @ braces
                                        Connections = connections
                                }
                                yield { Program = program; Genome = genome; Operation = "motor-layout"
                                        Changes = [($"hardware/motor/shaft:{s.Program.Motor.Body}->{id}",[],[1.0])
                                                   ("hardware/motor/position",coordinates motor.Position,coordinates rawPosition)] }
                    | _ -> ()
    ]

    let edits s g = batteryEdits s g @ receiverEdits s g @ motorEdits s g
