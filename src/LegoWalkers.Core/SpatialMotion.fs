namespace LegoWalkers.Spatial

open System
open LegoWalkers

type SpatialPose = { Origin: Vec3; Rotation: Rotation }
type SpatialBody = { Instance: string; Body: string }
type SpatialTemplate = { Id: string; Program: MotionProgram }
type SpatialBevelInput = { Source: SpatialBody; Ratio: float; Phase: float }
type SpatialInstance = {
    Id: string
    Template: string
    Carrier: SpatialBody
    Mount: SpatialPose
    Input: SpatialBevelInput
}
type SpatialFoot = { Id: string; Instance: string; Foot: string }
type SpatialProgram = {
    Root: MotionProgram
    Placement: SpatialPose
    Templates: SpatialTemplate list
    Instances: SpatialInstance list
    Feet: SpatialFoot list
}
type SpatialFrame = {
    InputAngle: float
    LocalFrames: Map<string, MotionFrame>
    Poses: Map<SpatialBody, SpatialPose>
    Feet: Map<string, Vec3>
    MaxResidual: float
}

type SpatialInstanceId = private SpatialInstanceId of string
type SpatialBodyId = private SpatialBodyId of string
type SpatialTemplateId = private SpatialTemplateId of string
type SpatialFootId = private SpatialFootId of string

module SpatialInstanceId =
    let ofString value = SpatialInstanceId value
    let value (SpatialInstanceId value) = value
module SpatialBodyId =
    let ofString value = SpatialBodyId value
    let value (SpatialBodyId value) = value
module SpatialTemplateId =
    let ofString value = SpatialTemplateId value
    let value (SpatialTemplateId value) = value
module SpatialFootId =
    let ofString value = SpatialFootId value
    let value (SpatialFootId value) = value

type private BodyKey = { Instance: SpatialInstanceId; Body: SpatialBodyId }
type private CompiledSpatialInstance = {
    Id: SpatialInstanceId
    Carrier: BodyKey
    Mount: OwnedTransform<InstanceSpace, BodySpace>
    Source: SpatialBodyId
    Ratio: float
    Phase: float
}
type private CompiledSpatialFoot = {
    Id: SpatialFootId
    Owner: BodyKey
    Position: OwnedPoint3<BodySpace>
}
type CompiledSpatialMotion = private {
    Placement: OwnedTransform<InstanceSpace, WorldSpace>
    InstanceFrames: Map<SpatialInstanceId, RuntimeFrame<InstanceSpace>>
    BodyFrames: Map<BodyKey, RuntimeFrame<BodySpace>>
    WorldFrame: RuntimeFrame<WorldSpace>
    Graphs: Map<SpatialInstanceId, CompiledMotion>
    Programs: Map<SpatialInstanceId, MotionProgram>
    Ordered: CompiledSpatialInstance list
    Feet: CompiledSpatialFoot list
}

/// Kinematic composition only. A bevel input is an obligation for the physical
/// builder, not evidence that a gear mesh or a second motor exists.
module SpatialMotion =
    let private frameOwners = System.Runtime.CompilerServices.ConditionalWeakTable<SpatialFrame, RuntimeFrame<WorldSpace>>()
    let root = "root"
    let identity : SpatialPose = { Origin = Vec3.zero; Rotation = Rotation.identity }
    let body instance id : SpatialBody = { Instance = instance; Body = id }

    let private poseFromDto (pose: SpatialPose) : RigidTransform<'From, 'To> =
        RigidTransform.create (LDrawGeometry.point pose.Origin) pose.Rotation

    let private poseToDto (pose: RigidTransform<'From, 'To>) : SpatialPose =
        { Origin = RigidTransform.origin pose |> LDrawGeometry.rawPoint
          Rotation = RigidTransform.rotation pose }

    /// Raw DTO compatibility adapter. The compiled solver uses frame-checked transforms.
    let compose (outer: SpatialPose) (inner: SpatialPose) : SpatialPose =
        RigidTransform.compose
            (poseFromDto outer : RigidTransform<InstanceSpace, WorldSpace>)
            (poseFromDto inner : RigidTransform<BodySpace, InstanceSpace>)
        |> poseToDto

    let transform (pose: SpatialPose) point =
        RigidTransform.transformPoint
            (poseFromDto pose : RigidTransform<BodySpace, WorldSpace>)
            (LDrawGeometry.point point)
        |> LDrawGeometry.rawPoint

    let private validPose (pose: SpatialPose) =
        Vec3.finite pose.Origin && Rotation.valid pose.Rotation

    let private localPose (pose: MotionPose) : RigidTransform<BodySpace, InstanceSpace> =
        RigidTransform.create (LDrawGeometry.point pose.Origin) (Rotation.aroundZ pose.Angle)

    let private bodyKey instance body : BodyKey =
        { Instance = SpatialInstanceId.ofString instance; Body = SpatialBodyId.ofString body }

    let private bodyKeyFromDto (reference: SpatialBody) =
        bodyKey reference.Instance reference.Body

    let private motionBody (frame: MotionFrame) (id: SpatialBodyId) =
        frame.Poses[SpatialBodyId.value id]

    let private groundedPivot (program: MotionProgram) id =
        let sites = program.Bodies |> List.map (fun b -> b.Id, b) |> Map.ofList
        program.Hinges |> List.tryPick (fun h ->
            let moving, other =
                if h.A.Body = id then h.A, h.B else h.B, h.A
            if moving.Body <> id || not sites[other.Body].Grounded then None
            else
                let local = sites[id].Sites |> List.find (fun s -> s.Id = moving.Site)
                if Vec3.length local.Position > 1e-8 then None
                else
                    let anchor = sites[other.Body].Sites |> List.find (fun s -> s.Id = other.Site)
                    Some (Motion.transform sites[other.Body].Initial anchor.Position))

    let compile (program: SpatialProgram) =
        let errors = ResizeArray<string>()
        let unique values = List.length values = (Set.ofList values).Count
        let validId = String.IsNullOrWhiteSpace >> not
        let templateIds = program.Templates |> List.map _.Id
        let instanceIds = program.Instances |> List.map _.Id
        if not (unique templateIds) || List.exists (fun id -> id = root || not (validId id)) templateIds then
            errors.Add "Spatial template IDs must be unique, nonempty, and different from root."
        if not (unique instanceIds) || List.exists (fun id -> id = root || not (validId id)) instanceIds then
            errors.Add "Spatial instance IDs must be unique, nonempty, and different from root."
        if not (validPose program.Placement) then errors.Add "Invalid root placement."
        let templates = program.Templates |> List.map (fun t -> t.Id, t.Program) |> Map.ofList
        let graphs = ResizeArray<string * CompiledMotion>()
        for id, p in (root, program.Root) :: (program.Templates |> List.map (fun t -> t.Id, t.Program)) do
            match Motion.compile p with
            | Error diagnostics ->
                let message = String.concat "; " diagnostics
                errors.Add $"{id}: {message}"
            | Ok graph -> graphs.Add (id, graph)
        for template in program.Templates do
            match template.Program.Bodies |> List.filter _.Grounded with
            | [ground] when Vec3.length ground.Initial.Origin < 1e-8 && abs ground.Initial.Angle < 1e-8 -> ()
            | _ -> errors.Add $"{template.Id}: a child requires one ground body at the local identity pose."
        let programs =
            (root, program.Root) :: (
                program.Instances |> List.choose (fun i ->
                    Map.tryFind i.Template templates |> Option.map (fun p -> i.Id, p)))
            |> Map.ofList
        for instance in program.Instances do
            if not (templates.ContainsKey instance.Template) then
                errors.Add $"{instance.Id}: unknown template {instance.Template}."
            if not (validPose instance.Mount)
               || abs instance.Mount.Origin.X > 1e-8 || abs instance.Mount.Origin.Y > 1e-8
               || abs instance.Mount.Rotation.Z.Z > 1e-8 then
                errors.Add $"{instance.Id}: a coaxial bevel mount needs a proper perpendicular plane on the carrier axis."
            if not (Double.IsFinite instance.Input.Ratio) || instance.Input.Ratio >= 0.0
               || not (Double.IsFinite instance.Input.Phase) then
                errors.Add $"{instance.Id}: external bevel input requires a finite negative ratio and finite phase."
            if instance.Input.Source.Instance <> instance.Carrier.Instance
               || instance.Input.Source.Body = instance.Carrier.Body then
                errors.Add $"{instance.Id}: input shaft and carrier must be distinct bodies in the same parent instance."
            for reference in [instance.Carrier; instance.Input.Source] do
                match Map.tryFind reference.Instance programs with
                | Some p when p.Bodies |> List.exists (fun b -> b.Id = reference.Body && not b.Grounded) -> ()
                | _ -> errors.Add $"{instance.Id}: missing moving parent body {reference.Instance}/{reference.Body}."
        if program.Feet.IsEmpty || program.Feet.Length > Motion.maximumFeet
           || not (unique (program.Feet |> List.map _.Id))
           || program.Feet |> List.exists (fun f -> not (validId f.Id))
           || not (unique (program.Feet |> List.map (fun f -> f.Instance, f.Foot))) then
            errors.Add $"Spatial programs require one to {Motion.maximumFeet} unique foot outputs."
        for foot in program.Feet do
            match Map.tryFind foot.Instance programs with
            | Some p when p.Feet |> List.exists (fun f -> f.Id = foot.Foot) -> ()
            | _ -> errors.Add $"Unknown spatial foot {foot.Instance}/{foot.Foot}."
        if errors.Count > 0 then Error (List.ofSeq errors)
        else
            for template in program.Templates do
                if groundedPivot template.Program template.Program.Motor.Body <> Some Vec3.zero then
                    errors.Add $"{template.Id}: the local input must rotate at the child frame origin."
            for instance in program.Instances do
                let parent = programs[instance.Carrier.Instance]
                match groundedPivot parent instance.Carrier.Body, groundedPivot parent instance.Input.Source.Body with
                | Some a, Some b when Vec3.distance a b < 1e-8 -> ()
                | _ -> errors.Add $"{instance.Id}: input shaft and carrier need coaxial ground bearings at their body origins."
            let ordered = ResizeArray<SpatialInstance>()
            let mutable reached = Set.singleton root
            let mutable pending = program.Instances
            let mutable progress = true
            while not pending.IsEmpty && progress do
                let ready, rest = pending |> List.partition (fun i -> reached.Contains i.Carrier.Instance)
                for instance in ready do
                    ordered.Add instance
                    reached <- reached.Add instance.Id
                progress <- not ready.IsEmpty
                pending <- rest
            if not pending.IsEmpty then errors.Add "Spatial carrier dependencies must form a rooted acyclic hierarchy."
            if errors.Count > 0 then Error (List.ofSeq errors)
            else
                let byTemplate =
                    graphs |> Seq.map (fun (id, graph) -> SpatialTemplateId.ofString id, graph) |> Map.ofSeq
                let compiledGraphs =
                    programs |> Map.toList |> List.map (fun (id, _) ->
                        SpatialInstanceId.ofString id,
                         if id = root then byTemplate[SpatialTemplateId.ofString root]
                         else
                             let instance = program.Instances |> List.find (fun i -> i.Id = id)
                             byTemplate[SpatialTemplateId.ofString instance.Template])
                    |> Map.ofList
                let instanceFrames =
                    programs |> Map.toList |> List.map (fun (id, _) ->
                        SpatialInstanceId.ofString id, RuntimeFrame.create<InstanceSpace> ()) |> Map.ofList
                let bodyFrames =
                    programs |> Map.toList |> List.collect (fun (id, p) ->
                        p.Bodies |> List.map (fun b -> bodyKey id b.Id, RuntimeFrame.create<BodySpace> ())) |> Map.ofList
                let worldFrame = RuntimeFrame.create<WorldSpace> ()
                Ok {
                    Placement = poseFromDto program.Placement
                                |> OwnedTransform.declare instanceFrames[SpatialInstanceId.ofString root] worldFrame
                    InstanceFrames = instanceFrames
                    BodyFrames = bodyFrames
                    WorldFrame = worldFrame
                    Programs = programs |> Map.toList |> List.map (fun (id, p) -> SpatialInstanceId.ofString id, p) |> Map.ofList
                    Graphs = compiledGraphs
                    Ordered = ordered |> Seq.map (fun i -> {
                        Id = SpatialInstanceId.ofString i.Id
                        Carrier = bodyKeyFromDto i.Carrier
                        Mount = poseFromDto i.Mount
                                |> OwnedTransform.declare instanceFrames[SpatialInstanceId.ofString i.Id] bodyFrames[bodyKeyFromDto i.Carrier]
                        Source = SpatialBodyId.ofString i.Input.Source.Body
                        Ratio = i.Input.Ratio; Phase = i.Input.Phase
                    }) |> Seq.toList
                    Feet = program.Feet |> List.map (fun foot ->
                        let p = programs[foot.Instance]
                        let output = p.Feet |> List.find (fun f -> f.Id = foot.Foot)
                        let owner = p.Bodies |> List.find (fun b -> b.Id = output.Port.Body)
                        let site = owner.Sites |> List.find (fun s -> s.Id = output.Port.Site)
                        { Id = SpatialFootId.ofString foot.Id
                          Owner = bodyKey foot.Instance owner.Id
                          Position = LDrawGeometry.point site.Position
                                     |> OwnedPoint3.declare bodyFrames[bodyKey foot.Instance owner.Id] })
                }

    let solve graph angle (previous: SpatialFrame option) =
        let expected = graph.Programs |> Map.keys |> Set.ofSeq
        if previous |> Option.exists (fun frame ->
            match frameOwners.TryGetValue frame with
            | true, owner -> owner <> graph.WorldFrame
            | _ -> true) then
            Error "Previous spatial frame was not produced by this compiled hierarchy; explicitly revalidate imported state first."
        elif previous |> Option.exists (fun f -> f.LocalFrames.Keys |> Seq.map SpatialInstanceId.ofString |> Set.ofSeq <> expected) then
            Error "Previous spatial frame does not match this hierarchy."
        else
            let mutable locals : Map<SpatialInstanceId, MotionFrame> = Map.empty
            let mutable poses : Map<BodyKey, OwnedTransform<BodySpace, WorldSpace>> = Map.empty
            let mutable failure = None
            let add id placement input =
                let before = previous |> Option.map (fun f -> f.LocalFrames[SpatialInstanceId.value id])
                match Motion.solve graph.Graphs[id] input before with
                | Error error -> failure <- Some $"{SpatialInstanceId.value id}: {error}"
                | Ok frame ->
                    locals <- locals.Add(id, frame)
                    for KeyValue(name, pose) in frame.Poses do
                        let key = { Instance = id; Body = SpatialBodyId.ofString name }
                        let local = localPose pose |> OwnedTransform.declare graph.BodyFrames[key] graph.InstanceFrames[id]
                        poses <- poses.Add(key, OwnedTransform.compose placement local)
            add (SpatialInstanceId.ofString root) graph.Placement angle
            for instance in graph.Ordered do
                if failure.IsNone then
                    let parent = locals[instance.Carrier.Instance]
                    let shaft = (motionBody parent instance.Source).Angle
                    let carrier = (motionBody parent instance.Carrier.Body).Angle
                    let input =
                        instance.Ratio*(shaft-carrier) + instance.Phase
                        - graph.Programs[instance.Id].Motor.Phase
                    add instance.Id (OwnedTransform.compose poses[instance.Carrier] instance.Mount) input
            match failure with
            | Some error -> Error error
            | None ->
                let feet =
                    graph.Feet |> List.map (fun foot ->
                        SpatialFootId.value foot.Id,
                        OwnedTransform.transformPoint poses[foot.Owner] foot.Position |> OwnedPoint3.value |> LDrawGeometry.rawPoint)
                    |> Map.ofList
                let rawLocals = locals |> Map.toList |> List.map (fun (id, frame) -> SpatialInstanceId.value id, frame) |> Map.ofList
                let rawPoses =
                    poses |> Map.toList |> List.map (fun (key, pose) ->
                        body (SpatialInstanceId.value key.Instance) (SpatialBodyId.value key.Body), poseToDto (OwnedTransform.value pose))
                    |> Map.ofList
                let frame = { InputAngle = angle; LocalFrames = rawLocals; Poses = rawPoses; Feet = feet
                              MaxResidual = locals.Values |> Seq.map _.MaxResidual |> Seq.max }
                frameOwners.Add(frame,graph.WorldFrame)
                Ok frame

    /// Imported DTOs must satisfy every local mechanism and the complete hierarchy projection.
    let revalidatePrevious graph (frame: SpatialFrame) =
        let expected = graph.Graphs |> Map.keys |> Set.ofSeq
        if not (Double.IsFinite frame.InputAngle)
           || (frame.LocalFrames.Keys |> Seq.map SpatialInstanceId.ofString |> Set.ofSeq) <> expected then
            Error "Imported previous spatial frame does not match this hierarchy."
        else
            let mutable locals = Map.empty
            let mutable failure = None
            for KeyValue(id,local) in frame.LocalFrames do
                match Motion.revalidatePrevious graph.Graphs[SpatialInstanceId.ofString id] local with
                | Ok admitted -> locals <- locals.Add(id,admitted)
                | Error error -> failure <- Some $"{id}: {error}"
            match failure with
            | Some error -> Error error
            | None ->
                let candidate = {frame with LocalFrames=locals}
                frameOwners.Add(candidate,graph.WorldFrame)
                solve graph frame.InputAngle (Some candidate)
                |> Result.bind (fun rebuilt ->
                    if rebuilt.Poses <> frame.Poses || rebuilt.Feet <> frame.Feet
                       || (rebuilt.LocalFrames |> Map.exists (fun id local ->
                           local.InputAngle <> locals[id].InputAngle || local.Poses <> locals[id].Poses)) then
                        Error "Imported previous spatial frame does not satisfy this hierarchy."
                    else Ok rebuilt)

    let sample graph angles =
        let frames = ResizeArray<SpatialFrame>()
        let mutable previous = None
        let mutable failure = None
        for angle in angles do
            if failure.IsNone then
                match solve graph angle previous with
                | Error error -> failure <- Some error
                | Ok frame -> frames.Add frame; previous <- Some frame
        match failure with
        | Some error -> Error error
        | None -> Ok (List.ofSeq frames)
