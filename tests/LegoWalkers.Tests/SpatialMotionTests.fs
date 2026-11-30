module LegoWalkers.SpatialMotionTests

open System
open System.Diagnostics
open System.IO
open System.Text.Json
open System.Text.Json.Serialization
open LegoWalkers
open LegoWalkers.Spatial
open Xunit

let private crank length : MotionProgram = {
    Bodies = [
        Motion.ground "ground" [Motion.site "bearing" 0 0]
        Motion.rigid "crank" 0 0 0 [Motion.site "root" 0 0; Motion.site "toe" length 0]
    ]
    Hinges = [Motion.couple "bearing" (Motion.port "ground" "bearing") (Motion.port "crank" "root")]
    Motor = { Body = "crank"; Phase = 0.0 }
    Transmissions = []
    Feet = [Motion.foot "toe" "crank" "toe" 4]
}

let private example () : SpatialProgram =
    let planar = MotionExamples.fourBar Genome.defaults 0.5 |> Result.defaultWith failwith
    let hip = planar.Bodies |> List.find (fun b -> b.Id = "rocker") |> _.Initial.Origin
    let root = {
        planar with
            Bodies = planar.Bodies @ [Motion.rigid "hip-shaft" hip.X hip.Y 0.5 [Motion.site "root" 0 0]]
            Hinges = planar.Hinges @ [
                Motion.couple "hip-bearing" (Motion.port "ground" "rocker") (Motion.port "hip-shaft" "root")]
            Transmissions = [Motion.transmit "crank" "hip-shaft" 1 0]
    }
    let instances = [
        for n in 0..3 ->
            let sign = if n%2 = 0 then 1.0 else -1.0
            { Id = $"leg-{n}"; Template = "legs"
              Carrier = SpatialMotion.body "root" "rocker"
              Mount = {
                  Origin = Vec3.create 0 0 (float (n+1)*20.0)
                  Rotation = { X = Vec3.create 1 0 0; Y = Vec3.create 0 0 sign; Z = Vec3.create 0 -sign 0 }
              }
              Input = { Source = SpatialMotion.body "root" "hip-shaft"; Ratio = -1; Phase = float (n/2)*Math.PI } }
    ]
    { Root = root; Placement = SpatialMotion.identity
      Templates = [{ Id = "legs"; Program = crank 40 }]
      Instances = instances
      Feet = instances |> List.map (fun i -> { Id = i.Id; Instance = i.Id; Foot = "toe" }) }

let private compiled p = SpatialMotion.compile p |> Result.defaultWith (String.concat "; " >> failwith)
let private cycle p =
    SpatialMotion.sample (compiled p) [for n in 0..180 -> 0.5 + float n*Math.PI/90.0]
    |> Result.defaultWith failwith

[<Fact>]
let ``shared lift template follows oscillating yaw with carrier relative power input`` () =
    let p = example ()
    let frames = cycle p
    for frame in frames do
        Assert.True(frame.MaxResidual < 1e-7)
        let parent = frame.LocalFrames["root"]
        for instance in p.Instances do
            let expected = -(parent.Poses["hip-shaft"].Angle-parent.Poses["rocker"].Angle) + instance.Input.Phase
            Assert.Equal(expected, frame.LocalFrames[instance.Id].Poses["crank"].Angle, 7)
        for pose in frame.Poses.Values do Assert.True(Rotation.valid pose.Rotation)
    for id in frames.Head.Feet.Keys do
        Assert.True(Vec3.distance frames.Head.Feet[id] (List.last frames).Feet[id] < 1e-6)
    let points = frames |> List.map (fun frame -> frame.Feet["leg-0"])
    let a, b, c = points[0], points[30], points[60]
    let normal = Vec3.normalize (Vec3.cross (Vec3.subtract b a) (Vec3.subtract c a))
    let nonplanarity = points |> List.map (fun p -> abs (Vec3.dot normal (Vec3.subtract p a))) |> List.max
    Assert.True(nonplanarity > 5.0, $"Expected a spatial arc, got {nonplanarity} LDU.")
    let yaw = frames |> List.map (fun f -> f.LocalFrames["root"].Poses["rocker"].Angle)
    Assert.InRange(List.max yaw-List.min yaw, 0.1, 2.0)

[<Fact>]
let ``changing one shared leg template preserves instance mounting and relative phase`` () =
    let p = example ()
    let changed = { p with Templates = [{ p.Templates.Head with Program = crank 60 }] }
    let before, after = cycle p, cycle changed
    for a, b in List.zip before after do
        for instance in p.Instances do
            let pivot = a.Poses[SpatialMotion.body instance.Id "ground"].Origin
            Assert.Equal(40.0, Vec3.distance pivot a.Feet[instance.Id], 6)
            Assert.Equal(60.0, Vec3.distance pivot b.Feet[instance.Id], 6)
            Assert.Equal(a.LocalFrames[instance.Id].Poses["crank"].Angle,
                         b.LocalFrames[instance.Id].Poses["crank"].Angle, 7)
        Assert.Equal(Math.PI,
                     b.LocalFrames["leg-2"].Poses["crank"].Angle-b.LocalFrames["leg-0"].Poses["crank"].Angle, 7)

[<Fact>]
let ``invalid hierarchy coupling frames and local graphs fail explicitly`` () =
    let p = example ()
    let first = p.Instances.Head
    let invalid = [
        { p with Templates = [{ p.Templates.Head with Program = { (crank 40) with Hinges = [] } }] }
        { p with Instances = first :: p.Instances }
        { p with Instances = [{ first with Carrier = SpatialMotion.body "leg-0" "crank"; Input = { first.Input with Source = SpatialMotion.body "leg-0" "missing" } }] }
        { p with Instances = [{ first with Mount = SpatialMotion.identity }] }
        { p with Instances = [{ first with Input = { first.Input with Ratio = Double.NaN } }] }
        { p with Instances = [{ first with Input = { first.Input with Source = SpatialMotion.body "root" "crank" } }] }
        { p with Feet = p.Feet @ [p.Feet.Head] }
    ]
    for candidate in invalid do Assert.True((SpatialMotion.compile candidate).IsError)
    let graph = compiled p
    Assert.True((SpatialMotion.solve graph Double.NaN None).IsError)
    let previous = SpatialMotion.solve graph 0.5 None |> Result.defaultWith failwith
    Assert.True((SpatialMotion.solve graph 0.6 (Some { previous with LocalFrames = Map.empty })).IsError)

[<Fact>]
let ``root only composition preserves the existing planar solver exactly`` () =
    let planar = MotionExamples.fourBar Genome.defaults 0.5 |> Result.defaultWith failwith
    let p = { Root = planar; Placement = SpatialMotion.identity; Templates = []; Instances = []
              Feet = [{ Id = "foot"; Instance = "root"; Foot = "coupler-tip" }] }
    let graph = compiled p
    let frame = SpatialMotion.solve graph 1.1 None |> Result.defaultWith failwith
    let legacy = Motion.compile planar |> Result.defaultWith (String.concat "; " >> failwith)
    let expected = Motion.solve legacy 1.1 None |> Result.defaultWith failwith
    Assert.Equal<MotionFrame>(expected, frame.LocalFrames["root"])
    let foot = (Motion.footPositions legacy expected)["coupler-tip"]
    Assert.True(Vec3.distance foot frame.Feet["foot"] < 1e-10)

[<Fact>]
let ``coaxiality uses actual grounded sockets rather than guessed initial body origins`` () =
    let p = example ()
    let shifted = {
        p.Root with
            Bodies = p.Root.Bodies |> List.map (fun b ->
                if b.Id <> "ground" then b
                else { b with Sites = b.Sites @ [Motion.site "other-bearing" 20 0] })
    }
    let shifted = {
        shifted with
            Hinges = shifted.Hinges |> List.map (fun h ->
                if h.Id <> "hip-bearing" then h else { h with A = Motion.port "ground" "other-bearing" })
    }
    match SpatialMotion.compile { p with Root = shifted } with
    | Ok _ -> failwith "Separated bearing axes were accepted."
    | Error errors -> Assert.Contains(errors, fun e -> e.Contains "coaxial ground bearings")

[<Fact>]
let ``nested moving frames are sorted by dependency and cyclic carriers are rejected`` () =
    let p = example ()
    let outer = { p.Instances.Head with Id = "outer"; Template = "yaw" }
    let inner = {
        p.Instances.Head with
            Id = "inner"
            Carrier = SpatialMotion.body "outer" "rocker"
            Input = { p.Instances.Head.Input with Source = SpatialMotion.body "outer" "hip-shaft" }
    }
    let nested = {
        p with
            Templates = p.Templates @ [{ Id = "yaw"; Program = p.Root }]
            Instances = [inner; outer]
            Feet = [{ Id = "toe"; Instance = "inner"; Foot = "toe" }]
    }
    let frame = SpatialMotion.solve (compiled nested) 0.6 None |> Result.defaultWith failwith
    Assert.Equal(3, frame.LocalFrames.Count)
    let outerFrame = frame.LocalFrames["outer"]
    let expected = -(outerFrame.Poses["hip-shaft"].Angle-outerFrame.Poses["rocker"].Angle)
    Assert.Equal(expected, frame.LocalFrames["inner"].Poses["crank"].Angle, 7)
    let cyclic = {
        outer with
            Carrier = SpatialMotion.body "outer" "rocker"
            Input = { outer.Input with Source = SpatialMotion.body "outer" "hip-shaft" }
    }
    match SpatialMotion.compile { nested with Instances = [inner; cyclic] } with
    | Ok _ -> failwith "Cyclic carrier hierarchy was accepted."
    | Error errors -> Assert.Contains(errors, fun e -> e.Contains "acyclic hierarchy")

[<Fact>]
let ``typed nested geometry preserves raw arithmetic and public DTO serialization`` () =
    let p = example ()
    let outer = { p.Instances.Head with Id = "outer"; Template = "yaw" }
    let inner = {
        p.Instances.Head with
            Id = "inner"
            Carrier = SpatialMotion.body "outer" "rocker"
            Input = { p.Instances.Head.Input with Source = SpatialMotion.body "outer" "hip-shaft" }
    }
    let p = {
        p with
            Placement = { Origin = Vec3.create 12.5 -37.25 14; Rotation = Rotation.aroundZ 0.73 }
            Templates = p.Templates @ [{ Id = "yaw"; Program = p.Root }]
            Instances = [inner; outer]
            Feet = [{ Id = "toe"; Instance = "inner"; Foot = "toe" }]
    }
    let rawCompose (a: SpatialPose) (b: SpatialPose) : SpatialPose =
        { Origin = Vec3.add a.Origin (Rotation.apply a.Rotation b.Origin)
          Rotation = {
              X = Rotation.apply a.Rotation b.Rotation.X
              Y = Rotation.apply a.Rotation b.Rotation.Y
              Z = Rotation.apply a.Rotation b.Rotation.Z
          } }
    let rawTransform (pose: SpatialPose) point =
        Vec3.add pose.Origin (Rotation.apply pose.Rotation point)
    let graph = compiled p
    for angle in [0.5; 0.9; 1.6] do
        let frame = SpatialMotion.solve graph angle None |> Result.defaultWith failwith
        let mutable expected : Map<SpatialBody, SpatialPose> = Map.empty
        for id, placement in [
            "root", None
            "outer", Some outer
            "inner", Some inner
        ] do
            let placement =
                match placement with
                | None -> p.Placement
                | Some instance -> rawCompose expected[instance.Carrier] instance.Mount
            for KeyValue(name, local) in frame.LocalFrames[id].Poses do
                let pose = { Origin = local.Origin; Rotation = Rotation.aroundZ local.Angle }
                expected <- expected.Add(SpatialMotion.body id name, rawCompose placement pose)
        Assert.Equal<Map<SpatialBody, SpatialPose>>(expected, frame.Poses)
        let toe = (crank 40).Bodies |> List.find (fun b -> b.Id = "crank") |> _.Sites |> List.find (fun s -> s.Id = "toe")
        Assert.Equal<Vec3>(rawTransform expected[SpatialMotion.body "inner" "crank"] toe.Position, frame.Feet["toe"])
        Assert.Equal<string list>(["inner"; "outer"; "root"], frame.LocalFrames.Keys |> Seq.toList)
    let options = JsonSerializerOptions(
        PropertyNamingPolicy = JsonNamingPolicy.CamelCase,
        UnmappedMemberHandling = JsonUnmappedMemberHandling.Disallow)
    let json = JsonSerializer.Serialize(p, options)
    Assert.Equal<SpatialProgram>(p, JsonSerializer.Deserialize<SpatialProgram>(json, options))
    use document = JsonDocument.Parse json
    Assert.Equal("""{"origin":{"x":12.5,"y":-37.25,"z":14},"rotation":""" +
                 JsonSerializer.Serialize(p.Placement.Rotation, options) + "}",
                 document.RootElement.GetProperty("placement").GetRawText())
    Assert.Equal("""{"instance":"outer","body":"rocker"}""",
                 (document.RootElement.GetProperty("instances")[0]).GetProperty("carrier").GetRawText())

[<Fact>]
let ``translation affects points but not measured displacement vectors`` () =
    let transform : RigidTransform<BodySpace, WorldSpace> =
        RigidTransform.create (Point3.create 10.0<ldu> 20.0<ldu> 30.0<ldu>) (Rotation.aroundZ (Math.PI/2.0))
    let a : Point3<BodySpace> = Point3.create 3.0<ldu> 4.0<ldu> 0.0<ldu>
    let b : Point3<BodySpace> = Point3.create 0.0<ldu> 0.0<ldu> 0.0<ldu>
    let vector = RigidTransform.transformDisplacement transform (Point3.difference a b)
    Assert.Equal(5.0, float (Displacement3.length vector), 12)
    let point = RigidTransform.transformPoint transform a |> LDrawGeometry.rawPoint
    Assert.Equal(6.0, point.X, 12)
    Assert.Equal(23.0, point.Y, 12)
    Assert.Equal(30.0, point.Z, 12)

[<Fact>]
let ``runtime frame tokens reject equal geometry from a different instance or body`` () =
    let first = RuntimeFrame.create<InstanceSpace> ()
    let second = RuntimeFrame.create<InstanceSpace> ()
    let bodyA = RuntimeFrame.create<BodySpace> ()
    let bodyB = RuntimeFrame.create<BodySpace> ()
    let world = RuntimeFrame.create<WorldSpace> ()
    let zero () = Point3.create 0.0<ldu> 0.0<ldu> 0.0<ldu>
    let placement =
        RigidTransform.create (zero ()) Rotation.identity |> OwnedTransform.declare first world
    let local =
        RigidTransform.create (zero ()) Rotation.identity |> OwnedTransform.declare bodyA first
    let wrongInstance =
        RigidTransform.create (zero ()) Rotation.identity |> OwnedTransform.declare bodyA second
    let pose = OwnedTransform.compose placement local
    let point = OwnedPoint3.declare bodyA (Point3.create 3.0<ldu> 4.0<ldu> 5.0<ldu>)
    let output = OwnedTransform.transformPoint pose point |> OwnedPoint3.value |> LDrawGeometry.rawPoint
    Assert.Equal(Vec3.create 3 4 5, output)
    Assert.Throws<ArgumentException>(fun () -> OwnedTransform.compose placement wrongInstance |> ignore) |> ignore
    let wrongBody = OwnedPoint3.declare bodyB (OwnedPoint3.value point)
    Assert.Throws<ArgumentException>(fun () -> OwnedTransform.transformPoint pose wrongBody |> ignore) |> ignore

[<Fact>]
let ``previous planar frames require the producing graph or explicit geometric readmission`` () =
    let program = crank 40
    let graph () = Motion.compile program |> Result.defaultWith (String.concat "; " >> failwith)
    let first,second = graph (),graph ()
    let frame = Motion.solve first 0.3 None |> Result.defaultWith failwith
    Assert.True((Motion.solve first 0.4 (Some frame)).IsOk)
    Assert.True((Motion.solve second 0.4 (Some frame)).IsError)
    Assert.True((Motion.position second frame (Motion.port "crank" "toe")).IsError)
    let dto = {frame with MaxResidual=Double.NaN}
    Assert.True((Motion.solve first 0.4 (Some dto)).IsError)
    let admitted = Motion.revalidatePrevious second dto |> Result.defaultWith failwith
    Assert.True(Double.IsFinite admitted.MaxResidual)
    Assert.True((Motion.solve second 0.4 (Some admitted)).IsOk)
    Assert.True((Motion.position second admitted (Motion.port "crank" "toe")).IsOk)
    Assert.True((Motion.solve first 0.4 (Some admitted)).IsError)
    let crank = frame.Poses["crank"]
    let displaced = {frame with Poses=frame.Poses.Add("crank",{crank with Origin=Vec3.add crank.Origin (Vec3.create 1 0 0)})}
    Assert.True((Motion.revalidatePrevious second displaced).IsError)
    let ground = frame.Poses["ground"]
    let movedGround = {frame with Poses=frame.Poses.Add("ground",{ground with Origin=Vec3.create 1 0 0})}
    Assert.True((Motion.revalidatePrevious second movedGround).IsError)

[<Fact>]
let ``previous spatial frames require the producing hierarchy and readmission checks every projection`` () =
    let program = example ()
    let first,second = compiled program,compiled program
    let frame = SpatialMotion.solve first 0.5 None |> Result.defaultWith failwith
    Assert.True((SpatialMotion.solve first 0.6 (Some frame)).IsOk)
    Assert.True((SpatialMotion.solve second 0.6 (Some frame)).IsError)
    let dto = {frame with MaxResidual=Double.NaN}
    Assert.True((SpatialMotion.solve first 0.6 (Some dto)).IsError)
    let admitted = SpatialMotion.revalidatePrevious second dto |> Result.defaultWith failwith
    Assert.True((SpatialMotion.solve second 0.6 (Some admitted)).IsOk)
    Assert.True((SpatialMotion.solve first 0.6 (Some admitted)).IsError)
    let foot = frame.Feet |> Map.keys |> Seq.head
    Assert.True((SpatialMotion.revalidatePrevious second {dto with Feet=dto.Feet.Add(foot,Vec3.zero)}).IsError)
    let local = frame.LocalFrames["leg-0"]
    let wrongPhase = {local with InputAngle=local.InputAngle+0.1}
    Assert.True((SpatialMotion.revalidatePrevious second {dto with LocalFrames=dto.LocalFrames.Add("leg-0",wrongPhase)}).IsError)

[<Fact>]
let ``inverse measured placement preserves local center under a rotated relocation`` () =
    let before : RigidTransform<PartSpace, InstanceSpace> =
        RigidTransform.create (Point3.create 10.0<ldu> 20.0<ldu> 30.0<ldu>) (Rotation.aroundZ (Math.PI/2.0))
    let after : RigidTransform<PartSpace, InstanceSpace> =
        RigidTransform.create (Point3.create -10.0<ldu> 40.0<ldu> 0.0<ldu>) Rotation.identity
    let original : Point3<InstanceSpace> = Point3.create 6.0<ldu> 23.0<ldu> 35.0<ldu>
    let relocated = original |> RigidTransform.inversePoint before |> RigidTransform.transformPoint after |> LDrawGeometry.rawPoint
    Assert.Equal(-7.0, relocated.X, 12)
    Assert.Equal(44.0, relocated.Y, 12)
    Assert.Equal(5.0, relocated.Z, 12)

let private compileGeometry source =
    let root = Path.GetFullPath(Path.Combine(__SOURCE_DIRECTORY__, "../.."))
    let start = ProcessStartInfo(Path.Combine(root, ".tools/dotnet/dotnet"))
    start.WorkingDirectory <- root
    for argument in ["fsi"; "--nologo"; "--readline-"] do start.ArgumentList.Add argument
    start.RedirectStandardInput <- true
    start.RedirectStandardOutput <- true
    start.RedirectStandardError <- true
    start.UseShellExecute <- false
    use compiler = Process.Start start
    let output = compiler.StandardOutput.ReadToEndAsync()
    let errors = compiler.StandardError.ReadToEndAsync()
    compiler.StandardInput.WriteLine($"#r @\"{typeof<SpatialProgram>.Assembly.Location}\";;")
    compiler.StandardInput.WriteLine("open LegoWalkers;;")
    compiler.StandardInput.WriteLine("open LegoWalkers.Spatial;;")
    compiler.StandardInput.WriteLine(source + ";;")
    compiler.StandardInput.WriteLine("#quit;;")
    compiler.StandardInput.Close()
    if not (compiler.WaitForExit 30000) then
        compiler.Kill true
        failwith "Geometry compiler check timed out."
    compiler.ExitCode, output.GetAwaiter().GetResult() + errors.GetAwaiter().GetResult()

[<Theory>]
[<InlineData("let bad = Point3.create 1.0 2.0 3.0")>]
[<InlineData("let bad = Point3.create 1.0<Microsoft.FSharp.Data.UnitSystems.SI.UnitSymbols.m> 2.0<ldu> 3.0<ldu>")>]
[<InlineData("let bad (a: Point3<WorldSpace>) (b: Point3<BodySpace>) = Point3.difference a b")>]
[<InlineData("let bad (a: Point3<WorldSpace>) (b: Point3<WorldSpace>) = Point3.translate a b")>]
[<InlineData("let bad (t: RigidTransform<BodySpace, WorldSpace>) (p: Point3<WorldSpace>) = RigidTransform.transformPoint t p")>]
[<InlineData("let bad (t: RigidTransform<BodySpace, WorldSpace>) (v: Displacement3<BodySpace>) = RigidTransform.transformPoint t v")>]
[<InlineData("let bad (a: RigidTransform<InstanceSpace, WorldSpace>) (b: RigidTransform<BodySpace, InstanceSpace>) = RigidTransform.compose b a")>]
[<InlineData("let bad (body: SpatialBodyId) : SpatialInstanceId = body")>]
[<InlineData("let bad (instance: SpatialInstanceId) : SpatialTemplateId = instance")>]
[<InlineData("let bad (foot: SpatialFootId) : SpatialBodyId = foot")>]
[<InlineData("let bad (part: PartId) : ChoiceId = part")>]
[<InlineData("let bad (body: BodyId) : SiteId = body")>]
[<InlineData("let bad (socket: SocketId) : PartId = socket")>]
[<InlineData("let bad (bindings: Map<GoalId, ChoiceId>) (choice: ChoiceId) (goal: GoalId) = ConstructionBindings.contains choice goal bindings")>]
[<InlineData("let bad (a: Point3<InstanceSpace>) (b: Point3<WorldSpace>) = WalkerClearance.segmentDistanceMeasured a a b b")>]
[<InlineData("let bad (a: Point3<PartSpace>) (b: Displacement3<PartSpace>) = WalkerClearance.segmentBoxDistanceMeasured a a b b")>]
[<InlineData("let bad (t: OwnedTransform<BodySpace, WorldSpace>) (p: OwnedPoint3<WorldSpace>) = OwnedTransform.transformPoint t p")>]
[<InlineData("let bad (t: RigidTransform<PartSpace, InstanceSpace>) (p: Point3<PartSpace>) = RigidTransform.inversePoint t p")>]
[<InlineData("let bad (a: Point3<PartSpace>) (b: Point3<InstanceSpace>) = Bounds3.create a b")>]
[<InlineData("let bad (d: Direction3<InstanceSpace>) = Direction3.scale 20.0 d")>]
[<InlineData("let bad (v: Displacement3<BodySpace>) (d: Direction3<InstanceSpace>) = Direction3.projection v d")>]
[<InlineData("let bad (t: RigidTransform<PartSpace, InstanceSpace>) (d: Direction3<InstanceSpace>) = RigidTransform.transformDirection t d")>]
let ``compiler rejects spatial unit frame point vector and identity confusion`` source =
    let _, diagnostics = compileGeometry source
    // Interactive #quit exits successfully even after a rejected declaration.
    Assert.Contains("error FS0001", diagnostics)
    Assert.DoesNotContain("val bad", diagnostics)

[<Fact>]
let ``compiler accepts correctly connected measured transforms`` () =
    let exitCode, diagnostics = compileGeometry """
let placement : RigidTransform<InstanceSpace, WorldSpace> = RigidTransform.create (Point3.create 1.0<ldu> 2.0<ldu> 3.0<ldu>) Rotation.identity
let local : RigidTransform<BodySpace, InstanceSpace> = RigidTransform.create (Point3.create 4.0<ldu> 5.0<ldu> 6.0<ldu>) Rotation.identity
let point : Point3<BodySpace> = Point3.create 7.0<ldu> 8.0<ldu> 9.0<ldu>
let result : Point3<WorldSpace> = RigidTransform.transformPoint (RigidTransform.compose placement local) point
"""
    Assert.True((exitCode = 0), diagnostics)
    Assert.DoesNotContain("error FS", diagnostics)
