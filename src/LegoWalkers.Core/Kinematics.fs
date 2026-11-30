namespace LegoWalkers

open System
open System.Collections.Concurrent

type LegPose = { A: Vec3; B: Vec3; C: Vec3; D: Vec3; CrankTip: Vec3; Foot: Vec3; RockerTip: Vec3 }

module Kinematics =
    let private validationCache = ConcurrentDictionary<int*int*int, string list>()
    let private pathCache = ConcurrentDictionary<int*int*int*int, FootPath>()

    let solve (g: Genome) angle =
        match MotionExamples.fourBar g angle with
        | Error error -> Error error
        | Ok program ->
            match Motion.compile program with
            | Error errors -> Error (String.concat "; " errors)
            | Ok graph ->
                match Motion.solve graph angle None with
                | Error error -> Error error
                | Ok frame ->
                    let point body site =
                        match Motion.position graph frame (Motion.port body site) with
                        | Ok value -> value
                        | Error error -> invalidOp error
                    Ok {
                        A = point "ground" "drive"
                        B = point "crank" "tip"
                        C = point "coupler" "joint"
                        D = point "ground" "rocker"
                        CrankTip = point "crank" "end"
                        Foot = point "coupler" "foot"
                        RockerTip = point "rocker" "end"
                    }

    let private pointSegment (p: Point3<InstanceSpace>) a b =
        let ab = Point3.difference b a
        let t = Math.Clamp(Displacement3.dot (Point3.difference p a) ab / Displacement3.dot ab ab, 0.0, 1.0)
        Point3.distance p (Point3.translate a (Displacement3.scale t ab))

    let private segmentsTouch a b c d =
        let a,b,c,d = LDrawGeometry.point a,LDrawGeometry.point b,LDrawGeometry.point c,LDrawGeometry.point d
        let cross2 (u: Displacement3<InstanceSpace>) (v: Displacement3<InstanceSpace>) =
            Displacement3.x u*Displacement3.y v-Displacement3.y u*Displacement3.x v
        let ab, cd = Point3.difference b a, Point3.difference d c
        let denom = cross2 ab cd
        let intersects =
            if abs denom < 1e-9<ldu^2> then false
            else
                let delta = Point3.difference c a
                let t, u = cross2 delta cd / denom, cross2 delta ab / denom
                t >= 0.0 && t <= 1.0 && u >= 0.0 && u <= 1.0
        intersects || List.min [pointSegment a c d; pointSegment b c d; pointSegment c a b; pointSegment d a b] < 18.0<ldu> - 1e-6<ldu>

    let validate g =
        let errors = Genome.validate g
        if not errors.IsEmpty then errors
        else
            // Payload/category mutations do not change the eight possible leg geometries.
            validationCache.GetOrAdd((g.GroundHoles, g.CouplerHoles, g.RockerHoles), fun _ ->
                let poses = [for n in 0..719 -> solve g (float n * Math.PI/360.0)]
                let failures = poses |> List.choose (function Error e -> Some e | _ -> None) |> List.distinct
                if not failures.IsEmpty then failures
                else
                    let valid = poses |> List.choose (function Ok p -> Some p | _ -> None)
                    [
                        if valid |> List.exists (fun p -> segmentsTouch p.A p.CrankTip p.D p.RockerTip) then
                            "The coplanar crank and rocker envelopes interfere during a full turn."
                    ])

    let footPath g phase =
        let compute () =
            let points =
                [for n in 0..360 ->
                    match solve g (phase + float n * Math.PI/180.0) with
                    | Ok pose -> LDrawGeometry.point pose.Foot : Point3<InstanceSpace>
                    | Error e -> invalidArg (nameof g) e]
            {
                Id = "coupler-tip"
                Points = points |> List.map LDrawGeometry.rawPoint
                Stride = float ((points |> List.maxBy Point3.x |> Point3.x) - (points |> List.minBy Point3.x |> Point3.x))
                Lift = float ((points |> List.maxBy Point3.y |> Point3.y) - (points |> List.minBy Point3.y |> Point3.y))
            }
        let quarter = phase/(Math.PI/2.0)
        if Genome.validate g |> List.isEmpty
           && Double.IsFinite quarter && quarter >= -4.0 && quarter <= 8.0
           && abs (quarter - Math.Round quarter) < 1e-12 then
            pathCache.GetOrAdd((g.GroundHoles, g.CouplerHoles, g.RockerHoles, int (Math.Round quarter)), fun _ -> compute ())
        else compute ()
