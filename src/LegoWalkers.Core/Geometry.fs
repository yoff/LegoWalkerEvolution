namespace LegoWalkers

/// LDraw length unit (0.4 millimetres).
[<Measure>]
type ldu

/// Coordinate-space markers describe ownership, not a particular runtime instance.
type WorldSpace = private | WorldSpace
type InstanceSpace = private | InstanceSpace
type BodySpace = private | BodySpace
type PartSpace = private | PartSpace

type BodyId = private BodyId of string
type SiteId = private SiteId of string
type PartId = private PartId of string
type ChoiceId = private ChoiceId of string
type GoalId = private GoalId of string
type SocketId = private SocketId of string

module BodyId =
    let ofString value = BodyId value
    let value (BodyId value) = value
module SiteId =
    let ofString value = SiteId value
    let value (SiteId value) = value
module PartId =
    let ofString value = PartId value
    let value (PartId value) = value
module ChoiceId =
    let ofString value = ChoiceId value
    let value (ChoiceId value) = value
module GoalId =
    let ofString value = GoalId value
    let value (GoalId value) = value
module SocketId =
    let ofString value = SocketId value
    let value (SocketId value) = value

[<Struct>]
type Point3<'Space> = private { LduX: float<ldu>; LduY: float<ldu>; LduZ: float<ldu> }

[<Struct>]
type Displacement3<'Space> = private { DX: float<ldu>; DY: float<ldu>; DZ: float<ldu> }

type Direction3<'Space> = private { UnitX: float; UnitY: float; UnitZ: float }

type Bounds3<'Space> = private {
    Low: Point3<'Space>
    High: Point3<'Space>
}

type RigidTransform<'From, 'To> = private {
    TypedOrigin: Point3<'To>
    TypedRotation: Rotation
}

module Displacement3 =
    let create x y z : Displacement3<'Space> = { DX = x; DY = y; DZ = z }
    let x (v: Displacement3<'Space>) = v.DX
    let y (v: Displacement3<'Space>) = v.DY
    let z (v: Displacement3<'Space>) = v.DZ
    let scale factor (v: Displacement3<'Space>) : Displacement3<'Space> =
        create (factor*v.DX) (factor*v.DY) (factor*v.DZ)
    let add (a: Displacement3<'Space>) (b: Displacement3<'Space>) : Displacement3<'Space> =
        create (a.DX+b.DX) (a.DY+b.DY) (a.DZ+b.DZ)
    let dot (a: Displacement3<'Space>) (b: Displacement3<'Space>) =
        a.DX*b.DX + a.DY*b.DY + a.DZ*b.DZ
    let cross (a: Displacement3<'Space>) (b: Displacement3<'Space>) =
        a.DY*b.DZ-a.DZ*b.DY, a.DZ*b.DX-a.DX*b.DZ, a.DX*b.DY-a.DY*b.DX
    let length (v: Displacement3<'Space>) = sqrt (v.DX*v.DX + v.DY*v.DY + v.DZ*v.DZ)
    let normalize (v: Displacement3<'Space>) : Direction3<'Space> =
        let n = length v
        if n < 1e-12<ldu> then invalidArg (nameof v) "Cannot normalize a zero vector."
        {UnitX=(1.0/n)*v.DX;UnitY=(1.0/n)*v.DY;UnitZ=(1.0/n)*v.DZ}

module Direction3 =
    let x direction = direction.UnitX
    let y direction = direction.UnitY
    let z direction = direction.UnitZ
    let scale (length: float<ldu>) (direction: Direction3<'Space>) : Displacement3<'Space> =
        Displacement3.create (length*direction.UnitX) (length*direction.UnitY) (length*direction.UnitZ)
    let perpendicularXY (direction: Direction3<'Space>) : Direction3<'Space> =
        {UnitX= -direction.UnitY;UnitY=direction.UnitX;UnitZ=0.0}
    let crossZ (a: Direction3<'Space>) (b: Direction3<'Space>) =
        a.UnitX*b.UnitY-a.UnitY*b.UnitX
    let cross (a: Direction3<'Space>) (b: Direction3<'Space>) : Direction3<'Space> =
        {UnitX=a.UnitY*b.UnitZ-a.UnitZ*b.UnitY
         UnitY=a.UnitZ*b.UnitX-a.UnitX*b.UnitZ
         UnitZ=a.UnitX*b.UnitY-a.UnitY*b.UnitX}
    let dot (a: Direction3<'Space>) (b: Direction3<'Space>) =
        a.UnitX*b.UnitX + a.UnitY*b.UnitY + a.UnitZ*b.UnitZ
    let length direction = sqrt (dot direction direction)
    let normalize direction =
        let n = length direction
        if n < 1e-12 then invalidArg (nameof direction) "Cannot normalize a zero vector."
        {direction with UnitX=(1.0/n)*direction.UnitX;UnitY=(1.0/n)*direction.UnitY;UnitZ=(1.0/n)*direction.UnitZ}
    let projection (vector: Displacement3<'Space>) (axis: Direction3<'Space>) =
        Displacement3.x vector*axis.UnitX + Displacement3.y vector*axis.UnitY + Displacement3.z vector*axis.UnitZ

module Point3 =
    let create x y z : Point3<'Space> = { LduX = x; LduY = y; LduZ = z }
    let x (p: Point3<'Space>) = p.LduX
    let y (p: Point3<'Space>) = p.LduY
    let z (p: Point3<'Space>) = p.LduZ
    let translate (point: Point3<'Space>) (offset: Displacement3<'Space>) : Point3<'Space> =
        create (point.LduX + offset.DX) (point.LduY + offset.DY) (point.LduZ + offset.DZ)
    let subtractDisplacement (point: Point3<'Space>) (offset: Displacement3<'Space>) : Point3<'Space> =
        create (point.LduX - offset.DX) (point.LduY - offset.DY) (point.LduZ - offset.DZ)
    let difference (a: Point3<'Space>) (b: Point3<'Space>) : Displacement3<'Space> =
        Displacement3.create (a.LduX-b.LduX) (a.LduY-b.LduY) (a.LduZ-b.LduZ)
    let distance a b = difference a b |> Displacement3.length
    let midpoint (a: Point3<'Space>) (b: Point3<'Space>) : Point3<'Space> =
        create (0.5*(a.LduX+b.LduX)) (0.5*(a.LduY+b.LduY)) (0.5*(a.LduZ+b.LduZ))

module Bounds3 =
    let create low high : Bounds3<'Space> = {Low=low;High=high}
    let low bounds = bounds.Low
    let high bounds = bounds.High
    let ofPoints (points: Point3<'Space> list) =
        create
            (Point3.create (points |> List.minBy Point3.x |> Point3.x)
                           (points |> List.minBy Point3.y |> Point3.y)
                           (points |> List.minBy Point3.z |> Point3.z))
            (Point3.create (points |> List.maxBy Point3.x |> Point3.x)
                           (points |> List.maxBy Point3.y |> Point3.y)
                           (points |> List.maxBy Point3.z |> Point3.z))
    let corners bounds = [
        for x in [Point3.x bounds.Low;Point3.x bounds.High] do
            for y in [Point3.y bounds.Low;Point3.y bounds.High] do
                for z in [Point3.z bounds.Low;Point3.z bounds.High] -> Point3.create x y z
    ]
    let expand radius bounds =
        create
            (Point3.create (Point3.x bounds.Low-radius) (Point3.y bounds.Low-radius) (Point3.z bounds.Low-radius))
            (Point3.create (Point3.x bounds.High+radius) (Point3.y bounds.High+radius) (Point3.z bounds.High+radius))
    let overlapDepth a b =
        max 0.0<ldu> (min (min (Point3.x a.High) (Point3.x b.High)-max (Point3.x a.Low) (Point3.x b.Low))
                         (min (min (Point3.y a.High) (Point3.y b.High)-max (Point3.y a.Low) (Point3.y b.Low))
                              (min (Point3.z a.High) (Point3.z b.High)-max (Point3.z a.Low) (Point3.z b.Low))))
    let within margin a b =
        max (Point3.x a.Low) (Point3.x b.Low)-min (Point3.x a.High) (Point3.x b.High) <= margin
        && max (Point3.y a.Low) (Point3.y b.Low)-min (Point3.y a.High) (Point3.y b.High) <= margin
        && max (Point3.z a.Low) (Point3.z b.Low)-min (Point3.z a.High) (Point3.z b.High) <= margin

/// Explicit compatibility boundary: raw Vec3 positions are declared to be LDraw coordinates.
module LDrawGeometry =
    let point (raw: Vec3) : Point3<'Space> =
        Point3.create (raw.X * 1.0<ldu>) (raw.Y * 1.0<ldu>) (raw.Z * 1.0<ldu>)
    let rawPoint (point: Point3<'Space>) : Vec3 =
        Vec3.create (float point.LduX) (float point.LduY) (float point.LduZ)
    let displacement (raw: Vec3) : Displacement3<'Space> =
        Displacement3.create (raw.X*1.0<ldu>) (raw.Y*1.0<ldu>) (raw.Z*1.0<ldu>)
    let rawDisplacement (vector: Displacement3<'Space>) : Vec3 =
        Vec3.create (float vector.DX) (float vector.DY) (float vector.DZ)
    let direction (raw: Vec3) : Direction3<'Space> =
        {UnitX=raw.X;UnitY=raw.Y;UnitZ=raw.Z}
    let bounds (low,high) : Bounds3<'Space> = Bounds3.create (point low) (point high)
    let rawBounds bounds = rawPoint (Bounds3.low bounds),rawPoint (Bounds3.high bounds)

module RigidTransform =
    let create (origin: Point3<'To>) rotation : RigidTransform<'From, 'To> =
        { TypedOrigin = origin; TypedRotation = rotation }
    let origin (pose: RigidTransform<'From, 'To>) = pose.TypedOrigin
    let rotation (pose: RigidTransform<'From, 'To>) = pose.TypedRotation

    // Keep Rotation.apply's multiplication and addition order, retaining length measures.
    let private rotate (rotation: Rotation) (x: float<ldu>) (y: float<ldu>) (z: float<ldu>) : Displacement3<'To> =
        Displacement3.create
            (x*rotation.X.X + (y*rotation.Y.X + z*rotation.Z.X))
            (x*rotation.X.Y + (y*rotation.Y.Y + z*rotation.Z.Y))
            (x*rotation.X.Z + (y*rotation.Y.Z + z*rotation.Z.Z))

    let transformPoint (pose: RigidTransform<'From, 'To>) (point: Point3<'From>) : Point3<'To> =
        Point3.translate pose.TypedOrigin (rotate pose.TypedRotation point.LduX point.LduY point.LduZ)

    let transformDisplacement (pose: RigidTransform<'From, 'To>) (vector: Displacement3<'From>) : Displacement3<'To> =
        rotate pose.TypedRotation vector.DX vector.DY vector.DZ
    let transformDirection (pose: RigidTransform<'From, 'To>) (direction: Direction3<'From>) : Direction3<'To> =
        let rotated = Rotation.apply pose.TypedRotation (Vec3.create direction.UnitX direction.UnitY direction.UnitZ)
        {UnitX=rotated.X;UnitY=rotated.Y;UnitZ=rotated.Z}

    let inversePoint (pose: RigidTransform<'From, 'To>) (point: Point3<'To>) : Point3<'From> =
        let delta = Point3.difference point pose.TypedOrigin
        let dot (axis: Vec3) = delta.DX*axis.X + delta.DY*axis.Y + delta.DZ*axis.Z
        Point3.create (dot pose.TypedRotation.X) (dot pose.TypedRotation.Y) (dot pose.TypedRotation.Z)

    let compose (outer: RigidTransform<'Middle, 'To>) (inner: RigidTransform<'From, 'Middle>) : RigidTransform<'From, 'To> =
        { TypedOrigin = transformPoint outer inner.TypedOrigin
          TypedRotation = {
              X = Rotation.apply outer.TypedRotation inner.TypedRotation.X
              Y = Rotation.apply outer.TypedRotation inner.TypedRotation.Y
              Z = Rotation.apply outer.TypedRotation inner.TypedRotation.Z
          } }

/// A fresh token identifies one runtime coordinate system, including repeated template instances.
type RuntimeFrame<'Space> = private RuntimeFrame of System.Guid

type OwnedPoint3<'Space> = private {
    PointOwner: RuntimeFrame<'Space>
    PointValue: Point3<'Space>
}

type OwnedTransform<'From, 'To> = private {
    FromOwner: RuntimeFrame<'From>
    ToOwner: RuntimeFrame<'To>
    TransformValue: RigidTransform<'From, 'To>
}

module RuntimeFrame =
    let create<'Space> () : RuntimeFrame<'Space> = RuntimeFrame (System.Guid.NewGuid())

module OwnedPoint3 =
    /// Explicit ingress declaration; callers must retain the owner's token.
    let declare owner point = { PointOwner = owner; PointValue = point }
    let value point = point.PointValue

module OwnedTransform =
    /// Explicit ingress declaration for a transform between two particular frames.
    let declare fromOwner toOwner transform =
        { FromOwner = fromOwner; ToOwner = toOwner; TransformValue = transform }
    let value transform = transform.TransformValue
    let compose outer inner =
        if outer.FromOwner <> inner.ToOwner then
            invalidArg "inner" "Transform runtime frame ownership mismatch."
        declare inner.FromOwner outer.ToOwner (RigidTransform.compose outer.TransformValue inner.TransformValue)
    let transformPoint transform point =
        if transform.FromOwner <> point.PointOwner then
            invalidArg "point" "Point runtime frame ownership mismatch."
        OwnedPoint3.declare transform.ToOwner (RigidTransform.transformPoint transform.TransformValue point.PointValue)
