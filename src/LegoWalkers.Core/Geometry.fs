namespace LegoWalkers

/// LDraw length unit (0.4 millimetres).
[<Measure>]
type ldu

/// Coordinate-space markers describe ownership, not a particular runtime instance.
type WorldSpace = private | WorldSpace
type InstanceSpace = private | InstanceSpace
type BodySpace = private | BodySpace

[<Struct>]
type Point3<'Space> = private { LduX: float<ldu>; LduY: float<ldu>; LduZ: float<ldu> }

[<Struct>]
type Displacement3<'Space> = private { DX: float<ldu>; DY: float<ldu>; DZ: float<ldu> }

type RigidTransform<'From, 'To> = private {
    TypedOrigin: Point3<'To>
    TypedRotation: Rotation
}

module Displacement3 =
    let create x y z : Displacement3<'Space> = { DX = x; DY = y; DZ = z }
    let length (v: Displacement3<'Space>) = sqrt (v.DX*v.DX + v.DY*v.DY + v.DZ*v.DZ)

module Point3 =
    let create x y z : Point3<'Space> = { LduX = x; LduY = y; LduZ = z }
    let translate (point: Point3<'Space>) (offset: Displacement3<'Space>) : Point3<'Space> =
        create (point.LduX + offset.DX) (point.LduY + offset.DY) (point.LduZ + offset.DZ)
    let difference (a: Point3<'Space>) (b: Point3<'Space>) : Displacement3<'Space> =
        Displacement3.create (a.LduX-b.LduX) (a.LduY-b.LduY) (a.LduZ-b.LduZ)

/// Explicit compatibility boundary: raw Vec3 positions are declared to be LDraw coordinates.
module LDrawGeometry =
    let point (raw: Vec3) : Point3<'Space> =
        Point3.create (raw.X * 1.0<ldu>) (raw.Y * 1.0<ldu>) (raw.Z * 1.0<ldu>)
    let rawPoint (point: Point3<'Space>) : Vec3 =
        Vec3.create (float point.LduX) (float point.LduY) (float point.LduZ)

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

    let compose (outer: RigidTransform<'Middle, 'To>) (inner: RigidTransform<'From, 'Middle>) : RigidTransform<'From, 'To> =
        { TypedOrigin = transformPoint outer inner.TypedOrigin
          TypedRotation = {
              X = Rotation.apply outer.TypedRotation inner.TypedRotation.X
              Y = Rotation.apply outer.TypedRotation inner.TypedRotation.Y
              Z = Rotation.apply outer.TypedRotation inner.TypedRotation.Z
          } }
