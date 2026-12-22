// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// NavMesh surface collision queries: fast corridor raycast, wall-sliding
// movement (`move_along_surface`), and nearest-wall distance query.

///|
/// Result of casting a ray across walkable polygons of a `NavMesh`.
#derive(Eq, Debug)
pub(all) struct RayHit {
  hit : Bool
  t : Float
  pos : @moonmath.Vec3
  normal : @moonmath.Vec3
  last_poly : Int32
}

///|
fn point_in_poly_xz(poly : @spec.NavPoly, x : Float, z : Float) -> Bool {
  let n = poly.verts.length()
  if n < 3 {
    return false
  }
  let mut pos_sign = 0
  let mut neg_sign = 0
  for i in 0..<n {
    let a = poly.verts[i]
    let b = poly.verts[(i + 1) % n]
    let cross = (b.x - a.x) * (z - a.z) - (b.z - a.z) * (x - a.x)
    if cross > 1.0e-5 {
      pos_sign = pos_sign + 1
    } else if cross < -1.0e-5 {
      neg_sign = neg_sign + 1
    }
    if pos_sign > 0 && neg_sign > 0 {
      return false
    }
  }
  true
}

///|
fn inside_any_neighbor(
  mesh : @spec.NavMesh,
  cur : Int32,
  x : Float,
  z : Float,
) -> Int32? {
  if cur >= 0 && cur < mesh.polys.length() {
    if point_in_poly_xz(mesh.polys[cur], x, z) {
      return Some(cur)
    }
    for nid in mesh.polys[cur].neighbors {
      if point_in_poly_xz(mesh.polys[nid], x, z) {
        return Some(nid)
      }
    }
  }
  None
}

///|
/// Casts a horizontal ray from `start` toward `goal` along connected polygons,
/// stopping at the first unwalkable boundary edge.
pub fn raycast(
  mesh : @spec.NavMesh,
  start_poly : Int32,
  start : @moonmath.Vec3,
  goal : @moonmath.Vec3,
  steps~ : Int32 = 32,
) -> RayHit {
  let mut cur = start_poly
  let mut last_ok = start
  let n = if steps < 1 { 1 } else { steps }
  for s in 1..<=n {
    let t = Float::from_int(s) / Float::from_int(n)
    let px = start.x + (goal.x - start.x) * t
    let pz = start.z + (goal.z - start.z) * t
    match inside_any_neighbor(mesh, cur, px, pz) {
      Some(next) => {
        cur = next
        last_ok = @moonmath.Vec3::new(px, mesh.polys[cur].center.y, pz)
      }
      None => {
        let dx = start.x - px
        let dz = start.z - pz
        let len = (dx * dx + dz * dz).sqrt()
        let nx = if len > 1.0e-6 { dx / len } else { 0.0 }
        let nz = if len > 1.0e-6 { dz / len } else { 0.0 }
        return {
          hit: true,
          t: Float::from_int(s - 1) / Float::from_int(n),
          pos: last_ok,
          normal: @moonmath.Vec3::new(nx, 0.0, nz),
          last_poly: cur,
        }
      }
    }
  }
  {
    hit: false,
    t: 1.0,
    pos: last_ok,
    normal: @moonmath.Vec3::new(0.0, 1.0, 0.0),
    last_poly: cur,
  }
}

///|
/// Moves from `start` toward `desired` while clamping/sliding along boundary
/// walls so the resulting point never leaves the connected `NavMesh`.
pub fn move_along_surface(
  mesh : @spec.NavMesh,
  start_poly : Int32,
  start : @moonmath.Vec3,
  desired : @moonmath.Vec3,
) -> (@moonmath.Vec3, Int32) {
  let hr = raycast(mesh, start_poly, start, desired, steps=16)
  if !hr.hit {
    return (hr.pos, hr.last_poly)
  }
  // Try X-only and Z-only wall-slide components.
  let try_x = @moonmath.Vec3::new(desired.x, start.y, hr.pos.z)
  let rx = raycast(mesh, hr.last_poly, hr.pos, try_x, steps=8)
  if !rx.hit {
    return (rx.pos, rx.last_poly)
  }
  let try_z = @moonmath.Vec3::new(hr.pos.x, start.y, desired.z)
  let rz = raycast(mesh, hr.last_poly, hr.pos, try_z, steps=8)
  if !rz.hit {
    return (rz.pos, rz.last_poly)
  }
  (hr.pos, hr.last_poly)
}

///|
/// Returns the approximate minimum distance from `pos` to the nearest open
/// polygon boundary edge within `max_radius`.
pub fn distance_to_wall(
  mesh : @spec.NavMesh,
  poly_id : Int32,
  pos : @moonmath.Vec3,
  max_radius~ : Float = 10.0,
) -> Float {
  let mut best = max_radius
  let dirs : Array[(Float, Float)] = [
    (1.0F, 0.0F),
    (-1.0F, 0.0F),
    (0.0F, 1.0F),
    (0.0F, -1.0F),
    (0.7071F, 0.7071F),
    (-0.7071F, 0.7071F),
    (0.7071F, -0.7071F),
    (-0.7071F, -0.7071F),
  ]
  for d in dirs {
    let target = @moonmath.Vec3::new(
      pos.x + d.0 * max_radius,
      pos.y,
      pos.z + d.1 * max_radius,
    )
    let hit = raycast(mesh, poly_id, pos, target, steps=24)
    if hit.hit {
      let dist = hit.t * max_radius
      if dist < best {
        best = dist
      }
    }
  }
  best
}
