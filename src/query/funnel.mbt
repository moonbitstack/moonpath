///|
fn triarea2_xz(
  a : @moonmath.Vec3,
  b : @moonmath.Vec3,
  c : @moonmath.Vec3,
) -> Float {
  let ax = b.x - a.x
  let az = b.z - a.z
  let bx = c.x - a.x
  let bz = c.z - a.z
  ax * bz - az * bx
}

///|
fn vequal_xz(a : @moonmath.Vec3, b : @moonmath.Vec3) -> Bool {
  let dx = a.x - b.x
  let dz = a.z - b.z
  dx * dx + dz * dz < 1.0e-6
}

///|
fn vequal_3d(a : @moonmath.Vec3, b : @moonmath.Vec3) -> Bool {
  let dx = a.x - b.x
  let dy = a.y - b.y
  let dz = a.z - b.z
  dx * dx + dy * dy + dz * dz < 1.0e-5
}

///|
fn shared_portal(
  a : @spec.NavPoly,
  b : @spec.NavPoly,
) -> (@moonmath.Vec3, @moonmath.Vec3) {
  let na = a.verts.length()
  let nb = b.verts.length()
  if na >= 2 && nb >= 2 {
    for i = 0; i < na; i = i + 1 {
      let a0 = a.verts[i]
      let a1 = a.verts[(i + 1) % na]
      for j = 0; j < nb; j = j + 1 {
        let b0 = b.verts[j]
        let b1 = b.verts[(j + 1) % nb]
        let match_same = vequal_3d(a0, b0) && vequal_3d(a1, b1)
        let match_rev = vequal_3d(a0, b1) && vequal_3d(a1, b0)
        if match_same || match_rev {
          // Order left/right relative to moving from a.center toward b.center.
          let area = triarea2_xz(a.center, b.center, a0)
          if area <= 0.0 {
            return (a0, a1)
          } else {
            return (a1, a0)
          }
        }
      }
    }
    // Check overlap of collinear edges (e.g. merged polygons sharing part of an edge).
    for i = 0; i < na; i = i + 1 {
      let a0 = a.verts[i]
      let a1 = a.verts[(i + 1) % na]
      let dx = a1.x - a0.x
      let dz = a1.z - a0.z
      let l2 = dx * dx + dz * dz
      if l2 < 1.0e-6 {
        continue
      }
      for j = 0; j < nb; j = j + 1 {
        let b0 = b.verts[j]
        let b1 = b.verts[(j + 1) % nb]
        let d0 = ((b0.x - a0.x) * dz - (b0.z - a0.z) * dx).abs() / l2.sqrt()
        let d1 = ((b1.x - a0.x) * dz - (b1.z - a0.z) * dx).abs() / l2.sqrt()
        if d0 < 1.0e-3 && d1 < 1.0e-3 && (b0.y - a0.y).abs() < 0.5 {
          let t0 = ((b0.x - a0.x) * dx + (b0.z - a0.z) * dz) / l2
          let t1 = ((b1.x - a0.x) * dx + (b1.z - a0.z) * dz) / l2
          let lo_raw = if t0 < t1 { t0 } else { t1 }
          let hi_raw = if t0 > t1 { t0 } else { t1 }
          let lo = if lo_raw < 0.0F { 0.0F } else { lo_raw }
          let hi = if hi_raw > 1.0F { 1.0F } else { hi_raw }
          if hi - lo > 1.0e-3 {
            let p0 = @moonmath.Vec3::new(
              a0.x + dx * lo,
              a0.y + (a1.y - a0.y) * lo,
              a0.z + dz * lo,
            )
            let p1 = @moonmath.Vec3::new(
              a0.x + dx * hi,
              a0.y + (a1.y - a0.y) * hi,
              a0.z + dz * hi,
            )
            if triarea2_xz(a.center, b.center, p0) <= 0.0 {
              return (p0, p1)
            } else {
              return (p1, p0)
            }
          }
        }
      }
    }
  }
  let mid = @moonmath.Vec3::new(
    (a.center.x + b.center.x) * 0.5,
    (a.center.y + b.center.y) * 0.5,
    (a.center.z + b.center.z) * 0.5,
  )
  (mid, mid)
}

///|
/// Extracts the ordered left/right portal edges connecting consecutive polygons
/// along `poly_path`.
pub fn extract_portals(
  mesh : @spec.NavMesh,
  poly_path : ArrayView[Int32],
) -> Array[@spec.PortalEdge] {
  let out : Array[@spec.PortalEdge] = []
  let n = poly_path.length()
  if n < 2 {
    return out
  }
  for i = 0; i + 1 < n; i = i + 1 {
    let a = mesh.polys[poly_path[i]]
    let b = mesh.polys[poly_path[i + 1]]
    let (left, right) = shared_portal(a, b)
    out.push({ neighbor: b.id, left, right, })
  }
  out
}

///|
/// Pulls a string-tight geodesic waypoint chain through a polygon corridor
/// using the Simple Stupid Funnel algorithm over shared 3D portal edges.
pub fn smooth_funnel(
  mesh : @spec.NavMesh,
  poly_path : ArrayView[Int32],
  start : @moonmath.Vec3,
  goal : @moonmath.Vec3,
) -> Array[@moonmath.Vec3] {
  if poly_path.length() == 0 {
    return []
  }
  if poly_path.length() == 1 {
    return [start, goal]
  }
  let lefts : Array[@moonmath.Vec3] = [start]
  let rights : Array[@moonmath.Vec3] = [start]
  let portals = extract_portals(mesh, poly_path)
  for p in portals {
    lefts.push(p.left)
    rights.push(p.right)
  }
  lefts.push(goal)
  rights.push(goal)
  let pts : Array[@moonmath.Vec3] = [start]
  let mut apex = start
  let mut left = start
  let mut right = start
  let mut apex_i = 0
  let mut left_i = 0
  let mut right_i = 0
  let np = lefts.length()
  let mut i = 1
  while i < np {
    let nl = lefts[i]
    let nr = rights[i]
    let mut restarted = false
    // Tighten right side of funnel.
    if triarea2_xz(apex, right, nr) <= 0.0 {
      if vequal_xz(apex, right) || triarea2_xz(apex, left, nr) > 0.0 {
        right = nr
        right_i = i
      } else {
        if !vequal_xz(pts[pts.length() - 1], left) {
          pts.push(left)
        }
        apex = left
        apex_i = left_i
        left = apex
        right = apex
        left_i = apex_i
        right_i = apex_i
        i = apex_i + 1
        restarted = true
      }
    }
    if restarted {
      continue
    }
    // Tighten left side of funnel.
    if triarea2_xz(apex, left, nl) >= 0.0 {
      if vequal_xz(apex, left) || triarea2_xz(apex, right, nl) < 0.0 {
        left = nl
        left_i = i
      } else {
        if !vequal_xz(pts[pts.length() - 1], right) {
          pts.push(right)
        }
        apex = right
        apex_i = right_i
        left = apex
        right = apex
        left_i = apex_i
        right_i = apex_i
        i = apex_i + 1
        continue
      }
    }
    i = i + 1
  }
  if !vequal_xz(pts[pts.length() - 1], goal) {
    pts.push(goal)
  }
  pts
}
