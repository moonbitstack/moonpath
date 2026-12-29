// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Greedy 6-axis Safe Flight Corridor inflation (`merge_corridor_boxes`) and
// true 3D velocity-space ORCA half-space avoidance (`orca_3d`).

///|
fn region_free(
  oct : OctreeNav,
  x0 : Int32,
  y0 : Int32,
  z0 : Int32,
  x1 : Int32,
  y1 : Int32,
  z1 : Int32,
) -> Bool {
  for z = z0; z <= z1; z = z + 1 {
    for y = y0; y <= y1; y = y + 1 {
      for x = x0; x <= x1; x = x + 1 {
        if oct.is_cell_blocked(x, y, z) {
          return false
        }
      }
    }
  }
  true
}

///|
/// Greedily inflates axis-aligned free boxes along all 6 faces along `cells`
/// to compress a voxel path into a minimal overlapping `SafeCorridor3D`.
pub fn merge_corridor_boxes(
  oct : OctreeNav,
  cells : ArrayView[(Int32, Int32, Int32)],
) -> SafeCorridor3D {
  let boxes : Array[Aabb3] = []
  let mut i = 0
  let n = cells.length()
  while i < n {
    let (cx, cy, cz) = cells[i]
    let mut x0 = cx
    let mut x1 = cx
    let mut y0 = cy
    let mut y1 = cy
    let mut z0 = cz
    let mut z1 = cz
    let mut grew = true
    while grew {
      grew = false
      if x1 + 1 < oct.nx && region_free(oct, x1 + 1, y0, z0, x1 + 1, y1, z1) {
        x1 = x1 + 1
        grew = true
      }
      if x0 - 1 >= 0 && region_free(oct, x0 - 1, y0, z0, x0 - 1, y1, z1) {
        x0 = x0 - 1
        grew = true
      }
      if y1 + 1 < oct.ny && region_free(oct, x0, y1 + 1, z0, x1, y1 + 1, z1) {
        y1 = y1 + 1
        grew = true
      }
      if y0 - 1 >= 0 && region_free(oct, x0, y0 - 1, z0, x1, y0 - 1, z1) {
        y0 = y0 - 1
        grew = true
      }
      if z1 + 1 < oct.nz && region_free(oct, x0, y0, z1 + 1, x1, y1, z1 + 1) {
        z1 = z1 + 1
        grew = true
      }
      if z0 - 1 >= 0 && region_free(oct, x0, y0, z0 - 1, x1, y1, z0 - 1) {
        z0 = z0 - 1
        grew = true
      }
    }
    let min_v = @moonmath.Vec3::new(
      oct.origin.x + Float::from_int(x0) * oct.voxel_size,
      oct.origin.y + Float::from_int(y0) * oct.voxel_size,
      oct.origin.z + Float::from_int(z0) * oct.voxel_size,
    )
    let max_v = @moonmath.Vec3::new(
      oct.origin.x + Float::from_int(x1 + 1) * oct.voxel_size,
      oct.origin.y + Float::from_int(y1 + 1) * oct.voxel_size,
      oct.origin.z + Float::from_int(z1 + 1) * oct.voxel_size,
    )
    boxes.push(Aabb3::new(min_v, max_v))
    // Skip subsequent path voxels already covered inside this inflated box.
    let mut j = i + 1
    while j < n {
      let (nx, ny, nz) = cells[j]
      if nx >= x0 && nx <= x1 && ny >= y0 && ny <= y1 && nz >= z0 && nz <= z1 {
        j = j + 1
      } else {
        break
      }
    }
    i = j
  }
  { boxes, }
}

///|
/// 3D velocity-space half-plane `{ v | (v - point) · normal >= 0 }`.
priv struct OrcaPlane3 {
  point : @moonmath.Vec3
  normal : @moonmath.Vec3
}

///|
fn v3_dot(a : @moonmath.Vec3, b : @moonmath.Vec3) -> Float {
  a.x * b.x + a.y * b.y + a.z * b.z
}

///|
fn v3_sub(a : @moonmath.Vec3, b : @moonmath.Vec3) -> @moonmath.Vec3 {
  @moonmath.Vec3::new(a.x - b.x, a.y - b.y, a.z - b.z)
}

///|
fn v3_add(a : @moonmath.Vec3, b : @moonmath.Vec3) -> @moonmath.Vec3 {
  @moonmath.Vec3::new(a.x + b.x, a.y + b.y, a.z + b.z)
}

///|
fn v3_scale(a : @moonmath.Vec3, s : Float) -> @moonmath.Vec3 {
  @moonmath.Vec3::new(a.x * s, a.y * s, a.z * s)
}

///|
fn v3_abs_sq(a : @moonmath.Vec3) -> Float {
  v3_dot(a, a)
}

///|
fn v3_norm(a : @moonmath.Vec3) -> @moonmath.Vec3 {
  let len = v3_abs_sq(a).sqrt()
  if len > 1.0e-6 {
    v3_scale(a, 1.0F / len)
  } else {
    @moonmath.Vec3::new(1.0, 0.0, 0.0)
  }
}

///|
/// Computes a 3D spherical reciprocal ORCA collision-avoidance velocity by
/// projecting `pref_vel` onto 3D velocity-obstacle half-space planes and
/// iteratively resolving violations within the `max_speed` ball.
pub fn orca_3d(
  pos : @moonmath.Vec3,
  pref_vel : @moonmath.Vec3,
  radius : Float,
  max_speed : Float,
  others : ArrayView[(@moonmath.Vec3, Float)],
  time_horizon~ : Float = 2.0,
) -> @moonmath.Vec3 {
  let tau = if time_horizon > 0.05F { time_horizon } else { 0.05F }
  let inv_tau = 1.0F / tau
  let planes : Array[OrcaPlane3] = []
  for other in others {
    let rel_pos = v3_sub(other.0, pos)
    let dist_sq = v3_abs_sq(rel_pos)
    let combined_r = radius + other.1 + 0.05F
    let combined_r_sq = combined_r * combined_r
    if dist_sq <= 1.0e-8 {
      continue
    }
    let w = v3_sub(pref_vel, v3_scale(rel_pos, inv_tau))
    if dist_sq > combined_r_sq {
      let w_len = v3_abs_sq(w).sqrt()
      let unit_w = if w_len > 1.0e-6 {
        v3_scale(w, 1.0F / w_len)
      } else {
        v3_norm(v3_sub(pos, other.0))
      }
      let dot_p = v3_dot(w, rel_pos)
      if dot_p < 0.0 && dot_p * dot_p > combined_r_sq * w_len * w_len {
        let u = v3_scale(unit_w, combined_r * inv_tau - w_len)
        planes.push({
          point: v3_add(pref_vel, v3_scale(u, 0.5F)),
          normal: unit_w,
        })
      } else {
        let n = v3_norm(v3_sub(pos, other.0))
        let min_sep_dist = dist_sq.sqrt() - combined_r
        let pt = v3_scale(n, -min_sep_dist * inv_tau)
        planes.push({ point: pt, normal: n, })
      }
    } else {
      let d = dist_sq.sqrt()
      let n = v3_scale(v3_sub(pos, other.0), 1.0F / d)
      let pen = combined_r - d
      let pt = v3_scale(n, pen * 2.0F)
      planes.push({ point: pt, normal: n, })
    }
  }
  let mut v = if v3_abs_sq(pref_vel) > max_speed * max_speed {
    v3_scale(v3_norm(pref_vel), max_speed)
  } else {
    pref_vel
  }
  // Iterative half-space projection inside the max_speed sphere (POCS).
  for _iter in 0..<8 {
    let mut moved = false
    for p in planes {
      let dist = v3_dot(v3_sub(v, p.point), p.normal)
      if dist < 0.0 {
        v = v3_sub(v, v3_scale(p.normal, dist))
        moved = true
      }
    }
    let s2 = v3_abs_sq(v)
    if s2 > max_speed * max_speed && s2 > 1.0e-6 {
      v = v3_scale(v, max_speed / s2.sqrt())
    }
    if !moved {
      break
    }
  }
  v
}
