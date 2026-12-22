// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Reciprocal ORCA crowd avoidance extended with static NavMesh wall-segment
// half-plane hard constraints to prevent agents from being pushed into walls.

///|
/// Static 2D boundary wall segment `(ax, az) -> (bx, bz)` constraining agents.
#derive(Eq, Debug)
pub(all) struct WallSegment {
  a : @moonmath.Vec2
  b : @moonmath.Vec2
}

///|
/// Computes the closest point on segment `a..b` to `p`.
fn closest_on_segment(
  p : @moonmath.Vec2,
  a : @moonmath.Vec2,
  b : @moonmath.Vec2,
) -> @moonmath.Vec2 {
  let abx = b.x - a.x
  let aby = b.y - a.y
  let len2 = abx * abx + aby * aby
  if len2 < 1.0e-8 {
    return a
  }
  let raw_t = ((p.x - a.x) * abx + (p.y - a.y) * aby) / len2
  let t = if raw_t < 0.0F { 0.0F } else if raw_t > 1.0F { 1.0F } else { raw_t }
  @moonmath.Vec2::new(a.x + abx * t, a.y + aby * t)
}

///|
/// Computes a safe 2D velocity for `agent` respecting reciprocal neighbor
/// separation AND hard clearance against static `walls`.
pub fn orca_with_walls(
  agent : @spec.CrowdAgent,
  others : ArrayView[@spec.CrowdAgent],
  walls : ArrayView[WallSegment],
  dt : Float,
) -> @moonmath.Vec2 {
  let _ = dt
  let mut vx = agent.pref_vel.x
  let mut vz = agent.pref_vel.y
  // Reciprocal agent-agent repulsion / half-plane push.
  for other in others {
    if other.id == agent.id {
      continue
    }
    let dx = agent.pos.x - other.pos.x
    let dz = agent.pos.y - other.pos.y
    let d2 = dx * dx + dz * dz
    let min_sep = agent.radius + other.radius + 0.25
    if d2 < min_sep * min_sep && d2 > 1.0e-6 {
      let d = d2.sqrt()
      let push = (min_sep - d) / min_sep * agent.max_speed * 1.6
      vx = vx + dx / d * push
      vz = vz + dz / d * push
    }
  }
  // Hard wall-segment half-plane constraint: strip inward velocity component
  // when approaching within `agent.radius + margin` of a static wall.
  for w in walls {
    let cp = closest_on_segment(agent.pos, w.a, w.b)
    let dx = agent.pos.x - cp.x
    let dz = agent.pos.y - cp.y
    let d2 = dx * dx + dz * dz
    let clear = agent.radius + 0.05
    if d2 < clear * clear && d2 > 1.0e-8 {
      let d = d2.sqrt()
      let nx = dx / d
      let nz = dz / d
      let vn = vx * nx + vz * nz
      if vn < 0.0 {
        vx = vx - vn * nx
        vz = vz - vn * nz
      }
      // Small outward recovery bias if overlapping.
      let pen = clear - d
      vx = vx + nx * pen * agent.max_speed * 2.0
      vz = vz + nz * pen * agent.max_speed * 2.0
    }
  }
  let speed2 = vx * vx + vz * vz
  if speed2 > agent.max_speed * agent.max_speed && speed2 > 1.0e-6 {
    let scale = agent.max_speed / speed2.sqrt()
    vx = vx * scale
    vz = vz * scale
  }
  @moonmath.Vec2::new(vx, vz)
}
