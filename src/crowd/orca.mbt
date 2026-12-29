// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Reciprocal ORCA (RVO2) 2D velocity-space half-plane constraints solved by
// incremental 2D linear programming with infeasible minimum-penetration fallback.

///|
/// Static 2D boundary wall segment `(ax, az) -> (bx, bz)` constraining agents.
#derive(Eq, Debug)
pub(all) struct WallSegment {
  a : @moonmath.Vec2
  b : @moonmath.Vec2
}

///|
/// Oriented half-plane constraint `{ v | det(dir, v - point) >= 0 }`.
#derive(Eq, Debug)
pub(all) struct OrcaLine {
  point : @moonmath.Vec2
  dir : @moonmath.Vec2
}

///|
fn v2_det(a : @moonmath.Vec2, b : @moonmath.Vec2) -> Float {
  a.x * b.y - a.y * b.x
}

///|
fn v2_dot(a : @moonmath.Vec2, b : @moonmath.Vec2) -> Float {
  a.x * b.x + a.y * b.y
}

///|
fn v2_abs_sq(a : @moonmath.Vec2) -> Float {
  a.x * a.x + a.y * a.y
}

///|
fn v2_abs(a : @moonmath.Vec2) -> Float {
  v2_abs_sq(a).sqrt()
}

///|
fn v2_sub(a : @moonmath.Vec2, b : @moonmath.Vec2) -> @moonmath.Vec2 {
  @moonmath.Vec2::new(a.x - b.x, a.y - b.y)
}

///|
fn v2_add(a : @moonmath.Vec2, b : @moonmath.Vec2) -> @moonmath.Vec2 {
  @moonmath.Vec2::new(a.x + b.x, a.y + b.y)
}

///|
fn v2_scale(a : @moonmath.Vec2, s : Float) -> @moonmath.Vec2 {
  @moonmath.Vec2::new(a.x * s, a.y * s)
}

///|
fn v2_norm(a : @moonmath.Vec2) -> @moonmath.Vec2 {
  let len = v2_abs(a)
  if len > 1.0e-6 {
    v2_scale(a, 1.0F / len)
  } else {
    @moonmath.Vec2::new(1.0, 0.0)
  }
}

///|
fn closest_on_segment(
  p : @moonmath.Vec2,
  a : @moonmath.Vec2,
  b : @moonmath.Vec2,
) -> @moonmath.Vec2 {
  let ab = v2_sub(b, a)
  let len2 = v2_abs_sq(ab)
  if len2 < 1.0e-8 {
    return a
  }
  let raw_t = v2_dot(v2_sub(p, a), ab) / len2
  let t = if raw_t < 0.0F { 0.0F } else if raw_t > 1.0F { 1.0F } else { raw_t }
  v2_add(a, v2_scale(ab, t))
}

///|
fn linear_program1(
  lines : ArrayView[OrcaLine],
  line_no : Int32,
  radius : Float,
  opt_vel : @moonmath.Vec2,
  dir_opt : Bool,
) -> @moonmath.Vec2? {
  let ln = lines[line_no]
  let dot_p = v2_dot(ln.point, ln.dir)
  let disc = dot_p * dot_p + radius * radius - v2_abs_sq(ln.point)
  if disc < 0.0 {
    return None
  }
  let sqrt_disc = disc.sqrt()
  let mut t_left = -dot_p - sqrt_disc
  let mut t_right = -dot_p + sqrt_disc
  for i = 0; i < line_no; i = i + 1 {
    let denom = v2_det(ln.dir, lines[i].dir)
    let numer = v2_det(lines[i].dir, v2_sub(ln.point, lines[i].point))
    if denom.abs() <= 1.0e-5 {
      if numer < 0.0 {
        return None
      }
      continue
    }
    let t = numer / denom
    if denom >= 0.0 {
      if t < t_right {
        t_right = t
      }
    } else if t > t_left {
      t_left = t
    }
    if t_left > t_right {
      return None
    }
  }
  if dir_opt {
    if v2_dot(opt_vel, ln.dir) > 0.0 {
      Some(v2_add(ln.point, v2_scale(ln.dir, t_right)))
    } else {
      Some(v2_add(ln.point, v2_scale(ln.dir, t_left)))
    }
  } else {
    let mut t = v2_dot(ln.dir, v2_sub(opt_vel, ln.point))
    if t < t_left {
      t = t_left
    } else if t > t_right {
      t = t_right
    }
    Some(v2_add(ln.point, v2_scale(ln.dir, t)))
  }
}

///|
fn linear_program2(
  lines : ArrayView[OrcaLine],
  radius : Float,
  opt_vel : @moonmath.Vec2,
  dir_opt : Bool,
) -> (Int32, @moonmath.Vec2) {
  let mut res = if dir_opt {
    v2_scale(opt_vel, radius)
  } else if v2_abs_sq(opt_vel) > radius * radius {
    v2_scale(v2_norm(opt_vel), radius)
  } else {
    opt_vel
  }
  for i = 0; i < lines.length(); i = i + 1 {
    if v2_det(lines[i].dir, v2_sub(lines[i].point, res)) > 0.0 {
      match linear_program1(lines, i, radius, opt_vel, dir_opt) {
        Some(v) => res = v
        None => return (i, res)
      }
    }
  }
  (lines.length(), res)
}

///|
fn linear_program3(
  lines : ArrayView[OrcaLine],
  num_obst_lines : Int32,
  begin_line : Int32,
  radius : Float,
  init_res : @moonmath.Vec2,
) -> @moonmath.Vec2 {
  let mut res = init_res
  let mut distance : Float = 0.0
  for i = begin_line; i < lines.length(); i = i + 1 {
    if v2_det(lines[i].dir, v2_sub(lines[i].point, res)) > distance {
      let proj_lines : Array[OrcaLine] = []
      let obst_end = if num_obst_lines < i { num_obst_lines } else { i }
      for k = 0; k < obst_end; k = k + 1 {
        proj_lines.push(lines[k])
      }
      for j = num_obst_lines; j < i; j = j + 1 {
        let det = v2_det(lines[i].dir, lines[j].dir)
        let pt = if det.abs() <= 1.0e-5 {
          if v2_dot(lines[i].dir, lines[j].dir) > 0.0 {
            continue
          }
          v2_scale(v2_add(lines[i].point, lines[j].point), 0.5F)
        } else {
          let s = v2_det(lines[j].dir, v2_sub(lines[i].point, lines[j].point)) /
            det
          v2_add(lines[i].point, v2_scale(lines[i].dir, s))
        }
        let dir = v2_norm(v2_sub(lines[j].dir, lines[i].dir))
        proj_lines.push({ point: pt, dir, })
      }
      let temp = res
      let opt_dir = @moonmath.Vec2::new(-lines[i].dir.y, lines[i].dir.x)
      let (failed, next_res) = linear_program2(
        proj_lines[:],
        radius,
        opt_dir,
        true,
      )
      res = if failed < proj_lines.length() { temp } else { next_res }
      distance = v2_det(lines[i].dir, v2_sub(lines[i].point, res))
    }
  }
  res
}

///|
/// Builds the ORCA half-plane induced by one neighboring agent.
pub fn agent_orca_line(
  agent : @spec.CrowdAgent,
  other : @spec.CrowdAgent,
  time_horizon : Float,
  dt : Float,
) -> OrcaLine {
  let tau = if time_horizon > 0.05F { time_horizon } else { 0.05F }
  let inv_tau = 1.0F / tau
  let rel_pos = v2_sub(other.pos, agent.pos)
  let rel_vel = v2_sub(agent.vel, other.vel)
  let dist_sq = v2_abs_sq(rel_pos)
  let combined_r = agent.radius + other.radius
  let combined_r_sq = combined_r * combined_r
  let (dir, u) = if dist_sq > combined_r_sq {
    let w = v2_sub(rel_vel, v2_scale(rel_pos, inv_tau))
    let w_len_sq = v2_abs_sq(w)
    let dot_p = v2_dot(w, rel_pos)
    if dot_p < 0.0 && dot_p * dot_p > combined_r_sq * w_len_sq {
      let w_len = w_len_sq.sqrt()
      let unit_w = if w_len > 1.0e-6 {
        v2_scale(w, 1.0F / w_len)
      } else {
        @moonmath.Vec2::new(1.0, 0.0)
      }
      (
        @moonmath.Vec2::new(unit_w.y, -unit_w.x),
        v2_scale(unit_w, combined_r * inv_tau - w_len),
      )
    } else {
      let leg_sq = dist_sq - combined_r_sq
      let leg = if leg_sq > 0.0F { leg_sq.sqrt() } else { 0.0F }
      let d = if v2_det(rel_pos, w) > 0.0 {
        @moonmath.Vec2::new(
          (rel_pos.x * leg - rel_pos.y * combined_r) / dist_sq,
          (rel_pos.x * combined_r + rel_pos.y * leg) / dist_sq,
        )
      } else {
        @moonmath.Vec2::new(
          -(rel_pos.x * leg + rel_pos.y * combined_r) / dist_sq,
          -(-rel_pos.x * combined_r + rel_pos.y * leg) / dist_sq,
        )
      }
      let proj = v2_scale(d, v2_dot(rel_vel, d))
      (d, v2_sub(proj, rel_vel))
    }
  } else {
    let safe_dt = if dt > 1.0e-3F { dt } else { 1.0e-3F }
    let inv_dt = 1.0F / safe_dt
    let w = v2_sub(rel_vel, v2_scale(rel_pos, inv_dt))
    let w_len = v2_abs(w)
    let unit_w = if w_len > 1.0e-6 {
      v2_scale(w, 1.0F / w_len)
    } else {
      v2_norm(v2_sub(agent.pos, other.pos))
    }
    (
      @moonmath.Vec2::new(unit_w.y, -unit_w.x),
      v2_scale(unit_w, combined_r * inv_dt - w_len),
    )
  }
  let weight : Float = if other.max_speed <= 1.0e-5 { 1.0 } else { 0.5 }
  { point: v2_add(agent.vel, v2_scale(u, weight)), dir, }
}

///|
/// Solves 2D ORCA velocity selection given neighbor agents and static walls.
pub fn orca_with_walls(
  agent : @spec.CrowdAgent,
  others : ArrayView[@spec.CrowdAgent],
  walls : ArrayView[WallSegment],
  dt : Float,
  time_horizon~ : Float = 2.0,
) -> @moonmath.Vec2 {
  let lines : Array[OrcaLine] = []
  let safe_dt = if dt > 1.0e-3F { dt } else { 1.0e-3F }
  // Hard non-reciprocal static wall constraints go first.
  for w in walls {
    let cp = closest_on_segment(agent.pos, w.a, w.b)
    let diff = v2_sub(agent.pos, cp)
    let d2 = v2_abs_sq(diff)
    let clear = agent.radius + 0.05F
    if d2 <
      (clear + agent.max_speed * time_horizon) *
      (clear + agent.max_speed * time_horizon) &&
      d2 > 1.0e-8 {
      let d = d2.sqrt()
      let n = v2_scale(diff, 1.0F / d)
      // Outward normal is `n`; feasible half-plane requires `v · n >= min_vn`.
      let dir = @moonmath.Vec2::new(n.y, -n.x)
      let pen = clear - d
      let raw_vn = if pen > 0.0F { pen / safe_dt } else { -pen / time_horizon }
      let min_vn = if raw_vn > agent.max_speed {
        agent.max_speed
      } else {
        raw_vn
      }
      let pt = v2_scale(n, min_vn)
      lines.push({ point: pt, dir, })
    }
  }
  let num_wall_lines = lines.length()
  for other in others {
    if other.id == agent.id {
      continue
    }
    lines.push(agent_orca_line(agent, other, time_horizon, safe_dt))
  }
  let (fail_idx, res) = linear_program2(
    lines[:],
    agent.max_speed,
    agent.pref_vel,
    false,
  )
  let mut out = if fail_idx < lines.length() {
    linear_program3(lines[:], num_wall_lines, fail_idx, agent.max_speed, res)
  } else {
    res
  }
  // Ensure strict clamp to max_speed.
  let s2 = v2_abs_sq(out)
  if s2 > agent.max_speed * agent.max_speed && s2 > 1.0e-6 {
    out = v2_scale(out, agent.max_speed / s2.sqrt())
  }
  out
}
