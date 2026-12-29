///|
/// Local avoidance model using true 2D ORCA velocity-space linear programming.
pub struct OrcaAvoidance {
  time_horizon : Float
  walls : Array[WallSegment]
}

///|
/// Creates an avoidance model with the given look-ahead `time_horizon` in seconds (default 2.0).
pub fn OrcaAvoidance::new(
  time_horizon~ : Float = 2.0,
  walls~ : Array[WallSegment] = [],
) -> OrcaAvoidance {
  { time_horizon, walls, }
}

///|
pub impl @spec.AvoidanceModel for OrcaAvoidance with fn compute_velocity(
  self,
  agent,
  others,
  dt,
) {
  orca_with_walls(
    agent,
    others,
    self.walls[:],
    dt,
    time_horizon=self.time_horizon,
  )
}

///|
/// Extracts outer non-shared boundary wall segments from a 2D/3D `NavMesh`.
pub fn extract_boundary_walls(mesh : @spec.NavMesh) -> Array[WallSegment] {
  let edge_count : Map[(Int32, Int32, Int32, Int32), Int32] = Map([])
  let q = fn(v : Float) -> Int32 { (v * 1000.0F).round().to_int() }
  let key = fn(
    a : @moonmath.Vec3,
    b : @moonmath.Vec3,
  ) -> (Int32, Int32, Int32, Int32) {
    let ax = q(a.x)
    let az = q(a.z)
    let bx = q(b.x)
    let bz = q(b.z)
    if ax < bx || (ax == bx && az <= bz) {
      (ax, az, bx, bz)
    } else {
      (bx, bz, ax, az)
    }
  }
  for p in mesh.polys {
    let n = p.verts.length()
    for i = 0; i < n; i = i + 1 {
      let k = key(p.verts[i], p.verts[(i + 1) % n])
      edge_count[k] = edge_count.get(k).unwrap_or(0) + 1
    }
  }
  let walls : Array[WallSegment] = []
  for p in mesh.polys {
    let n = p.verts.length()
    for i = 0; i < n; i = i + 1 {
      let a = p.verts[i]
      let b = p.verts[(i + 1) % n]
      let k = key(a, b)
      if edge_count.get(k).unwrap_or(0) == 1 {
        walls.push({
          a: @moonmath.Vec2::new(a.x, a.z),
          b: @moonmath.Vec2::new(b.x, b.z),
        })
      }
    }
  }
  walls
}

///|
/// A set of agents advanced together by one shared avoidance model.
pub struct Crowd {
  agents : Array[@spec.CrowdAgent]
}

///|
/// Wraps the given agents into a crowd.
pub fn Crowd::new(agents : Array[@spec.CrowdAgent]) -> Crowd {
  { agents, }
}

///|
/// Asks `model` for every agent's safe velocity (using local neighbor culling
/// when the crowd grows large), then integrates all agents by `dt`.
pub fn Crowd::step(
  self : Crowd,
  dt : Float,
  model : &@spec.AvoidanceModel,
) -> Unit {
  let n = self.agents.length()
  let next_vels : Array[@moonmath.Vec2] = []
  let culled : Array[@spec.CrowdAgent] = []
  for i = 0; i < n; i = i + 1 {
    let a = self.agents[i]
    if n <= 32 {
      next_vels.push(model.compute_velocity(a, self.agents[:], dt))
    } else {
      culled.clear()
      let r = a.radius * 8.0F + a.max_speed * 2.5F
      let r2 = r * r
      for j = 0; j < n; j = j + 1 {
        if j == i {
          continue
        }
        let o = self.agents[j]
        let dx = o.pos.x - a.pos.x
        let dy = o.pos.y - a.pos.y
        if dx * dx + dy * dy <= r2 {
          culled.push(o)
        }
      }
      next_vels.push(model.compute_velocity(a, culled[:], dt))
    }
  }
  for i = 0; i < n; i = i + 1 {
    let a = self.agents[i]
    let v = next_vels[i]
    a.vel = v
    a.pos = @moonmath.Vec2::new(a.pos.x + v.x * dt, a.pos.y + v.y * dt)
  }
}
