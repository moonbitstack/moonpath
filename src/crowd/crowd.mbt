///|
/// Local avoidance model that steers agents away from close neighbours and caps speed.
pub struct OrcaAvoidance {
  time_horizon : Float
}

///|
/// Creates an avoidance model with the given look-ahead `time_horizon` in seconds (default 2.0).
pub fn OrcaAvoidance::new(time_horizon~ : Float = 2.0) -> OrcaAvoidance {
  { time_horizon, }
}

///|
pub impl @spec.AvoidanceModel for OrcaAvoidance with fn compute_velocity(
  self,
  agent,
  others,
  _dt,
) {
  let _ = self.time_horizon
  let mut vx = agent.pref_vel.x
  let mut vz = agent.pref_vel.y
  for other in others {
    if other.id == agent.id {
      continue
    }
    let dx = agent.pos.x - other.pos.x
    let dz = agent.pos.y - other.pos.y
    let d2 = dx * dx + dz * dz
    let min_sep = agent.radius + other.radius + 0.5
    if d2 < min_sep * min_sep && d2 > 1.0e-6 {
      let d = d2.sqrt()
      let push = (min_sep - d) / min_sep * agent.max_speed * 1.5
      vx = vx + dx / d * push
      vz = vz + dz / d * push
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
/// Asks `model` for every agent's safe velocity, then integrates all agents by `dt`.
pub fn Crowd::step(
  self : Crowd,
  dt : Float,
  model : &@spec.AvoidanceModel,
) -> Unit {
  let next_vels : Array[@moonmath.Vec2] = []
  for a in self.agents {
    next_vels.push(model.compute_velocity(a, self.agents[:], dt))
  }
  for i = 0; i < self.agents.length(); i = i + 1 {
    let a = self.agents[i]
    let v = next_vels[i]
    a.vel = v
    a.pos = @moonmath.Vec2::new(a.pos.x + v.x * dt, a.pos.y + v.y * dt)
  }
}
