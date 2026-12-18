///|
/// Advances one crowd step with the library's OrcaAvoidance model.
/// Input records are `id,x,z,gx,gz,radius,max_speed` separated by `;`.
/// Obstacles are static `x,z,radius` records separated by `;`; they enter the
/// step as zero-speed agents so the same avoidance model steers around them,
/// and are left out of the returned state.
/// Returns `id,x,z,vx,vz` records separated by `;`.
#export_name("moonpath_crowd_step")
pub fn crowd_step(
  state : String,
  dt : Double,
  horizon : Double,
  obstacles : String,
) -> String {
  let agents : Array[@spec.CrowdAgent] = []
  let mut moving = 0
  if state.length() > 0 {
    for record in split_text(state, ';') {
      if record.length() == 0 {
        continue
      }
      let f = split_text(record, ',')
      if f.length() < 7 {
        continue
      }
      let x = Float::from_double(parse_double_text(f[1]))
      let z = Float::from_double(parse_double_text(f[2]))
      let gx = Float::from_double(parse_double_text(f[3]))
      let gz = Float::from_double(parse_double_text(f[4]))
      let radius = Float::from_double(parse_double_text(f[5]))
      let max_speed = Float::from_double(parse_double_text(f[6]))
      let dx = gx - x
      let dz = gz - z
      let dist = (dx * dx + dz * dz).sqrt()
      let mut speed = dist * 2.4
      if speed > max_speed {
        speed = max_speed
      }
      let pref = if dist > 0.0001 {
        @moonmath.Vec2::new(dx / dist * speed, dz / dist * speed)
      } else {
        @moonmath.Vec2::new(0.0, 0.0)
      }
      agents.push({
        id: parse_int_text(f[0]),
        pos: @moonmath.Vec2::new(x, z),
        vel: @moonmath.Vec2::new(0.0, 0.0),
        pref_vel: pref,
        radius,
        max_speed,
      })
      moving = moving + 1
    }
  }
  if obstacles.length() > 0 {
    let mut idx = 0
    for record in split_text(obstacles, ';') {
      if record.length() == 0 {
        continue
      }
      let f = split_text(record, ',')
      if f.length() < 3 {
        continue
      }
      agents.push({
        id: 100000 + idx,
        pos: @moonmath.Vec2::new(
          Float::from_double(parse_double_text(f[0])),
          Float::from_double(parse_double_text(f[1])),
        ),
        vel: @moonmath.Vec2::new(0.0, 0.0),
        pref_vel: @moonmath.Vec2::new(0.0, 0.0),
        radius: Float::from_double(parse_double_text(f[2])),
        max_speed: 0.0,
      })
      idx = idx + 1
    }
  }
  let crowd = @crowd.Crowd::new(agents)
  let model = @crowd.OrcaAvoidance::new(
    time_horizon=Float::from_double(horizon),
  )
  crowd.step(Float::from_double(dt), model)
  let buf = StringBuilder()
  for i = 0; i < moving; i = i + 1 {
    if i > 0 {
      buf.write_string(";")
    }
    let a = agents[i]
    buf.write_string(a.id.to_string())
    buf.write_string(",")
    buf.write_string(a.pos.x.to_string())
    buf.write_string(",")
    buf.write_string(a.pos.y.to_string())
    buf.write_string(",")
    buf.write_string(a.vel.x.to_string())
    buf.write_string(",")
    buf.write_string(a.vel.y.to_string())
  }
  buf.to_string()
}
