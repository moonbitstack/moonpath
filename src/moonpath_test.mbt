///|
test "grid navmesh astar around wall and funnel waypoints" {
  let blocked = [(2, 0), (2, 1), (2, 2), (2, 3)]
  let mesh = @moonpath.build_grid(5, 5, 1.0, blocked)
  assert_eq(mesh.polys.length(), 21)

  let start = @moonmath.Vec3::new(0.5, 0.0, 0.5)
  let goal = @moonmath.Vec3::new(4.5, 0.0, 0.5)
  let sp = @moonpath.find_poly(mesh, start).unwrap()
  let gp = @moonpath.find_poly(mesh, goal).unwrap()
  let poly_path = @query.find_poly_path(mesh, sp, gp).unwrap()
  assert_eq(poly_path.length(), 13)

  let pts = @moonpath.find_path(mesh, start, goal)
  assert_true(pts.length() >= 2 && pts.length() < poly_path.length())
  assert_eq(pts[0], start)
  assert_eq(pts[pts.length() - 1], goal)
}

///|
test "orca crowd avoidance separates head-on agents" {
  let a1 : @spec.CrowdAgent = {
    id: 0,
    pos: @moonmath.Vec2::new(0.0, 0.0),
    vel: @moonmath.Vec2::new(1.0, 0.0),
    pref_vel: @moonmath.Vec2::new(1.0, 0.0),
    radius: 0.5,
    max_speed: 2.0,
  }
  let a2 : @spec.CrowdAgent = {
    id: 1,
    pos: @moonmath.Vec2::new(1.0, 0.1),
    vel: @moonmath.Vec2::new(-1.0, 0.0),
    pref_vel: @moonmath.Vec2::new(-1.0, 0.0),
    radius: 0.5,
    max_speed: 2.0,
  }
  let crowd = @crowd.Crowd::new([a1, a2])
  let model = @crowd.OrcaAvoidance::new()
  crowd.step(0.1, model)
  let dx = a2.pos.x - a1.pos.x
  let dz = a2.pos.y - a1.pos.y
  let dist = (dx * dx + dz * dz).sqrt()
  assert_true(dist > 1.0)
}
