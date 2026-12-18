///|
test "grid builder links walkable neighbours and skips blocked cells" {
  let mesh = @moonpath.build_grid(3, 2, 1.0, [(1, 0)])
  assert_eq(mesh.polys.length(), 5)
  let ids : Array[Int32] = []
  for p in mesh.polys {
    ids.push(p.id)
  }
  assert_eq(ids, [0, 1, 2, 3, 4])
  for p in mesh.polys {
    assert_eq(p.verts.length(), 4)
    assert_eq(p.area, 0)
    for n in p.neighbors {
      assert_true(n >= 0 && n < mesh.polys.length())
      assert_true(mesh.polys[n].neighbors.contains(p.id))
    }
  }
  let corner = mesh.polys[1]
  assert_eq(corner.center.x, 2.5)
  assert_eq(corner.center.z, 0.5)
}

///|
test "find_poly resolves exact cell centres and empty meshes yield None" {
  let blocked = [(2, 0), (2, 1), (2, 2), (2, 3)]
  let mesh = @moonpath.build_grid(5, 5, 1.0, blocked)
  assert_eq(
    @moonpath.find_poly(mesh, @moonmath.Vec3::new(0.5, 0.0, 0.5)),
    Some(0),
  )
  match @moonpath.find_poly(mesh, @moonmath.Vec3::new(4.5, 0.0, 4.5)) {
    Some(id) => assert_true(id >= 0 && id < mesh.polys.length())
    None => fail("expected a polygon for a walkable cell")
  }
  let empty = @moonpath.build_grid(1, 1, 1.0, [(0, 0)])
  assert_eq(
    @moonpath.find_poly(empty, @moonmath.Vec3::new(0.5, 0.0, 0.5)),
    None,
  )
}

///|
test "find_poly_path rejects invalid ids and handles trivial corridors" {
  let blocked = [(2, 0), (2, 1), (2, 2), (2, 3)]
  let mesh = @moonpath.build_grid(5, 5, 1.0, blocked)
  assert_eq(@query.find_poly_path(mesh, -1, 0), None)
  assert_eq(@query.find_poly_path(mesh, 0, 999), None)
  assert_eq(@query.find_poly_path(mesh, -2, 999), None)
  assert_eq(@query.find_poly_path(mesh, 4, 4), Some([4]))
  let corridor = @query.find_poly_path(mesh, 0, 3).unwrap()
  assert_eq(corridor.length(), 13)
  assert_eq(corridor[0], 0)
  assert_eq(corridor[corridor.length() - 1], 3)
}

///|
pub struct AreaOneDiscount {}

///|
pub fn AreaOneDiscount::new() -> AreaOneDiscount {
  AreaOneDiscount::{ }
}

///|
pub impl @spec.AreaCostFilter for AreaOneDiscount with fn cost(_self, area) {
  if area == 1 {
    0.1
  } else {
    1.0
  }
}

///|
test "area cost filter changes which corridor is cheapest" {
  let p0 : @spec.NavPoly = {
    id: 0,
    verts: [],
    neighbors: [1, 2],
    area: 0,
    center: @moonmath.Vec3::new(0.0, 0.0, 0.0),
  }
  let p1 : @spec.NavPoly = {
    id: 1,
    verts: [],
    neighbors: [0, 2],
    area: 1,
    center: @moonmath.Vec3::new(1.0, 0.0, 0.0),
  }
  let p2 : @spec.NavPoly = {
    id: 2,
    verts: [],
    neighbors: [0, 1],
    area: 0,
    center: @moonmath.Vec3::new(6.0, 0.0, 0.0),
  }
  let mesh : @spec.NavMesh = { polys: [p0, p1, p2], }
  let f = AreaOneDiscount::new()
  assert_eq(@spec.AreaCostFilter::cost(f, 1), 0.1)
  let discounted = @query.find_poly_path(mesh, 0, 2, filter=f).unwrap()
  assert_eq(discounted, [0, 1, 2])
}

///|
test "smooth_funnel keeps endpoints and inserts interior centres" {
  let mesh = @moonpath.build_grid(3, 1, 1.0, [])
  let start = @moonmath.Vec3::new(0.5, 0.0, 0.5)
  let goal = @moonmath.Vec3::new(2.5, 0.0, 0.5)
  let empty : Array[Int32] = []
  assert_eq(@query.smooth_funnel(mesh, empty[:], start, goal).length(), 0)
  let one = [1]
  assert_eq(@query.smooth_funnel(mesh, one[:], start, goal).length(), 2)
  let three = [0, 1, 2]
  let pts = @query.smooth_funnel(mesh, three[:], start, goal)
  assert_eq(pts.length(), 3)
  assert_eq(pts[0].x, 0.5)
  assert_eq(pts[1].x, 1.5)
  assert_eq(pts[1].z, 0.5)
  assert_eq(pts[2].x, 2.5)
}

///|
test "find_path returns exact endpoints and handles unreachable ground" {
  let blocked = [(2, 0), (2, 1), (2, 2), (2, 3)]
  let mesh = @moonpath.build_grid(5, 5, 1.0, blocked)
  let start = @moonmath.Vec3::new(0.5, 0.0, 0.5)
  let goal = @moonmath.Vec3::new(4.5, 0.0, 0.5)
  let pts = @moonpath.find_path(mesh, start, goal)
  assert_true(pts.length() >= 2)
  assert_eq(pts[0].x, 0.5)
  assert_eq(pts[0].z, 0.5)
  assert_eq(pts[pts.length() - 1].x, 4.5)
  assert_eq(pts[pts.length() - 1].z, 0.5)
  let closed_mesh = @moonpath.build_grid(2, 2, 1.0, [
    (0, 0),
    (0, 1),
    (1, 0),
    (1, 1),
  ])
  assert_eq(@moonpath.find_path(closed_mesh, start, goal).length(), 0)
}

///|
test "single agent follows preferred velocity up to max speed" {
  let a : @spec.CrowdAgent = {
    id: 0,
    pos: @moonmath.Vec2::new(0.0, 0.0),
    vel: @moonmath.Vec2::new(0.0, 0.0),
    pref_vel: @moonmath.Vec2::new(10.0, 0.0),
    radius: 0.5,
    max_speed: 2.0,
  }
  let crowd = @crowd.Crowd::new([a])
  let model = @crowd.OrcaAvoidance::new(time_horizon=1.5)
  crowd.step(0.5, model)
  assert_true(a.pos.x > 0.99 && a.pos.x < 1.01)
  assert_true(a.vel.x > 1.99 && a.vel.x < 2.01)
  assert_eq(a.pos.y, 0.0)
}

///|
test "agents sharing an id do not push each other apart" {
  let a : @spec.CrowdAgent = {
    id: 7,
    pos: @moonmath.Vec2::new(0.0, 0.0),
    vel: @moonmath.Vec2::new(0.0, 0.0),
    pref_vel: @moonmath.Vec2::new(1.0, 0.0),
    radius: 0.5,
    max_speed: 2.0,
  }
  let b : @spec.CrowdAgent = {
    id: 7,
    pos: @moonmath.Vec2::new(0.2, 0.0),
    vel: @moonmath.Vec2::new(0.0, 0.0),
    pref_vel: @moonmath.Vec2::new(1.0, 0.0),
    radius: 0.5,
    max_speed: 2.0,
  }
  let crowd = @crowd.Crowd::new([a, b])
  let model = @crowd.OrcaAvoidance::new()
  crowd.step(0.1, model)
  assert_true(a.pos.x > 0.05 && a.pos.x < 0.15)
  assert_true(b.pos.x > 0.25 && b.pos.x < 0.35)
  assert_eq(a.pos.y, 0.0)
}

///|
test "laws accept boundary inputs and reject violations" {
  assert_true(@laws.law_voxel_cell_nonneg(0, 0))
  assert_true(!@laws.law_voxel_cell_nonneg(-1, 0))
  assert_true(!@laws.law_voxel_cell_nonneg(0, -1))
  assert_true(@laws.law_poly_min_verts(3))
  assert_true(!@laws.law_poly_min_verts(2))
  assert_true(@laws.law_path_len_bound(0, 0))
  assert_true(@laws.law_path_len_bound(5, 5))
  assert_true(!@laws.law_path_len_bound(6, 5))
  assert_true(@laws.law_agent_radius_pos(1))
  assert_true(!@laws.law_agent_radius_pos(0))
  assert_true(@laws.law_grid_index_bounds(0, 0, 1, 1))
  assert_true(@laws.law_grid_index_bounds(2, 3, 4, 5))
  assert_true(!@laws.law_grid_index_bounds(4, 0, 4, 5))
  assert_true(!@laws.law_grid_index_bounds(0, 0, 0, 5))
}
