// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

///|
test "Wave4: 3D multi-layer bake, TileCache, SlicedPathQuery, raycast, Theta*, FlowField, ORCA walls, OctreeNav" {
  // PT03: Multi-layer 3D triangle mesh (ground y=0 + bridge y=3.0) bakes 2 vertical layers
  let tris = [
    @build.Triangle3::new(
      @moonmath.Vec3::new(0.0, 0.0, 0.0),
      @moonmath.Vec3::new(0.0, 0.0, 2.0),
      @moonmath.Vec3::new(2.0, 0.0, 0.0),
    ),
    @build.Triangle3::new(
      @moonmath.Vec3::new(0.0, 3.0, 0.0),
      @moonmath.Vec3::new(0.0, 3.0, 2.0),
      @moonmath.Vec3::new(2.0, 3.0, 0.0),
    ),
  ]
  let cfg : @build.VoxelConfig = {
    cell_size: 1.0,
    cell_height: 0.5,
    walkable_slope_deg: 45.0,
  }
  let multi = @build.build_from_triangles(
    tris[:],
    cfg,
    agent_height=1.5,
    agent_radius=0.0,
    max_climb=0.5,
  )
  let mut has_low = false
  let mut has_high = false
  for p in multi.polys {
    if p.center.y < 1.0 {
      has_low = true
    } else if p.center.y > 2.0 {
      has_high = true
    }
  }
  assert_true(has_low && has_high)

  // PT04: TileCache dynamic box obstacle blocks center cell & OffMeshLink bridges gap
  let tc = @build.TileCache::new(5, 3, 1.0)
  let box_id = tc.add_box(2.0, 0.0, 3.0, 3.0)
  let m_blocked = tc.rebuild()
  assert_true(m_blocked.polys.length() < 15)
  tc.remove_obstacle(box_id)
  let m_open = tc.rebuild()
  assert_eq(m_open.polys.length(), 15)

  // PT05 & PT07: SlicedPathQuery matches find_poly_path; raycast & move_along_surface stay inside mesh
  let sp = @moonpath.find_poly(m_open, @moonmath.Vec3::new(0.5, 0.0, 0.5)).unwrap()
  let gp = @moonpath.find_poly(m_open, @moonmath.Vec3::new(4.5, 0.0, 2.5)).unwrap()
  let exact = @query.find_poly_path(m_open, sp, gp).unwrap()
  let sq = @query.SlicedPathQuery::start(m_open, sp, gp)
  let mut guard_it = 0
  while !sq.step(2) && guard_it < 100 {
    guard_it = guard_it + 1
  }
  assert_eq(sq.path().unwrap(), exact)
  let hit = @query.raycast(
    m_open,
    sp,
    @moonmath.Vec3::new(0.5, 0.0, 0.5),
    @moonmath.Vec3::new(0.5, 0.0, 10.0),
  )
  assert_true(hit.hit)
  let (slid, _) = @query.move_along_surface(
    m_open,
    sp,
    @moonmath.Vec3::new(0.5, 0.0, 0.5),
    @moonmath.Vec3::new(2.5, 0.0, 10.0),
  )
  assert_true(slid.z <= 3.0)
  assert_true(
    @query.distance_to_wall(m_open, sp, @moonmath.Vec3::new(0.5, 0.0, 0.5)) <
    1.0,
  )

  // PT08: Theta* any-angle path and FlowField gradient
  let tp = @query.theta_star(8, 8, [], (0, 0), (7, 7)).unwrap()
  assert_eq(tp[0], (0, 0))
  assert_eq(tp[tp.length() - 1], (7, 7))
  assert_eq(tp.length(), 2) // Straight line-of-sight!
  let ff = @query.FlowField::build(5, 5, [], (4, 4))
  assert_eq(ff.cost(4, 4), 0.0)
  assert_eq(ff.cost(0, 0), 8.0)
  let dir = ff.direction(3, 4)
  assert_true(dir.x > 0.5)

  // PT09 & PT10: Static-wall ORCA zeroes inward velocity; CrowdCorridor & formations
  let agent : @spec.CrowdAgent = {
    id: 0,
    pos: @moonmath.Vec2::new(0.3, 0.5),
    vel: @moonmath.Vec2::new(0.0, 0.0),
    pref_vel: @moonmath.Vec2::new(-2.0, 0.0),
    radius: 0.4,
    max_speed: 2.0,
  }
  let wall : @crowd.WallSegment = {
    a: @moonmath.Vec2::new(0.0, -5.0),
    b: @moonmath.Vec2::new(0.0, 5.0),
  }
  let v_safe = @crowd.orca_with_walls(agent, [], [wall], 0.05)
  assert_true(v_safe.x >= 0.0)
  let cor = @crowd.CrowdCorridor::new([0, 1, 2])
  cor.advance(1)
  assert_eq(cor.remaining(), [1, 2])
  assert_eq(
    @crowd.formation_offsets(@crowd.FormationKind::Wedge, 4).length(),
    4,
  )

  // PT11 & PT12: 3D OctreeNav SafeCorridor3D avoids obstacle; orca_3d separates; wireframe
  let oct = @octree.OctreeNav::new(
    @moonmath.Vec3::new(0.0, 0.0, 0.0),
    1.0,
    5,
    5,
    5,
  )
  let obs = @octree.Aabb3::new(
    @moonmath.Vec3::new(2.0, 0.0, 0.0),
    @moonmath.Vec3::new(3.0, 5.0, 3.0),
  )
  oct.add_obstacle(obs)
  let sc = oct
    .find_corridor(
      @moonmath.Vec3::new(0.5, 1.5, 0.5),
      @moonmath.Vec3::new(4.5, 1.5, 0.5),
    )
    .unwrap()
  for b in sc.boxes() {
    assert_false(b.intersects(obs))
  }
  let v3 = @octree.orca_3d(
    @moonmath.Vec3::new(0.0, 0.0, 0.0),
    @moonmath.Vec3::new(1.0, 0.0, 0.0),
    0.5,
    2.0,
    [(@moonmath.Vec3::new(0.8, 0.0, 0.0), 0.5)],
  )
  assert_true(v3.x < 1.0)
  assert_true(@moonpath.export_wireframe(m_open).length() == 60)
}
