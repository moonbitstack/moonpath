///|
fn polyline_len(pts : ArrayView[@moonmath.Vec3]) -> Double {
  let mut s = 0.0
  for i = 0; i + 1 < pts.length(); i = i + 1 {
    let dx = (pts[i + 1].x - pts[i].x).to_double()
    let dy = (pts[i + 1].y - pts[i].y).to_double()
    let dz = (pts[i + 1].z - pts[i].z).to_double()
    s = s + (dx * dx + dy * dy + dz * dz).sqrt()
  }
  s
}

///|
test "SOTA: AreaMaskFilter routes around excluded water flags" {
  let mesh = @moonpath.build_grid(3, 2, 1.0, [])
  // Row 0 middle cell (id 1) marked as water (flag bit 2).
  let flags : Array[UInt32] = [1U, 2U, 1U, 1U, 1U, 1U]
  let f = @spec.DefaultAreaCost::with_flags(1U, 2U)
  let path = @query.find_poly_path_masked(mesh, 0, 2, flags[:], f, f).unwrap()
  assert_false(path.contains(1))
  assert_eq(path[0], 0)
  assert_eq(path[path.length() - 1], 2)
}

///|
test "SOTA: polygon merging, contour simplification, and detail mesh" {
  let merged = @build.merge_grid_polys(12, 12, 1.0, [])
  assert_eq(merged.polys.length(), 1)
  let split = @build.merge_grid_polys(6, 4, 1.0, [(3, 0), (3, 1)])
  assert_true(split.polys.length() < 22)
  for p in split.polys {
    for n in p.neighbors {
      assert_true(split.polys[n].neighbors.contains(p.id))
    }
  }
  let line = [
    @moonmath.Vec2::new(0.0, 0.0),
    @moonmath.Vec2::new(1.0, 0.01),
    @moonmath.Vec2::new(2.0, 0.0),
    @moonmath.Vec2::new(3.0, 2.0),
  ]
  let simp = @build.douglas_peucker(line[:], 0.1)
  assert_eq(simp.length(), 3)
  let tris = [
    @build.Triangle3::new(
      @moonmath.Vec3::new(0.0, 0.0, 0.0),
      @moonmath.Vec3::new(0.0, 0.0, 4.0),
      @moonmath.Vec3::new(4.0, 0.0, 0.0),
    ),
    @build.Triangle3::new(
      @moonmath.Vec3::new(0.0, 3.0, 0.0),
      @moonmath.Vec3::new(0.0, 3.0, 4.0),
      @moonmath.Vec3::new(4.0, 3.0, 0.0),
    ),
  ]
  let hf = @build.voxelize_triangles(tris[:], {
    cell_size: 1.0,
    cell_height: 0.5,
    walkable_slope_deg: 45.0,
  })
  let chf = @build.build_compact_heightfield(hf, agent_height=1.5)
  let pm = @build.build_poly_mesh(chf)
  assert_true(pm.polys.length() >= 2 && pm.polys.length() < 24)
  let dm = @build.build_detail_mesh(pm, chf)
  assert_eq(dm.samples.length(), pm.polys.length())
}

///|
test "SOTA: dirty TileCache rebuilds only impacted tiles on 64x64 grid" {
  let tc = @build.TileCache::new_tiled(64, 64, 1.0, tile_size=8)
  let _ = tc.rebuild()
  assert_eq(tc.dirty_count(), 0)
  let bid = tc.add_box(10.0, 10.0, 11.0, 11.0)
  assert_true(tc.dirty_count() >= 1 && tc.dirty_count() <= 4)
  let _ = tc.rebuild()
  assert_true(tc.last_rebuilt_tiles() >= 1 && tc.last_rebuilt_tiles() <= 4)
  tc.remove_obstacle(bid)
  assert_true(tc.dirty_count() >= 1 && tc.dirty_count() <= 4)
  tc.add_link_ex(0, 10, bidirectional=true, radius=0.8, area=2)
  assert_eq(tc.links.length(), 1)
}

///|
test "SOTA: BVH lookup, true 3D funnel pulling shorter path, SlicedPathQuery" {
  let blocked = [(2, 0), (2, 1), (2, 2), (2, 3)]
  let mesh = @moonpath.build_grid(5, 5, 1.0, blocked)
  let bvh = @query.build_nav_bvh(mesh)
  let start = @moonmath.Vec3::new(0.5, 0.0, 0.5)
  let goal = @moonmath.Vec3::new(4.5, 0.0, 0.5)
  let sp = @query.find_poly_bvh(mesh, bvh, start).unwrap()
  let gp = @query.find_poly_bvh(mesh, bvh, goal).unwrap()
  assert_eq(sp, 0)
  assert_eq(gp, 3)
  let (np, proj) = @query.find_nearest_point_bvh(mesh, bvh, goal).unwrap()
  assert_eq(np, 3)
  assert_eq(proj.y, 0.0)
  let corridor = @query.find_poly_path(mesh, sp, gp).unwrap()
  let portals = @query.extract_portals(mesh, corridor[:])
  assert_eq(portals.length(), corridor.length() - 1)
  let funnel = @query.smooth_funnel(mesh, corridor[:], start, goal)
  let centers : Array[@moonmath.Vec3] = [start]
  for i = 1; i + 1 < corridor.length(); i = i + 1 {
    centers.push(mesh.polys[corridor[i]].center)
  }
  centers.push(goal)
  let len_f = polyline_len(funnel[:])
  let len_c = polyline_len(centers[:])
  assert_true(len_f < len_c * 0.85)
  let sq = @query.SlicedPathQuery::start_with_filter(
    mesh,
    sp,
    gp,
    @spec.DefaultAreaCost::new(),
  )
  let mut guard_it = 0
  while !sq.step(3) && guard_it < 100 {
    guard_it = guard_it + 1
  }
  assert_eq(sq.path().unwrap(), corridor)
}

///|
test "SOTA: LazyTheta*, JPS differential vs 8-neighbor A*, and HPA*" {
  let blocked : Array[(Int32, Int32)] = []
  for y = 2; y < 14; y = y + 1 {
    blocked.push((8, y))
  }
  for y = 0; y < 10; y = y + 1 {
    blocked.push((16, y))
  }
  let (t_path, t_los) = @query.theta_star_stats(
    24,
    24,
    blocked[:],
    (1, 1),
    (22, 22),
  )
  let (lt_path, lt_los) = @query.lazy_theta_star_stats(
    24,
    24,
    blocked[:],
    (1, 1),
    (22, 22),
  )
  assert_true(t_path is Some(_))
  assert_true(lt_path is Some(_))
  assert_true(lt_los * 4 < t_los)
  let (a_path, a_exp) = @query.astar_grid8(24, 24, blocked[:], (1, 1), (22, 22))
  let (j_path, j_exp) = @query.jps_stats(24, 24, blocked[:], (1, 1), (22, 22))
  let a_len = @query.grid_path_length(a_path.unwrap()[:])
  let j_len = @query.grid_path_length(j_path.unwrap()[:])
  assert_true((a_len - j_len).abs() < 1.0e-6)
  assert_true(j_exp <= a_exp)
  let hpa = @query.HpaGraph::build(24, 24, 8, blocked[:])
  assert_true(hpa.portal_count() > 0)
  let hp = hpa.search((1, 1), (22, 22)).unwrap()
  assert_eq(hp[0], (1, 1))
  assert_eq(hp[hp.length() - 1], (22, 22))
  hpa.invalidate_chunk(1, 1)
}

///|
test "SOTA: Eikonal FlowField, multi-source, crowded detour, and bilinear sample" {
  let ff = @query.FlowField::build_eikonal(9, 9, [], (4, 4))
  let d_diag = ff.sample_direction(@moonmath.Vec2::new(1.5, 1.5))
  assert_true(d_diag.x > 0.5 && d_diag.y > 0.5)
  let mf = @query.FlowField::build_multi(9, 9, [], [(0, 4), (8, 4)])
  assert_eq(mf.cost(0, 4), 0.0)
  assert_eq(mf.cost(8, 4), 0.0)
  assert_true(mf.cost(1, 4) < mf.cost(4, 4))
  let density = Array::make(9 * 9, 0.0)
  // Congest direct middle row y=4.
  for x = 2; x <= 6; x = x + 1 {
    density[4 * 9 + x] = 10.0
  }
  let cf = @query.FlowField::build_crowded(
    9,
    9,
    [],
    [(8, 4)],
    density[:],
    density_weight=5.0,
  )
  assert_true(cf.cost(4, 4) > cf.cost(4, 2))
}

///|
test "SOTA: 2D LP ORCA circle crossing and boundary wall extraction" {
  let mesh = @moonpath.build_grid(4, 4, 1.0, [])
  let walls = @crowd.extract_boundary_walls(mesh)
  assert_eq(walls.length(), 16)
  let agents : Array[@spec.CrowdAgent] = []
  let n = 12
  for i = 0; i < n; i = i + 1 {
    let ang = 6.283185307179586 * i.to_double() / n.to_double()
    let x = Float::from_double(@math.cos(ang) * 4.0)
    let y = Float::from_double(@math.sin(ang) * 4.0)
    agents.push({
      id: i,
      pos: @moonmath.Vec2::new(x, y),
      vel: @moonmath.Vec2::new(0.0, 0.0),
      pref_vel: @moonmath.Vec2::new(-x * 0.25F, -y * 0.25F),
      radius: 0.3,
      max_speed: 1.5,
    })
  }
  let crowd = @crowd.Crowd::new(agents)
  let model = @crowd.OrcaAvoidance::new(time_horizon=2.0)
  for _step in 0..<20 {
    crowd.step(0.1, model)
  }
  // Check pairwise separation remains healthy.
  for i = 0; i < n; i = i + 1 {
    for j = i + 1; j < n; j = j + 1 {
      let dx = agents[i].pos.x - agents[j].pos.x
      let dy = agents[i].pos.y - agents[j].pos.y
      let d = (dx * dx + dy * dy).sqrt()
      assert_true(d > 0.5)
    }
  }
}

///|
test "SOTA: sparse Morton OctreeNav, merged SafeCorridor3D, 3D ORCA, config limits" {
  let code = @octree.morton_encode3(13, 27, 5)
  assert_eq(@octree.morton_decode3(code), (13, 27, 5))
  let big = @octree.OctreeNav::new(
    @moonmath.Vec3::new(0.0, 0.0, 0.0),
    1.0,
    256,
    256,
    256,
  )
  big.add_obstacle(
    @octree.Aabb3::new(
      @moonmath.Vec3::new(10.0, 10.0, 10.0),
      @moonmath.Vec3::new(12.0, 12.0, 12.0),
    ),
  )
  assert_true(big.occupied_count() < 100)
  assert_true(big.memory_ratio() < 0.001)
  let hall = @octree.OctreeNav::new(
    @moonmath.Vec3::new(0.0, 0.0, 0.0),
    1.0,
    12,
    4,
    4,
  )
  let sc = hall
    .find_corridor(
      @moonmath.Vec3::new(0.5, 0.5, 0.5),
      @moonmath.Vec3::new(11.5, 3.5, 3.5),
    )
    .unwrap()
  // Entire empty 12x4x4 hall inflates into a single convex box!
  assert_eq(sc.boxes().length(), 1)
  let v3 = @octree.orca_3d(
    @moonmath.Vec3::new(0.0, 0.0, 0.0),
    @moonmath.Vec3::new(1.0, 0.0, 0.0),
    0.5,
    2.0,
    [(@moonmath.Vec3::new(0.8, 0.0, 0.0), 0.5)],
  )
  assert_true(v3.x < 1.0)
  // Config validation & max_voxels guard.
  let cfg : @spec.NavBuildConfig = {
    ..@spec.NavBuildConfig::default(),
    cell_size: 0.1,
    max_voxels: 10,
  }
  let mut hit_exceeded = false
  let tris = [
    @build.Triangle3::new(
      @moonmath.Vec3::new(0.0, 0.0, 0.0),
      @moonmath.Vec3::new(0.0, 0.0, 10.0),
      @moonmath.Vec3::new(10.0, 0.0, 0.0),
    ),
  ]
  ignore(
    @build.voxelize_checked(tris[:], cfg) catch {
      @spec.PathError::Exceeded(_) => {
        hit_exceeded = true
        @build.voxelize_triangles([], {
          cell_size: 1.0,
          cell_height: 0.5,
          walkable_slope_deg: 45.0,
        })
      }
      _ => abort("expected Exceeded")
    },
  )
  assert_true(hit_exceeded)
}

///|
test "SOTA: expanded Z3 laws execute soundly" {
  assert_eq(@laws.law_flat_index_in_bounds(3, 2, 64, 5), 131)
  assert_eq(@laws.law_flat3_index_in_bounds(1, 2, 3, 16, 16, 6), 801)
  assert_true(@laws.law_manhattan_triangle(0, 0, 3, 4, 7, 1))
  assert_true(@laws.law_chebyshev_le_manhattan(3, -5))
  assert_true(@laws.law_funnel_wedge_nonneg(2, 1, 1, 3) > 0)
  assert_eq(@laws.law_orca_reciprocal_half(10, 4), 14)
  assert_true(@laws.law_morton_roundtrip_3bit(1, 0, 1))
}
