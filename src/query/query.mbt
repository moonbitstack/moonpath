///|
fn poly_aabb(poly : @spec.NavPoly) -> @moonmath.Aabb3 {
  if poly.verts.is_empty() {
    return @moonmath.Aabb3::new(poly.center, poly.center)
  }
  let mut minx = poly.verts[0].x
  let mut miny = poly.verts[0].y
  let mut minz = poly.verts[0].z
  let mut maxx = minx
  let mut maxy = miny
  let mut maxz = minz
  for v in poly.verts {
    if v.x < minx {
      minx = v.x
    }
    if v.y < miny {
      miny = v.y
    }
    if v.z < minz {
      minz = v.z
    }
    if v.x > maxx {
      maxx = v.x
    }
    if v.y > maxy {
      maxy = v.y
    }
    if v.z > maxz {
      maxz = v.z
    }
  }
  @moonmath.Aabb3::new(
    @moonmath.Vec3::new(minx, miny - 0.1, minz),
    @moonmath.Vec3::new(maxx, maxy + 0.1, maxz),
  )
}

///|
/// Builds a `@spatial.Bvh3` acceleration tree over all polygons in `mesh`.
pub fn build_nav_bvh(mesh : @spec.NavMesh) -> @spatial.Bvh3[Int32] {
  let items : Array[(@moonmath.Aabb3, Int32)] = []
  for p in mesh.polys {
    items.push((poly_aabb(p), p.id))
  }
  @spatial.Bvh3::build(items)
}

///|
/// Locates the polygon containing or closest to `pt` using a prebuilt `Bvh3`.
pub fn find_poly_bvh(
  mesh : @spec.NavMesh,
  bvh : @spatial.Bvh3[Int32],
  pt : @moonmath.Vec3,
) -> Int32? {
  if mesh.polys.is_empty() {
    return None
  }
  let hits = bvh.query_point(pt)
  if !hits.is_empty() {
    let mut best = hits[0]
    let mut best_dy = (mesh.polys[best].center.y - pt.y).abs()
    for pid in hits {
      let dy = (mesh.polys[pid].center.y - pt.y).abs()
      if dy < best_dy {
        best_dy = dy
        best = pid
      }
    }
    return Some(best)
  }
  match bvh.nearest(pt) {
    Some((_, pid)) => Some(pid)
    None => find_poly(mesh, pt)
  }
}

///|
/// Returns the nearest polygon id and surface-projected point using `Bvh3`.
pub fn find_nearest_point_bvh(
  mesh : @spec.NavMesh,
  bvh : @spatial.Bvh3[Int32],
  pt : @moonmath.Vec3,
) -> (Int32, @moonmath.Vec3)? {
  match find_poly_bvh(mesh, bvh, pt) {
    Some(pid) => {
      let p = mesh.polys[pid]
      Some((pid, @moonmath.Vec3::new(pt.x, p.center.y, pt.z)))
    }
    None => None
  }
}

///|
/// Returns the polygon whose centre is closest to `pt`, or `None` when the mesh is empty.
pub fn find_poly(mesh : @spec.NavMesh, pt : @moonmath.Vec3) -> Int32? {
  let mut best_id : Int32? = None
  let mut best_d2 : Float = 1.0e30
  for p in mesh.polys {
    let dx = pt.x - p.center.x
    let dz = pt.z - p.center.z
    let d2 = dx * dx + dz * dz
    if d2 < best_d2 {
      best_d2 = d2
      best_id = Some(p.id)
    }
  }
  best_id
}

///|
/// Finds a polygon corridor from `start_poly` to `goal_poly` with binary-heap A*.
/// Costs are multiplied by `filter`; returns `None` for out-of-range ids or no route.
pub fn find_poly_path(
  mesh : @spec.NavMesh,
  start_poly : Int32,
  goal_poly : Int32,
  filter~ : &@spec.AreaCostFilter = @spec.DefaultAreaCost::new(),
) -> Array[Int32]? {
  let n = mesh.polys.length()
  if start_poly < 0 || start_poly >= n || goal_poly < 0 || goal_poly >= n {
    return None
  }
  if start_poly == goal_poly {
    return Some([start_poly])
  }
  let g_cost = Array::make(n, 1.0e30)
  let parent = Array::make(n, -1)
  let closed = Array::make(n, false)
  g_cost[start_poly] = 0.0
  parent[start_poly] = start_poly
  let pq : @heap.IndexHeap[(Double, Int32)] = @heap.IndexHeap::new_by(cmp=fn(
    a,
    b,
  ) {
    if a.0 < b.0 {
      -1
    } else if a.0 > b.0 {
      1
    } else {
      a.1 - b.1
    }
  })
  let goal_c = mesh.polys[goal_poly].center
  let est = fn(u : Int32) -> Double {
    let uc = mesh.polys[u].center
    let dx = (goal_c.x - uc.x).to_double()
    let dz = (goal_c.z - uc.z).to_double()
    (dx * dx + dz * dz).sqrt()
  }
  ignore(pq.insert((est(start_poly), start_poly)))
  while !pq.is_empty() {
    let (_, u) = pq.pop().unwrap()
    if closed[u] {
      continue
    }
    if u == goal_poly {
      let path : Array[Int32] = []
      let mut cur = u
      while cur != parent[cur] {
        path.push(cur)
        cur = parent[cur]
      }
      path.push(start_poly)
      path.rev_in_place()
      return Some(path)
    }
    closed[u] = true
    let uc = mesh.polys[u].center
    for nid in mesh.polys[u].neighbors {
      if nid < 0 || nid >= n || closed[nid] {
        continue
      }
      let np = mesh.polys[nid]
      let dx = (np.center.x - uc.x).to_double()
      let dz = (np.center.z - uc.z).to_double()
      let step = (dx * dx + dz * dz).sqrt() * filter.cost(np.area)
      let ng = g_cost[u] + step
      if ng < g_cost[nid] {
        g_cost[nid] = ng
        parent[nid] = u
        ignore(pq.insert((ng + est(nid), nid)))
      }
    }
  }
  None
}

///|
/// Finds a polygon corridor honoring both area costs and capability bit masks.
pub fn find_poly_path_masked(
  mesh : @spec.NavMesh,
  start_poly : Int32,
  goal_poly : Int32,
  flags : ArrayView[UInt32],
  cost_filter : &@spec.AreaCostFilter,
  mask_filter : &@spec.AreaMaskFilter,
) -> Array[Int32]? {
  let n = mesh.polys.length()
  if start_poly < 0 || start_poly >= n || goal_poly < 0 || goal_poly >= n {
    return None
  }
  let get_flag = fn(id : Int32) -> UInt32 {
    if id >= 0 && id < flags.length() {
      flags[id]
    } else {
      0U
    }
  }
  if !mask_filter.pass_filter(mesh.polys[start_poly].area, get_flag(start_poly)) ||
    !mask_filter.pass_filter(mesh.polys[goal_poly].area, get_flag(goal_poly)) {
    return None
  }
  if start_poly == goal_poly {
    return Some([start_poly])
  }
  let g_cost = Array::make(n, 1.0e30)
  let parent = Array::make(n, -1)
  let closed = Array::make(n, false)
  g_cost[start_poly] = 0.0
  parent[start_poly] = start_poly
  let pq : @heap.IndexHeap[(Double, Int32)] = @heap.IndexHeap::new_by(cmp=fn(
    a,
    b,
  ) {
    if a.0 < b.0 {
      -1
    } else if a.0 > b.0 {
      1
    } else {
      a.1 - b.1
    }
  })
  let goal_c = mesh.polys[goal_poly].center
  let est = fn(u : Int32) -> Double {
    let uc = mesh.polys[u].center
    let dx = (goal_c.x - uc.x).to_double()
    let dz = (goal_c.z - uc.z).to_double()
    (dx * dx + dz * dz).sqrt()
  }
  ignore(pq.insert((est(start_poly), start_poly)))
  while !pq.is_empty() {
    let (_, u) = pq.pop().unwrap()
    if closed[u] {
      continue
    }
    if u == goal_poly {
      let path : Array[Int32] = []
      let mut cur = u
      while cur != parent[cur] {
        path.push(cur)
        cur = parent[cur]
      }
      path.push(start_poly)
      path.rev_in_place()
      return Some(path)
    }
    closed[u] = true
    let uc = mesh.polys[u].center
    for nid in mesh.polys[u].neighbors {
      if nid < 0 || nid >= n || closed[nid] {
        continue
      }
      let np = mesh.polys[nid]
      if !mask_filter.pass_filter(np.area, get_flag(nid)) {
        continue
      }
      let dx = (np.center.x - uc.x).to_double()
      let dz = (np.center.z - uc.z).to_double()
      let ng = g_cost[u] +
        (dx * dx + dz * dz).sqrt() * cost_filter.cost(np.area)
      if ng < g_cost[nid] {
        g_cost[nid] = ng
        parent[nid] = u
        ignore(pq.insert((ng + est(nid), nid)))
      }
    }
  }
  None
}

///|
/// Finds the nearest polygon id and its surface-projected point to `pt`.
pub fn find_nearest_point(
  mesh : @spec.NavMesh,
  pt : @moonmath.Vec3,
) -> (Int32, @moonmath.Vec3)? {
  match find_poly(mesh, pt) {
    Some(pid) => {
      let c = mesh.polys[pid].center
      Some((pid, @moonmath.Vec3::new(pt.x, c.y, pt.z)))
    }
    None => None
  }
}
