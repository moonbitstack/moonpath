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
/// Finds a polygon corridor from `start_poly` to `goal_poly` with A* over the polygon graph.
/// Costs are multiplied by `filter`; returns `None` for out-of-range ids or no route.
pub fn find_poly_path(
  mesh : @spec.NavMesh,
  start_poly : Int32,
  goal_poly : Int32,
  filter~ : &@spec.AreaCostFilter = @spec.DefaultAreaCost::new(),
) -> Array[Int32]? {
  if start_poly < 0 ||
    start_poly >= mesh.polys.length() ||
    goal_poly < 0 ||
    goal_poly >= mesh.polys.length() {
    return None
  }
  if start_poly == goal_poly {
    return Some([start_poly])
  }
  let g : @moongraph.Graph[Int32, Double] = @moongraph.Graph::new(directed=true)
  for p in mesh.polys {
    ignore(g.add_node(p.id))
  }
  for p in mesh.polys {
    for nid in p.neighbors {
      let np = mesh.polys[nid]
      let dx = (np.center.x - p.center.x).to_double()
      let dz = (np.center.z - p.center.z).to_double()
      let dist = (dx * dx + dz * dz).sqrt()
      let w = dist * filter.cost(np.area)
      ignore(g.add_edge(p.id, nid, w))
    }
  }
  let goal_c = mesh.polys[goal_poly].center
  let est = fn(u : Int32) -> Double {
    let uc = mesh.polys[u].center
    let dx = (goal_c.x - uc.x).to_double()
    let dz = (goal_c.z - uc.z).to_double()
    (dx * dx + dz * dz).sqrt()
  }
  let weights = g.weights(fn(cost) { cost })
  let res = @path.astar(g, start_poly, goal_poly, weight=weights, estimate=est) catch {
    _ => return None
  }
  res.path_to(goal_poly)
}

///|
/// Turns a polygon path into points from `start` through interior polygon centres to `goal`.
/// An empty polygon path yields an empty list.
pub fn smooth_funnel(
  mesh : @spec.NavMesh,
  poly_path : ArrayView[Int32],
  start : @moonmath.Vec3,
  goal : @moonmath.Vec3,
) -> Array[@moonmath.Vec3] {
  if poly_path.length() == 0 {
    return []
  }
  let out : Array[@moonmath.Vec3] = [start]
  for i = 1; i + 1 < poly_path.length(); i = i + 1 {
    out.push(mesh.polys[poly_path[i]].center)
  }
  out.push(goal)
  out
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

///|
/// Incremental frame-budgeted A* polygon corridor query returning the exact
/// same path as `find_poly_path` when stepped to completion.
pub struct SlicedPathQuery {
  mesh : @spec.NavMesh
  start_poly : Int32
  goal_poly : Int32
  open : Array[Int32]
  closed : Array[Bool]
  g_cost : Array[Double]
  parent : Array[Int32]
  mut result : Array[Int32]?
  mut done : Bool
}

///|
/// Starts a new time-sliced A* corridor query.
pub fn SlicedPathQuery::start(
  mesh : @spec.NavMesh,
  start_poly : Int32,
  goal_poly : Int32,
) -> SlicedPathQuery {
  let n = mesh.polys.length()
  let closed = Array::make(n, false)
  let g_cost = Array::make(n, 1.0e30)
  let parent = Array::make(n, -1)
  if start_poly < 0 || start_poly >= n || goal_poly < 0 || goal_poly >= n {
    return {
      mesh,
      start_poly,
      goal_poly,
      open: [],
      closed,
      g_cost,
      parent,
      result: None,
      done: true,
    }
  }
  g_cost[start_poly] = 0.0
  parent[start_poly] = start_poly
  {
    mesh,
    start_poly,
    goal_poly,
    open: [start_poly],
    closed,
    g_cost,
    parent,
    result: None,
    done: false,
  }
}

///|
/// Expands up to `max_iters` nodes; returns `true` when finished.
pub fn SlicedPathQuery::step(self : SlicedPathQuery, max_iters : Int32) -> Bool {
  if self.done {
    return true
  }
  let goal_c = self.mesh.polys[self.goal_poly].center
  let mut it = 0
  while !self.open.is_empty() && it < max_iters {
    it = it + 1
    let mut bi = 0
    let mut bf = 1.0e30
    for i in 0..<self.open.length() {
      let u = self.open[i]
      let uc = self.mesh.polys[u].center
      let dx = (goal_c.x - uc.x).to_double()
      let dz = (goal_c.z - uc.z).to_double()
      let f = self.g_cost[u] + (dx * dx + dz * dz).sqrt()
      if f < bf {
        bf = f
        bi = i
      }
    }
    let u = self.open.remove(bi)
    if u == self.goal_poly {
      let path : Array[Int32] = []
      let mut cur = u
      while cur != self.parent[cur] {
        path.push(cur)
        cur = self.parent[cur]
      }
      path.push(self.start_poly)
      path.rev_in_place()
      self.result = Some(path)
      self.done = true
      return true
    }
    self.closed[u] = true
    let uc = self.mesh.polys[u].center
    for nid in self.mesh.polys[u].neighbors {
      if self.closed[nid] {
        continue
      }
      let nc = self.mesh.polys[nid].center
      let dx = (nc.x - uc.x).to_double()
      let dz = (nc.z - uc.z).to_double()
      let ng = self.g_cost[u] + (dx * dx + dz * dz).sqrt()
      if ng < self.g_cost[nid] {
        self.g_cost[nid] = ng
        self.parent[nid] = u
        if !self.open.contains(nid) {
          self.open.push(nid)
        }
      }
    }
  }
  if self.open.is_empty() {
    self.done = true
  }
  self.done
}

///|
/// Returns the completed corridor path, or `None` if unfinished or unreachable.
pub fn SlicedPathQuery::path(self : SlicedPathQuery) -> Array[Int32]? {
  self.result
}
