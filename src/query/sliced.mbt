///|
/// Incremental frame-budgeted heap A* polygon corridor query returning the exact
/// same path as `find_poly_path` when stepped to completion.
pub struct SlicedPathQuery {
  mesh : @spec.NavMesh
  start_poly : Int32
  goal_poly : Int32
  filter : &@spec.AreaCostFilter
  open : @heap.IndexHeap[(Double, Int32)]
  closed : Array[Bool]
  g_cost : Array[Double]
  parent : Array[Int32]
  mut result : Array[Int32]?
  mut done : Bool
}

///|
/// Starts a new time-sliced A* corridor query with default unit costs.
pub fn SlicedPathQuery::start(
  mesh : @spec.NavMesh,
  start_poly : Int32,
  goal_poly : Int32,
) -> SlicedPathQuery {
  SlicedPathQuery::start_with_filter(
    mesh,
    start_poly,
    goal_poly,
    @spec.DefaultAreaCost::new(),
  )
}

///|
/// Starts a new time-sliced A* corridor query using `filter`.
pub fn SlicedPathQuery::start_with_filter(
  mesh : @spec.NavMesh,
  start_poly : Int32,
  goal_poly : Int32,
  filter : &@spec.AreaCostFilter,
) -> SlicedPathQuery {
  let n = mesh.polys.length()
  let closed = Array::make(n, false)
  let g_cost = Array::make(n, 1.0e30)
  let parent = Array::make(n, -1)
  let open : @heap.IndexHeap[(Double, Int32)] = @heap.IndexHeap::new_by(cmp=fn(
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
  if start_poly < 0 || start_poly >= n || goal_poly < 0 || goal_poly >= n {
    return {
      mesh,
      start_poly,
      goal_poly,
      filter,
      open,
      closed,
      g_cost,
      parent,
      result: None,
      done: true,
    }
  }
  g_cost[start_poly] = 0.0
  parent[start_poly] = start_poly
  let goal_c = mesh.polys[goal_poly].center
  let sc = mesh.polys[start_poly].center
  let dx = (goal_c.x - sc.x).to_double()
  let dz = (goal_c.z - sc.z).to_double()
  ignore(open.insert(((dx * dx + dz * dz).sqrt(), start_poly)))
  {
    mesh,
    start_poly,
    goal_poly,
    filter,
    open,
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
  let n = self.mesh.polys.length()
  let goal_c = self.mesh.polys[self.goal_poly].center
  let mut it = 0
  while !self.open.is_empty() && it < max_iters {
    let (_, u) = self.open.pop().unwrap()
    if self.closed[u] {
      continue
    }
    it = it + 1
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
      if nid < 0 || nid >= n || self.closed[nid] {
        continue
      }
      let np = self.mesh.polys[nid]
      let dx = (np.center.x - uc.x).to_double()
      let dz = (np.center.z - uc.z).to_double()
      let ng = self.g_cost[u] +
        (dx * dx + dz * dz).sqrt() * self.filter.cost(np.area)
      if ng < self.g_cost[nid] {
        self.g_cost[nid] = ng
        self.parent[nid] = u
        let hx = (goal_c.x - np.center.x).to_double()
        let hz = (goal_c.z - np.center.z).to_double()
        ignore(self.open.insert((ng + (hx * hx + hz * hz).sqrt(), nid)))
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
