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
