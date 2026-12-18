///|
/// Builds a grid-aligned `NavMesh` from a rectangular field and a list of blocked cells.
pub fn build_grid(
  cols : Int32,
  rows : Int32,
  cell_size : Float,
  blocked : Array[(Int32, Int32)],
) -> @spec.NavMesh {
  @build.build_grid_navmesh(cols, rows, cell_size, blocked)
}

///|
/// Returns the polygon whose centre is closest to `pt`, or `None` when the mesh has no polygon.
pub fn find_poly(mesh : @spec.NavMesh, pt : @moonmath.Vec3) -> Int32? {
  @query.find_poly(mesh, pt)
}

///|
/// Finds a smoothed path from `start` to `goal`; returns an empty array when either point misses the mesh or no corridor links them.
pub fn find_path(
  mesh : @spec.NavMesh,
  start : @moonmath.Vec3,
  goal : @moonmath.Vec3,
) -> Array[@moonmath.Vec3] {
  match (find_poly(mesh, start), find_poly(mesh, goal)) {
    (Some(sp), Some(gp)) =>
      match @query.find_poly_path(mesh, sp, gp) {
        Some(pp) => @query.smooth_funnel(mesh, pp[:], start, goal)
        None => []
      }
    _ => []
  }
}
