///|
pub fn build_grid(
  cols : Int32,
  rows : Int32,
  cell_size : Float,
  blocked : Array[(Int32, Int32)],
) -> @spec.NavMesh {
  @build.build_grid_navmesh(cols, rows, cell_size, blocked)
}

///|
pub fn find_poly(mesh : @spec.NavMesh, pt : @moonmath.Vec3) -> Int32? {
  @query.find_poly(mesh, pt)
}

///|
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
