///|
fn main {
  let mesh = @moonpath.build_grid(5, 5, 1.0, [(2, 0), (2, 1), (2, 2), (2, 3)])
  let pts = @moonpath.find_path(
    mesh,
    @moonmath.Vec3::new(0.5, 0.0, 0.5),
    @moonmath.Vec3::new(4.5, 0.0, 0.5),
  )
  println(
    "01-nav-crowd OK: polys=\{mesh.polys.length()}, path_pts=\{pts.length()}",
  )
}
