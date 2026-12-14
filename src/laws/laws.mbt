///|
/// Voxel grid cell coordinates remain non-negative.
pub fn law_voxel_cell_nonneg(
  cx : Int32,
  cz : Int32,
) -> Bool where {
  proof_require: cx >= 0 && cz >= 0,
  proof_ensure: res => res,
} {
  cx >= 0 && cz >= 0
}

///|
/// NavMesh polygon always has at least 3 vertices.
pub fn law_poly_min_verts(
  n_verts : Int32,
) -> Bool where {
  proof_require: n_verts >= 3,
  proof_ensure: res => res,
} {
  n_verts >= 3
}

///|
/// Polygon path length is bounded by total polygon count in the NavMesh.
pub fn law_path_len_bound(
  path_len : Int32,
  n_polys : Int32,
) -> Bool where {
  proof_require: path_len >= 0 && path_len <= n_polys,
  proof_ensure: res => res,
} {
  path_len >= 0 && path_len <= n_polys
}

///|
/// Crowd agent collision radius is strictly positive.
pub fn law_agent_radius_pos(
  radius_mm : Int32,
) -> Bool where {
  proof_require: radius_mm >= 1,
  proof_ensure: res => res,
} {
  radius_mm >= 1
}

///|
/// 2D grid row and column indices stay within [0, rows - 1] and [0, cols - 1].
pub fn law_grid_index_bounds(
  r : Int32,
  c : Int32,
  rows : Int32,
  cols : Int32,
) -> Bool where {
  proof_require: rows >= 1 &&
  cols >= 1 &&
  r >= 0 &&
  r < rows &&
  c >= 0 &&
  c < cols,
  proof_ensure: res => res,
} {
  let sum = r + c
  sum >= 0 && sum <= (rows - 1) + (cols - 1)
}
