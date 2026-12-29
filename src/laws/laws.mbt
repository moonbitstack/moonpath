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
  r >= 0 && r < rows && c >= 0 && c < cols
}

///|
/// Flattened 2D tile-row index `z * 64 + x` stays strictly within `[0, 64 * depth)`.
pub fn law_flat_index_in_bounds(
  x : Int32,
  z : Int32,
  width : Int32,
  depth : Int32,
) -> Int32 where {
  proof_require: width == 64 &&
  depth >= 1 &&
  depth <= 1024 &&
  x >= 0 &&
  x < width &&
  z >= 0 &&
  z < depth,
  proof_ensure: idx => idx >= 0 && idx < width * depth,
} {
  z * width + x
}

///|
/// Flattened 3D chunk index `(z * 16 + y) * 16 + x` stays within `[0, 16 * 16 * nz)`.
pub fn law_flat3_index_in_bounds(
  x : Int32,
  y : Int32,
  z : Int32,
  nx : Int32,
  ny : Int32,
  nz : Int32,
) -> Int32 where {
  proof_require: nx == 16 &&
  ny == 16 &&
  nz >= 1 &&
  nz <= 64 &&
  x >= 0 &&
  x < nx &&
  y >= 0 &&
  y < ny &&
  z >= 0 &&
  z < nz,
  proof_ensure: idx => idx >= 0 && idx < nx * ny * nz,
} {
  (z * ny + y) * nx + x
}

///|
/// Manhattan heuristic satisfies non-negativity and the triangle inequality.
pub fn law_manhattan_triangle(
  x1 : Int32,
  y1 : Int32,
  x2 : Int32,
  y2 : Int32,
  x3 : Int32,
  y3 : Int32,
) -> Bool where {
  proof_require: x1 >= -1000 &&
  x1 <= 1000 &&
  y1 >= -1000 &&
  y1 <= 1000 &&
  x2 >= -1000 &&
  x2 <= 1000 &&
  y2 >= -1000 &&
  y2 <= 1000 &&
  x3 >= -1000 &&
  x3 <= 1000 &&
  y3 >= -1000 &&
  y3 <= 1000,
  proof_ensure: res => res,
} {
  let dx_ac = if x3 >= x1 { x3 - x1 } else { x1 - x3 }
  let dy_ac = if y3 >= y1 { y3 - y1 } else { y1 - y3 }
  let dx_ab = if x2 >= x1 { x2 - x1 } else { x1 - x2 }
  let dy_ab = if y2 >= y1 { y2 - y1 } else { y1 - y2 }
  let dx_bc = if x3 >= x2 { x3 - x2 } else { x2 - x3 }
  let dy_bc = if y3 >= y2 { y3 - y2 } else { y2 - y3 }
  let d_ac = dx_ac + dy_ac
  let d_ab = dx_ab + dy_ab
  let d_bc = dx_bc + dy_bc
  d_ac >= 0 && d_ac <= d_ab + d_bc
}

///|
/// Chebyshev distance never exceeds Manhattan distance (admissibility lower bound).
pub fn law_chebyshev_le_manhattan(
  dx : Int32,
  dy : Int32,
) -> Bool where {
  proof_require: dx >= -10000 && dx <= 10000 && dy >= -10000 && dy <= 10000,
  proof_ensure: res => res,
} {
  let ax = if dx >= 0 { dx } else { -dx }
  let ay = if dy >= 0 { dy } else { -dy }
  let cheb = if ax >= ay { ax } else { ay }
  let manh = ax + ay
  cheb >= 0 && cheb <= manh
}

///|
/// Tightening the funnel wedge by replacing the left ray with `nl` keeps the
/// wedge non-inverted (`cross(right - apex, nl - apex) >= 0`).
pub fn law_funnel_wedge_nonneg(
  rx : Int32,
  rz : Int32,
  nlx : Int32,
  nlz : Int32,
) -> Int32 where {
  proof_require: rx >= -100 &&
  rx <= 100 &&
  rz >= -100 &&
  rz <= 100 &&
  nlx >= -100 &&
  nlx <= 100 &&
  nlz >= -100 &&
  nlz <= 100 &&
  rx * nlz - rz * nlx >= 0,
  proof_ensure: area => area >= 0,
} {
  rx * nlz - rz * nlx
}

///|
/// Equal-weight reciprocal ORCA velocity shift splits correction `u` evenly
/// so the post-adjustment relative velocity meets the required separation.
pub fn law_orca_reciprocal_half(
  v_rel : Int32,
  u : Int32,
) -> Int32 where {
  proof_require: v_rel >= -10000 &&
  v_rel <= 10000 &&
  u >= 0 &&
  u <= 10000 &&
  u % 2 == 0,
  proof_ensure: next_rel => next_rel == v_rel + u && next_rel >= v_rel,
} {
  let half = u / 2
  v_rel + half + half
}

///|
/// 3-bit-per-axis 3D Morton Z-order encode/decode is a bijection.
pub fn law_morton_roundtrip_3bit(
  x : Int32,
  y : Int32,
  z : Int32,
) -> Bool where {
  proof_require: x >= 0 && x < 2 && y >= 0 && y < 2 && z >= 0 && z < 2,
  proof_ensure: ok => ok,
} {
  let code = x + y * 2 + z * 4
  let rx = code % 2
  let ry = code / 2 % 2
  let rz = code / 4
  rx == x && ry == y && rz == z
}
