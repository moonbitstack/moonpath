// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// 3D volumetric sparse Morton-indexed octree navigation (`OctreeNav`) supporting
// large sparse obstacle spaces without dense `nx * ny * nz` memory allocation.

///|
/// Axis-aligned 3D bounding box.
#derive(Eq, Debug)
pub(all) struct Aabb3 {
  min : @moonmath.Vec3
  max : @moonmath.Vec3
}

///|
/// Constructs an `Aabb3`.
pub fn Aabb3::new(min : @moonmath.Vec3, max : @moonmath.Vec3) -> Aabb3 {
  { min, max, }
}

///|
/// Returns `true` when two axis-aligned boxes overlap (strictly interior).
pub fn Aabb3::intersects(self : Aabb3, other : Aabb3) -> Bool {
  self.min.x < other.max.x &&
  self.max.x > other.min.x &&
  self.min.y < other.max.y &&
  self.max.y > other.min.y &&
  self.min.z < other.max.z &&
  self.max.z > other.min.z
}

///|
/// Returns `true` when `pt` lies inside `[min, max]`.
pub fn Aabb3::contains(self : Aabb3, pt : @moonmath.Vec3) -> Bool {
  pt.x >= self.min.x &&
  pt.x <= self.max.x &&
  pt.y >= self.min.y &&
  pt.y <= self.max.y &&
  pt.z >= self.min.z &&
  pt.z <= self.max.z
}

///|
/// Sequence of collision-free convex axis-aligned boxes guiding 3D flight.
#derive(Eq, Debug)
pub struct SafeCorridor3D {
  boxes : Array[Aabb3]
}

///|
/// Returns the convex boxes forming the safe flight corridor.
pub fn SafeCorridor3D::boxes(self : SafeCorridor3D) -> Array[Aabb3] {
  self.boxes.copy()
}

///|
fn part1by2(v : UInt64) -> UInt64 {
  let mut x = v & 0x1FFFFFUL
  x = (x | (x << 32)) & 0x1F00000000FFFFUL
  x = (x | (x << 16)) & 0x1F0000FF0000FFUL
  x = (x | (x << 8)) & 0x100F00F00F00F00FUL
  x = (x | (x << 4)) & 0x10C30C30C30C30C3UL
  x = (x | (x << 2)) & 0x1249249249249249UL
  x
}

///|
fn compact1by2(v : UInt64) -> UInt64 {
  let mut x = v & 0x1249249249249249UL
  x = (x | (x >> 2)) & 0x10C30C30C30C30C3UL
  x = (x | (x >> 4)) & 0x100F00F00F00F00FUL
  x = (x | (x >> 8)) & 0x1F0000FF0000FFUL
  x = (x | (x >> 16)) & 0x1F00000000FFFFUL
  x = (x | (x >> 32)) & 0x1FFFFFUL
  x
}

///|
/// Interleaves non-negative 21-bit `(x, y, z)` coordinates into a 63-bit Morton code.
pub fn morton_encode3(x : Int32, y : Int32, z : Int32) -> UInt64 {
  part1by2(x.to_uint64()) |
  (part1by2(y.to_uint64()) << 1) |
  (part1by2(z.to_uint64()) << 2)
}

///|
/// Decodes a 63-bit Morton code back to integer `(x, y, z)` voxel coordinates.
pub fn morton_decode3(code : UInt64) -> (Int32, Int32, Int32) {
  (
    compact1by2(code).to_int(),
    compact1by2(code >> 1).to_int(),
    compact1by2(code >> 2).to_int(),
  )
}

///|
/// 3D volumetric navigation space backed by a sparse Morton-coded voxel map.
pub struct OctreeNav {
  origin : @moonmath.Vec3
  voxel_size : Float
  nx : Int32
  ny : Int32
  nz : Int32
  occupied : Map[UInt64, Bool]
}

///|
/// Creates an empty sparse `OctreeNav` volume.
pub fn OctreeNav::new(
  origin : @moonmath.Vec3,
  voxel_size : Float,
  nx : Int32,
  ny : Int32,
  nz : Int32,
) -> OctreeNav {
  { origin, voxel_size, nx, ny, nz, occupied: Map([]), }
}

///|
/// Returns the number of occupied voxels stored in the sparse octree map.
pub fn OctreeNav::occupied_count(self : OctreeNav) -> Int32 {
  self.occupied.length()
}

///|
/// Returns the ratio of occupied voxels to total dense grid volume.
pub fn OctreeNav::memory_ratio(self : OctreeNav) -> Double {
  let dense = self.nx.to_double() * self.ny.to_double() * self.nz.to_double()
  if dense <= 0.0 {
    0.0
  } else {
    self.occupied.length().to_double() / dense
  }
}

///|
fn OctreeNav::in_bounds(
  self : OctreeNav,
  x : Int32,
  y : Int32,
  z : Int32,
) -> Bool {
  x >= 0 && x < self.nx && y >= 0 && y < self.ny && z >= 0 && z < self.nz
}

///|
/// Returns `true` when voxel `(x, y, z)` is occupied or out of bounds.
pub fn OctreeNav::is_cell_blocked(
  self : OctreeNav,
  x : Int32,
  y : Int32,
  z : Int32,
) -> Bool {
  if !self.in_bounds(x, y, z) {
    return true
  }
  self.occupied.get(morton_encode3(x, y, z)).unwrap_or(false)
}

///|
fn OctreeNav::cell_box(
  self : OctreeNav,
  x : Int32,
  y : Int32,
  z : Int32,
) -> Aabb3 {
  let x0 = self.origin.x + Float::from_int(x) * self.voxel_size
  let y0 = self.origin.y + Float::from_int(y) * self.voxel_size
  let z0 = self.origin.z + Float::from_int(z) * self.voxel_size
  Aabb3::new(
    @moonmath.Vec3::new(x0, y0, z0),
    @moonmath.Vec3::new(
      x0 + self.voxel_size,
      y0 + self.voxel_size,
      z0 + self.voxel_size,
    ),
  )
}

///|
/// Inserts an obstacle bounding box inflated by `margin` into only intersecting cells.
pub fn OctreeNav::add_obstacle(
  self : OctreeNav,
  box : Aabb3,
  margin~ : Float = 0.0,
) -> Unit {
  let inflated = Aabb3::new(
    @moonmath.Vec3::new(
      box.min.x - margin,
      box.min.y - margin,
      box.min.z - margin,
    ),
    @moonmath.Vec3::new(
      box.max.x + margin,
      box.max.y + margin,
      box.max.z + margin,
    ),
  )
  let x0 = ((inflated.min.x - self.origin.x) / self.voxel_size).floor().to_int()
  let y0 = ((inflated.min.y - self.origin.y) / self.voxel_size).floor().to_int()
  let z0 = ((inflated.min.z - self.origin.z) / self.voxel_size).floor().to_int()
  let x1 = ((inflated.max.x - self.origin.x) / self.voxel_size).ceil().to_int()
  let y1 = ((inflated.max.y - self.origin.y) / self.voxel_size).ceil().to_int()
  let z1 = ((inflated.max.z - self.origin.z) / self.voxel_size).ceil().to_int()
  let cx0 = if x0 < 0 { 0 } else { x0 }
  let cy0 = if y0 < 0 { 0 } else { y0 }
  let cz0 = if z0 < 0 { 0 } else { z0 }
  let cx1 = if x1 >= self.nx { self.nx - 1 } else { x1 }
  let cy1 = if y1 >= self.ny { self.ny - 1 } else { y1 }
  let cz1 = if z1 >= self.nz { self.nz - 1 } else { z1 }
  for z = cz0; z <= cz1; z = z + 1 {
    for y = cy0; y <= cy1; y = y + 1 {
      for x = cx0; x <= cx1; x = x + 1 {
        if self.cell_box(x, y, z).intersects(inflated) {
          self.occupied[morton_encode3(x, y, z)] = true
        }
      }
    }
  }
}

///|
/// Checks whether a world-space point lies in obstacle-free space.
pub fn OctreeNav::is_free(self : OctreeNav, pt : @moonmath.Vec3) -> Bool {
  let x = ((pt.x - self.origin.x) / self.voxel_size).floor().to_int()
  let y = ((pt.y - self.origin.y) / self.voxel_size).floor().to_int()
  let z = ((pt.z - self.origin.z) / self.voxel_size).floor().to_int()
  !self.is_cell_blocked(x, y, z)
}

///|
fn OctreeNav::find_voxel_path(
  self : OctreeNav,
  start : @moonmath.Vec3,
  goal : @moonmath.Vec3,
) -> Array[(Int32, Int32, Int32)]? {
  let sx = ((start.x - self.origin.x) / self.voxel_size).floor().to_int()
  let sy = ((start.y - self.origin.y) / self.voxel_size).floor().to_int()
  let sz = ((start.z - self.origin.z) / self.voxel_size).floor().to_int()
  let gx = ((goal.x - self.origin.x) / self.voxel_size).floor().to_int()
  let gy = ((goal.y - self.origin.y) / self.voxel_size).floor().to_int()
  let gz = ((goal.z - self.origin.z) / self.voxel_size).floor().to_int()
  if self.is_cell_blocked(sx, sy, sz) || self.is_cell_blocked(gx, gy, gz) {
    return None
  }
  let s_key = morton_encode3(sx, sy, sz)
  let g_key = morton_encode3(gx, gy, gz)
  let g_cost : Map[UInt64, Double] = Map([])
  let parent : Map[UInt64, UInt64] = Map([])
  let closed : Map[UInt64, Bool] = Map([])
  g_cost[s_key] = 0.0
  parent[s_key] = s_key
  let pq : @heap.IndexHeap[(Double, UInt64)] = @heap.IndexHeap::new_by(cmp=fn(
    a,
    b,
  ) {
    if a.0 < b.0 {
      -1
    } else if a.0 > b.0 {
      1
    } else if a.1 < b.1 {
      -1
    } else if a.1 > b.1 {
      1
    } else {
      0
    }
  })
  let h = fn(x : Int32, y : Int32, z : Int32) -> Double {
    ((x - gx).abs() + (y - gy).abs() + (z - gz).abs()).to_double()
  }
  ignore(pq.insert((h(sx, sy, sz), s_key)))
  let dirs = [
    (1, 0, 0),
    (-1, 0, 0),
    (0, 1, 0),
    (0, -1, 0),
    (0, 0, 1),
    (0, 0, -1),
  ]
  while !pq.is_empty() {
    let (_, u) = pq.pop().unwrap()
    if closed.get(u).unwrap_or(false) {
      continue
    }
    if u == g_key {
      let cells : Array[(Int32, Int32, Int32)] = []
      let mut cur = g_key
      while cur != parent.get(cur).unwrap_or(cur) {
        cells.push(morton_decode3(cur))
        cur = parent.get(cur).unwrap_or(cur)
      }
      cells.push((sx, sy, sz))
      cells.rev_in_place()
      return Some(cells)
    }
    closed[u] = true
    let (ux, uy, uz) = morton_decode3(u)
    let ug = g_cost.get(u).unwrap_or(1.0e30)
    for d in dirs {
      let nx = ux + d.0
      let ny = uy + d.1
      let nz = uz + d.2
      if self.is_cell_blocked(nx, ny, nz) {
        continue
      }
      let v = morton_encode3(nx, ny, nz)
      if closed.get(v).unwrap_or(false) {
        continue
      }
      let ng = ug + 1.0
      if ng < g_cost.get(v).unwrap_or(1.0e30) {
        g_cost[v] = ng
        parent[v] = u
        ignore(pq.insert((ng + h(nx, ny, nz), v)))
      }
    }
  }
  None
}

///|
/// Finds a collision-free 3D flight corridor using sparse Morton A* and greedy
/// 6-axis convex box inflation.
pub fn OctreeNav::find_corridor(
  self : OctreeNav,
  start : @moonmath.Vec3,
  goal : @moonmath.Vec3,
) -> SafeCorridor3D? {
  match self.find_voxel_path(start, goal) {
    Some(cells) => Some(merge_corridor_boxes(self, cells[:]))
    None => None
  }
}
