// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// 3D volumetric sparse octree navigation (`OctreeNav`), Safe Flight Corridor
// extraction (`SafeCorridor3D`), and 3D spherical ORCA avoidance (`orca_3d`) for
// drones and underwater vehicles.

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
/// 3D volumetric navigation space backed by an obstacle-free voxel/octree grid
/// with inflation radius clearance.
pub struct OctreeNav {
  origin : @moonmath.Vec3
  voxel_size : Float
  nx : Int32
  ny : Int32
  nz : Int32
  blocked : Array[Bool]
}

///|
/// Creates an empty `OctreeNav` volume.
pub fn OctreeNav::new(
  origin : @moonmath.Vec3,
  voxel_size : Float,
  nx : Int32,
  ny : Int32,
  nz : Int32,
) -> OctreeNav {
  { origin, voxel_size, nx, ny, nz, blocked: Array::make(nx * ny * nz, false), }
}

///|
fn OctreeNav::idx(self : OctreeNav, x : Int32, y : Int32, z : Int32) -> Int32 {
  (z * self.ny + y) * self.nx + x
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
/// Inserts an obstacle bounding box inflated by `margin`.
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
  for z in 0..<self.nz {
    for y in 0..<self.ny {
      for x in 0..<self.nx {
        if self.cell_box(x, y, z).intersects(inflated) {
          self.blocked[self.idx(x, y, z)] = true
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
  if x < 0 || x >= self.nx || y < 0 || y >= self.ny || z < 0 || z >= self.nz {
    return false
  }
  !self.blocked[self.idx(x, y, z)]
}

///|
/// Finds a collision-free 3D voxel path using 6-neighbor A* and returns its
/// sequence of convex `SafeCorridor3D` boxes.
pub fn OctreeNav::find_corridor(
  self : OctreeNav,
  start : @moonmath.Vec3,
  goal : @moonmath.Vec3,
) -> SafeCorridor3D? {
  let sx = ((start.x - self.origin.x) / self.voxel_size).floor().to_int()
  let sy = ((start.y - self.origin.y) / self.voxel_size).floor().to_int()
  let sz = ((start.z - self.origin.z) / self.voxel_size).floor().to_int()
  let gx = ((goal.x - self.origin.x) / self.voxel_size).floor().to_int()
  let gy = ((goal.y - self.origin.y) / self.voxel_size).floor().to_int()
  let gz = ((goal.z - self.origin.z) / self.voxel_size).floor().to_int()
  if sx < 0 ||
    sx >= self.nx ||
    sy < 0 ||
    sy >= self.ny ||
    sz < 0 ||
    sz >= self.nz ||
    gx < 0 ||
    gx >= self.nx ||
    gy < 0 ||
    gy >= self.ny ||
    gz < 0 ||
    gz >= self.nz {
    return None
  }
  let s_i = self.idx(sx, sy, sz)
  let g_i = self.idx(gx, gy, gz)
  if self.blocked[s_i] || self.blocked[g_i] {
    return None
  }
  let total = self.nx * self.ny * self.nz
  let g_cost = Array::make(total, 1.0e30)
  let parent = Array::make(total, -1)
  let closed = Array::make(total, false)
  g_cost[s_i] = 0.0
  parent[s_i] = s_i
  let open : Array[Int32] = [s_i]
  let dirs = [
    (1, 0, 0),
    (-1, 0, 0),
    (0, 1, 0),
    (0, -1, 0),
    (0, 0, 1),
    (0, 0, -1),
  ]
  let unpack = fn(i : Int32) -> (Int32, Int32, Int32) {
    let x = i % self.nx
    let t = i / self.nx
    let y = t % self.ny
    let z = t / self.ny
    (x, y, z)
  }
  while !open.is_empty() {
    let mut bi = 0
    let mut bf = 1.0e30
    for oi in 0..<open.length() {
      let u = open[oi]
      let (ux, uy, uz) = unpack(u)
      let h = (ux - gx).abs() + (uy - gy).abs() + (uz - gz).abs()
      let f = g_cost[u] + h.to_double()
      if f < bf {
        bf = f
        bi = oi
      }
    }
    let u = open.remove(bi)
    if u == g_i {
      let boxes : Array[Aabb3] = []
      let mut cur = g_i
      while cur != parent[cur] {
        let (cx, cy, cz) = unpack(cur)
        boxes.push(self.cell_box(cx, cy, cz))
        cur = parent[cur]
      }
      boxes.push(self.cell_box(sx, sy, sz))
      boxes.rev_in_place()
      return Some({ boxes, })
    }
    closed[u] = true
    let (ux, uy, uz) = unpack(u)
    for d in dirs {
      let nx = ux + d.0
      let ny = uy + d.1
      let nz = uz + d.2
      if nx >= 0 &&
        nx < self.nx &&
        ny >= 0 &&
        ny < self.ny &&
        nz >= 0 &&
        nz < self.nz {
        let v = self.idx(nx, ny, nz)
        if !self.blocked[v] && !closed[v] {
          let ng = g_cost[u] + 1.0
          if ng < g_cost[v] {
            g_cost[v] = ng
            parent[v] = u
            if !open.contains(v) {
              open.push(v)
            }
          }
        }
      }
    }
  }
  None
}

///|
/// Computes a 3D spherical reciprocal collision-avoidance velocity for a drone
/// or underwater vehicle against nearby neighbor positions and radii.
pub fn orca_3d(
  pos : @moonmath.Vec3,
  pref_vel : @moonmath.Vec3,
  radius : Float,
  max_speed : Float,
  others : ArrayView[(@moonmath.Vec3, Float)],
) -> @moonmath.Vec3 {
  let mut vx = pref_vel.x
  let mut vy = pref_vel.y
  let mut vz = pref_vel.z
  for other in others {
    let dx = pos.x - other.0.x
    let dy = pos.y - other.0.y
    let dz = pos.z - other.0.z
    let d2 = dx * dx + dy * dy + dz * dz
    let min_sep = radius + other.1 + 0.25
    if d2 < min_sep * min_sep && d2 > 1.0e-6 {
      let d = d2.sqrt()
      let push = (min_sep - d) / min_sep * max_speed * 1.6
      vx = vx + dx / d * push
      vy = vy + dy / d * push
      vz = vz + dz / d * push
    }
  }
  let s2 = vx * vx + vy * vy + vz * vz
  if s2 > max_speed * max_speed && s2 > 1.0e-6 {
    let s = max_speed / s2.sqrt()
    vx = vx * s
    vy = vy * s
    vz = vz * s
  }
  @moonmath.Vec3::new(vx, vy, vz)
}
