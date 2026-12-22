// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Tiled navigation mesh with dynamic obstacle carving (box & cylinder) and
// one-way or bidirectional off-mesh links (jumps, ladders, portals).

///|
/// Dynamic axis-aligned box obstacle carved out of affected tiles.
#derive(Eq, Debug)
pub(all) struct BoxObstacle {
  id : Int32
  min_x : Float
  min_z : Float
  max_x : Float
  max_z : Float
}

///|
/// Dynamic cylindrical obstacle carved out of affected tiles.
#derive(Eq, Debug)
pub(all) struct CylinderObstacle {
  id : Int32
  cx : Float
  cz : Float
  radius : Float
}

///|
/// Off-mesh transition connecting two otherwise disjoint polygons.
#derive(Eq, Debug)
pub(all) struct OffMeshLink {
  from_poly : Int32
  to_poly : Int32
  bidirectional : Bool
}

///|
/// Dynamic tile cache managing grid dimensions, obstacles, and off-mesh links.
pub struct TileCache {
  cols : Int32
  rows : Int32
  cell_size : Float
  base_blocked : Array[(Int32, Int32)]
  boxes : Array[BoxObstacle]
  cylinders : Array[CylinderObstacle]
  links : Array[OffMeshLink]
  mut next_id : Int32
}

///|
/// Creates a `TileCache` covering a `cols * rows` cell grid.
pub fn TileCache::new(
  cols : Int32,
  rows : Int32,
  cell_size : Float,
  base_blocked~ : Array[(Int32, Int32)] = [],
) -> TileCache {
  {
    cols,
    rows,
    cell_size,
    base_blocked,
    boxes: [],
    cylinders: [],
    links: [],
    next_id: 1,
  }
}

///|
/// Adds a dynamic box obstacle and returns its handle id.
pub fn TileCache::add_box(
  self : TileCache,
  min_x : Float,
  min_z : Float,
  max_x : Float,
  max_z : Float,
) -> Int32 {
  let id = self.next_id
  self.next_id = self.next_id + 1
  self.boxes.push({ id, min_x, min_z, max_x, max_z, })
  id
}

///|
/// Adds a dynamic cylinder obstacle and returns its handle id.
pub fn TileCache::add_cylinder(
  self : TileCache,
  cx : Float,
  cz : Float,
  radius : Float,
) -> Int32 {
  let id = self.next_id
  self.next_id = self.next_id + 1
  self.cylinders.push({ id, cx, cz, radius, })
  id
}

///|
/// Removes a previously added box or cylinder obstacle by id.
pub fn TileCache::remove_obstacle(self : TileCache, id : Int32) -> Unit {
  self.boxes.retain(fn(b) { b.id != id })
  self.cylinders.retain(fn(c) { c.id != id })
}

///|
/// Registers an off-mesh link between `from_poly` and `to_poly`.
pub fn TileCache::add_link(
  self : TileCache,
  from_poly : Int32,
  to_poly : Int32,
  bidirectional~ : Bool = true,
) -> Unit {
  self.links.push({ from_poly, to_poly, bidirectional, })
}

///|
/// Rebuilds the active `NavMesh` with all current dynamic obstacles carved out
/// and all off-mesh links connected.
pub fn TileCache::rebuild(self : TileCache) -> @spec.NavMesh {
  let blocked : Array[(Int32, Int32)] = self.base_blocked.copy()
  for z in 0..<self.rows {
    for x in 0..<self.cols {
      let cx = (Float::from_int(x) + 0.5) * self.cell_size
      let cz = (Float::from_int(z) + 0.5) * self.cell_size
      let mut hit = false
      for b in self.boxes {
        if cx >= b.min_x && cx <= b.max_x && cz >= b.min_z && cz <= b.max_z {
          hit = true
          break
        }
      }
      if !hit {
        for c in self.cylinders {
          let dx = cx - c.cx
          let dz = cz - c.cz
          if dx * dx + dz * dz <= c.radius * c.radius {
            hit = true
            break
          }
        }
      }
      if hit {
        blocked.push((x, z))
      }
    }
  }
  let mesh = build_grid_navmesh(self.cols, self.rows, self.cell_size, blocked)
  for ln in self.links {
    if ln.from_poly >= 0 &&
      ln.from_poly < mesh.polys.length() &&
      ln.to_poly >= 0 &&
      ln.to_poly < mesh.polys.length() {
      mesh.polys[ln.from_poly].neighbors.push(ln.to_poly)
      if ln.bidirectional {
        mesh.polys[ln.to_poly].neighbors.push(ln.from_poly)
      }
    }
  }
  mesh
}
