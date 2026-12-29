// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Tiled navigation mesh with dirty-tile incremental rebuild, dynamic obstacle
// carving (box & cylinder), and off-mesh links (jumps, ladders, portals).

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
  radius : Float
  area : Int32
}

///|
/// Dynamic tile cache managing grid tiles, obstacles, dirty tracking, and links.
pub struct TileCache {
  cols : Int32
  rows : Int32
  cell_size : Float
  tile_size : Int32
  tiles_x : Int32
  tiles_z : Int32
  base_blocked : Array[(Int32, Int32)]
  boxes : Array[BoxObstacle]
  cylinders : Array[CylinderObstacle]
  links : Array[OffMeshLink]
  dirty : Array[Bool]
  tile_cells : Array[Array[(Int32, Int32)]]
  mut next_id : Int32
  mut last_rebuilt : Int32
}

///|
/// Creates a `TileCache` covering a `cols * rows` cell grid.
pub fn TileCache::new(
  cols : Int32,
  rows : Int32,
  cell_size : Float,
  base_blocked~ : Array[(Int32, Int32)] = [],
) -> TileCache {
  TileCache::new_tiled(cols, rows, cell_size, tile_size=16, base_blocked~)
}

///|
/// Creates a tiled `TileCache` partitioned into `tile_size x tile_size` cell tiles.
pub fn TileCache::new_tiled(
  cols : Int32,
  rows : Int32,
  cell_size : Float,
  tile_size~ : Int32 = 8,
  base_blocked~ : Array[(Int32, Int32)] = [],
) -> TileCache {
  let ts = if tile_size < 1 { 1 } else { tile_size }
  let tiles_x = if cols <= 0 { 0 } else { (cols + ts - 1) / ts }
  let tiles_z = if rows <= 0 { 0 } else { (rows + ts - 1) / ts }
  let n_tiles = tiles_x * tiles_z
  {
    cols,
    rows,
    cell_size,
    tile_size: ts,
    tiles_x,
    tiles_z,
    base_blocked,
    boxes: [],
    cylinders: [],
    links: [],
    dirty: Array::make(n_tiles, true),
    tile_cells: Array::makei(n_tiles, fn(_) { [] }),
    next_id: 1,
    last_rebuilt: 0,
  }
}

///|
fn TileCache::mark_aabb_dirty(
  self : TileCache,
  min_x : Float,
  min_z : Float,
  max_x : Float,
  max_z : Float,
) -> Unit {
  if self.tiles_x <= 0 || self.tiles_z <= 0 || self.cell_size <= 0.0 {
    return
  }
  let span = Float::from_int(self.tile_size) * self.cell_size
  let tx0 = (min_x / span).floor().to_int()
  let tz0 = (min_z / span).floor().to_int()
  let tx1 = (max_x / span).floor().to_int()
  let tz1 = (max_z / span).floor().to_int()
  let cx0 = if tx0 < 0 { 0 } else { tx0 }
  let cz0 = if tz0 < 0 { 0 } else { tz0 }
  let cx1 = if tx1 >= self.tiles_x { self.tiles_x - 1 } else { tx1 }
  let cz1 = if tz1 >= self.tiles_z { self.tiles_z - 1 } else { tz1 }
  for tz = cz0; tz <= cz1; tz = tz + 1 {
    for tx = cx0; tx <= cx1; tx = tx + 1 {
      self.dirty[tz * self.tiles_x + tx] = true
    }
  }
}

///|
/// Returns the number of tiles currently marked dirty.
pub fn TileCache::dirty_count(self : TileCache) -> Int32 {
  let mut c = 0
  for d in self.dirty {
    if d {
      c = c + 1
    }
  }
  c
}

///|
/// Returns how many tiles were rebuilt during the last `rebuild_dirty` call.
pub fn TileCache::last_rebuilt_tiles(self : TileCache) -> Int32 {
  self.last_rebuilt
}

///|
/// Adds a dynamic box obstacle, marking only intersecting tiles dirty.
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
  self.mark_aabb_dirty(min_x, min_z, max_x, max_z)
  id
}

///|
/// Adds a dynamic cylinder obstacle, marking only intersecting tiles dirty.
pub fn TileCache::add_cylinder(
  self : TileCache,
  cx : Float,
  cz : Float,
  radius : Float,
) -> Int32 {
  let id = self.next_id
  self.next_id = self.next_id + 1
  self.cylinders.push({ id, cx, cz, radius, })
  self.mark_aabb_dirty(cx - radius, cz - radius, cx + radius, cz + radius)
  id
}

///|
/// Removes a previously added box or cylinder obstacle by id and marks its tiles dirty.
pub fn TileCache::remove_obstacle(self : TileCache, id : Int32) -> Unit {
  for b in self.boxes {
    if b.id == id {
      self.mark_aabb_dirty(b.min_x, b.min_z, b.max_x, b.max_z)
    }
  }
  for c in self.cylinders {
    if c.id == id {
      self.mark_aabb_dirty(
        c.cx - c.radius,
        c.cz - c.radius,
        c.cx + c.radius,
        c.cz + c.radius,
      )
    }
  }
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
  self.links.push({ from_poly, to_poly, bidirectional, radius: 0.5, area: 0, })
}

///|
/// Registers an off-mesh link with explicit traversal radius and area id.
pub fn TileCache::add_link_ex(
  self : TileCache,
  from_poly : Int32,
  to_poly : Int32,
  bidirectional~ : Bool = true,
  radius~ : Float = 0.5,
  area~ : Int32 = 0,
) -> Unit {
  self.links.push({ from_poly, to_poly, bidirectional, radius, area, })
}

///|
fn TileCache::rebuild_tile(self : TileCache, tx : Int32, tz : Int32) -> Unit {
  let tidx = tz * self.tiles_x + tx
  let out : Array[(Int32, Int32)] = []
  let x0 = tx * self.tile_size
  let z0 = tz * self.tile_size
  let x1 = if x0 + self.tile_size < self.cols {
    x0 + self.tile_size
  } else {
    self.cols
  }
  let z1 = if z0 + self.tile_size < self.rows {
    z0 + self.tile_size
  } else {
    self.rows
  }
  for z = z0; z < z1; z = z + 1 {
    for x = x0; x < x1; x = x + 1 {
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
        out.push((x, z))
      }
    }
  }
  self.tile_cells[tidx] = out
  self.dirty[tidx] = false
}

///|
/// Rebuilds only dirty tiles, stitches all blocked cells and off-mesh links,
/// and returns the updated `NavMesh`.
pub fn TileCache::rebuild(self : TileCache) -> @spec.NavMesh {
  let mut rebuilt = 0
  for tz = 0; tz < self.tiles_z; tz = tz + 1 {
    for tx = 0; tx < self.tiles_x; tx = tx + 1 {
      let tidx = tz * self.tiles_x + tx
      if self.dirty[tidx] {
        self.rebuild_tile(tx, tz)
        rebuilt = rebuilt + 1
      }
    }
  }
  self.last_rebuilt = rebuilt
  let blocked : Array[(Int32, Int32)] = self.base_blocked.copy()
  for cells in self.tile_cells {
    for cell in cells {
      blocked.push(cell)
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
