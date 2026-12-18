///|
/// Dimensional settings for voxelising ground: cell footprint, cell height and walkable slope.
#derive(Eq, Debug)
pub(all) struct VoxelConfig {
  cell_size : Float
  cell_height : Float
  walkable_slope_deg : Float
}

///|
/// Builds one axis-aligned convex polygon per walkable grid cell and links 4-neighbour cells.
pub fn build_grid_navmesh(
  cols : Int32,
  rows : Int32,
  cell_size : Float,
  blocked : Array[(Int32, Int32)],
) -> @spec.NavMesh {
  let blocked_map : Map[(Int32, Int32), Bool] = Map([])
  for b in blocked {
    blocked_map[b] = true
  }
  let poly_ids : Map[(Int32, Int32), Int32] = Map([])
  let polys : Array[@spec.NavPoly] = []
  for z = 0; z < rows; z = z + 1 {
    for x = 0; x < cols; x = x + 1 {
      if blocked_map.get((x, z)).unwrap_or(false) {
        continue
      }
      let id = polys.length()
      poly_ids[(x, z)] = id
      let x0 = Float::from_int(x) * cell_size
      let z0 = Float::from_int(z) * cell_size
      let x1 = x0 + cell_size
      let z1 = z0 + cell_size
      let cx = (x0 + x1) * 0.5
      let cz = (z0 + z1) * 0.5
      polys.push({
        id,
        verts: [
          @moonmath.Vec3::new(x0, 0.0, z0),
          @moonmath.Vec3::new(x1, 0.0, z0),
          @moonmath.Vec3::new(x1, 0.0, z1),
          @moonmath.Vec3::new(x0, 0.0, z1),
        ],
        neighbors: [],
        area: 0,
        center: @moonmath.Vec3::new(cx, 0.0, cz),
      })
    }
  }
  let dirs = [(1, 0), (-1, 0), (0, 1), (0, -1)]
  for z = 0; z < rows; z = z + 1 {
    for x = 0; x < cols; x = x + 1 {
      match poly_ids.get((x, z)) {
        Some(pid) =>
          for d in dirs {
            match poly_ids.get((x + d.0, z + d.1)) {
              Some(nid) => polys[pid].neighbors.push(nid)
              None => ()
            }
          }
        None => ()
      }
    }
  }
  { polys, }
}
