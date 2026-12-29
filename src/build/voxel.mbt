// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// 3D triangle voxelization, heightfield construction, compact open-span
// heightfield filtering (clearance, climb, radius erosion), and multi-layer
// navigation mesh baking.

///|
/// One world-space triangle feeding the voxel NavMesh baker.
#derive(Eq, Debug)
pub(all) struct Triangle3 {
  a : @moonmath.Vec3
  b : @moonmath.Vec3
  c : @moonmath.Vec3
  area : Int32
}

///|
/// Constructs a walkable `Triangle3` with optional area id.
pub fn Triangle3::new(
  a : @moonmath.Vec3,
  b : @moonmath.Vec3,
  c : @moonmath.Vec3,
  area~ : Int32 = 1,
) -> Triangle3 {
  { a, b, c, area, }
}

///|
/// Solid voxel height span `[smin, smax]` in quantized cell-height units.
#derive(Eq, Debug)
pub(all) struct SolidSpan {
  smin : Int32
  smax : Int32
  area : Int32
}

///|
/// Raw voxel heightfield holding sorted solid spans per `(x, z)` column.
pub struct Heightfield {
  width : Int32
  depth : Int32
  bmin : @moonmath.Vec3
  cell_size : Float
  cell_height : Float
  columns : Array[Array[SolidSpan]]
}

///|
/// Walkable open span sitting atop a solid surface with vertical headroom `h`.
#derive(Eq, Debug)
pub(all) struct CompactSpan {
  y : Int32
  h : Int32
  mut area : Int32
  mut dist : Int32
  mut region : Int32
}

///|
/// Compact open-span heightfield supporting multi-layer surfaces (e.g. bridges).
pub struct CompactHeightfield {
  width : Int32
  depth : Int32
  bmin : @moonmath.Vec3
  cell_size : Float
  cell_height : Float
  columns : Array[Array[CompactSpan]]
}

///|
fn tri_walkable(tri : Triangle3, max_slope_deg : Float) -> Bool {
  let ab = @moonmath.Vec3::new(
    tri.b.x - tri.a.x,
    tri.b.y - tri.a.y,
    tri.b.z - tri.a.z,
  )
  let ac = @moonmath.Vec3::new(
    tri.c.x - tri.a.x,
    tri.c.y - tri.a.y,
    tri.c.z - tri.a.z,
  )
  let nx = ab.y * ac.z - ab.z * ac.y
  let ny = ab.z * ac.x - ab.x * ac.z
  let nz = ab.x * ac.y - ab.y * ac.x
  let len = (nx * nx + ny * ny + nz * nz).sqrt()
  if len < 1.0e-7 {
    return false
  }
  let up_cos = ny / len
  let cos_lim = Float::from_double(
    @math.cos(max_slope_deg.to_double() * 0.017453292519943295),
  )
  up_cos >= cos_lim
}

///|
/// Voxelizes 3D triangles into a `Heightfield` with slope filtering.
pub fn voxelize_triangles(
  tris : ArrayView[Triangle3],
  config : VoxelConfig,
) -> Heightfield {
  if tris.is_empty() {
    return {
      width: 0,
      depth: 0,
      bmin: @moonmath.Vec3::new(0.0, 0.0, 0.0),
      cell_size: config.cell_size,
      cell_height: config.cell_height,
      columns: [],
    }
  }
  let mut minx = tris[0].a.x
  let mut miny = tris[0].a.y
  let mut minz = tris[0].a.z
  let mut maxx = minx
  let mut maxz = minz
  for t in tris {
    for v in [t.a, t.b, t.c] {
      if v.x < minx {
        minx = v.x
      }
      if v.y < miny {
        miny = v.y
      }
      if v.z < minz {
        minz = v.z
      }
      if v.x > maxx {
        maxx = v.x
      }
      if v.z > maxz {
        maxz = v.z
      }
    }
  }
  let cs = if config.cell_size > 1.0e-4 { config.cell_size } else { 0.5 }
  let ch = if config.cell_height > 1.0e-4 { config.cell_height } else { 0.25 }
  let width = ((maxx - minx) / cs).floor().to_int() + 1
  let depth = ((maxz - minz) / cs).floor().to_int() + 1
  let columns : Array[Array[SolidSpan]] = Array::makei(width * depth, fn(_) {
    []
  })
  for t in tris {
    let area = if tri_walkable(t, config.walkable_slope_deg) {
      t.area
    } else {
      0
    }
    let t_minx = [t.a.x, t.b.x, t.c.x].fold(init=t.a.x, fn(a, b) {
      if b < a {
        b
      } else {
        a
      }
    })
    let t_maxx = [t.a.x, t.b.x, t.c.x].fold(init=t.a.x, fn(a, b) {
      if b > a {
        b
      } else {
        a
      }
    })
    let t_minz = [t.a.z, t.b.z, t.c.z].fold(init=t.a.z, fn(a, b) {
      if b < a {
        b
      } else {
        a
      }
    })
    let t_maxz = [t.a.z, t.b.z, t.c.z].fold(init=t.a.z, fn(a, b) {
      if b > a {
        b
      } else {
        a
      }
    })
    let t_miny = [t.a.y, t.b.y, t.c.y].fold(init=t.a.y, fn(a, b) {
      if b < a {
        b
      } else {
        a
      }
    })
    let t_maxy = [t.a.y, t.b.y, t.c.y].fold(init=t.a.y, fn(a, b) {
      if b > a {
        b
      } else {
        a
      }
    })
    let smin = ((t_miny - miny) / ch).floor().to_int()
    let smax = ((t_maxy - miny) / ch).floor().to_int() + 1
    let x0 = ((t_minx - minx) / cs).floor().to_int()
    let x1 = ((t_maxx - minx) / cs).floor().to_int()
    let z0 = ((t_minz - minz) / cs).floor().to_int()
    let z1 = ((t_maxz - minz) / cs).floor().to_int()
    for z in z0..<=z1 {
      for x in x0..<=x1 {
        if x >= 0 && x < width && z >= 0 && z < depth {
          let col = columns[z * width + x]
          col.push({ smin, smax, area, })
        }
      }
    }
  }
  for col in columns {
    col.sort_by(fn(a, b) { a.smin - b.smin })
  }
  {
    width,
    depth,
    bmin: @moonmath.Vec3::new(minx, miny, minz),
    cell_size: cs,
    cell_height: ch,
    columns,
  }
}

///|
/// Converts a `Heightfield` into a `CompactHeightfield` filtering walkable
/// open spans by vertical headroom `agent_height`.
pub fn build_compact_heightfield(
  hf : Heightfield,
  agent_height~ : Float = 1.6,
) -> CompactHeightfield {
  let min_h = (agent_height / hf.cell_height).ceil().to_int()
  let max_h = 10000
  let columns : Array[Array[CompactSpan]] = Array::makei(hf.columns.length(), fn(
    idx,
  ) {
    let solid = hf.columns[idx]
    let out : Array[CompactSpan] = []
    for i in 0..<solid.length() {
      let sp = solid[i]
      if sp.area == 0 {
        continue
      }
      let top = sp.smax
      let ceiling = if i + 1 < solid.length() {
        solid[i + 1].smin
      } else {
        top + max_h
      }
      let h = ceiling - top
      if h >= min_h {
        out.push({ y: top, h, area: sp.area, dist: 0, region: 0, })
      }
    }
    out
  })
  {
    width: hf.width,
    depth: hf.depth,
    bmin: hf.bmin,
    cell_size: hf.cell_size,
    cell_height: hf.cell_height,
    columns,
  }
}

///|
/// Erodes walkable spans within `agent_radius` of non-walkable boundaries.
pub fn erode_walkable_area(
  chf : CompactHeightfield,
  agent_radius~ : Float = 0.25,
) -> Unit {
  let r_cells = (agent_radius / chf.cell_size).floor().to_int()
  if r_cells <= 0 {
    return
  }
  let dirs = [(1, 0), (-1, 0), (0, 1), (0, -1)]
  for z in 0..<chf.depth {
    for x in 0..<chf.width {
      let col = chf.columns[z * chf.width + x]
      for sp in col {
        let mut border = false
        for d in dirs {
          let nx = x + d.0
          let nz = z + d.1
          if nx < 0 || nx >= chf.width || nz < 0 || nz >= chf.depth {
            border = true
            break
          }
          if chf.columns[nz * chf.width + nx].is_empty() {
            border = true
            break
          }
        }
        sp.dist = if border { 0 } else { r_cells + 1 }
      }
    }
  }
  for z in 0..<chf.depth {
    for x in 0..<chf.width {
      let col = chf.columns[z * chf.width + x]
      for sp in col {
        if sp.dist < r_cells {
          sp.area = 0
        }
      }
    }
  }
}

///|
/// Validates `cfg`, enforces `max_voxels`, and voxelizes 3D triangles.
pub fn voxelize_checked(
  tris : ArrayView[Triangle3],
  cfg : @spec.NavBuildConfig,
) -> Heightfield raise @spec.PathError {
  cfg.validate()
  if tris.is_empty() {
    return {
      width: 0,
      depth: 0,
      bmin: @moonmath.Vec3::new(0.0, 0.0, 0.0),
      cell_size: cfg.cell_size,
      cell_height: cfg.cell_height,
      columns: [],
    }
  }
  let mut minx = tris[0].a.x
  let mut maxx = minx
  let mut minz = tris[0].a.z
  let mut maxz = minz
  for t in tris {
    for v in [t.a, t.b, t.c] {
      if v.x < minx {
        minx = v.x
      }
      if v.x > maxx {
        maxx = v.x
      }
      if v.z < minz {
        minz = v.z
      }
      if v.z > maxz {
        maxz = v.z
      }
    }
  }
  let w = ((maxx - minx) / cfg.cell_size).floor().to_int64() + 1L
  let d = ((maxz - minz) / cfg.cell_size).floor().to_int64() + 1L
  if w * d > cfg.max_voxels.to_int64() {
    raise @spec.PathError::exceeded("voxel grid exceeds max_voxels limit")
  }
  voxelize_triangles(tris, {
    cell_size: cfg.cell_size,
    cell_height: cfg.cell_height,
    walkable_slope_deg: cfg.max_slope_deg,
  })
}
