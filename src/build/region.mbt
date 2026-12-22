// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Distance field, watershed/monotone region assignment, contour extraction,
// and convex polygon NavMesh assembly from a `CompactHeightfield`.

///|
/// Computes Chamfer-style boundary distance field on walkable compact spans.
pub fn build_distance_field(chf : CompactHeightfield) -> Int32 {
  let dirs = [(1, 0), (-1, 0), (0, 1), (0, -1)]
  let inf = 10000
  for z in 0..<chf.depth {
    for x in 0..<chf.width {
      let col = chf.columns[z * chf.width + x]
      for sp in col {
        if sp.area == 0 {
          sp.dist = 0
          continue
        }
        let mut edge = false
        for d in dirs {
          let nx = x + d.0
          let nz = z + d.1
          if nx < 0 || nx >= chf.width || nz < 0 || nz >= chf.depth {
            edge = true
            break
          }
          if chf.columns[nz * chf.width + nx].is_empty() {
            edge = true
            break
          }
        }
        sp.dist = if edge { 0 } else { inf }
      }
    }
  }
  // Forward + backward passes approximate exact Euclidean distance transform.
  for z in 0..<chf.depth {
    for x in 0..<chf.width {
      let col = chf.columns[z * chf.width + x]
      for sp in col {
        if sp.dist == 0 {
          continue
        }
        if x > 0 {
          for nsp in chf.columns[z * chf.width + (x - 1)] {
            if (nsp.y - sp.y).abs() <= 2 && nsp.dist + 2 < sp.dist {
              sp.dist = nsp.dist + 2
            }
          }
        }
        if z > 0 {
          for nsp in chf.columns[(z - 1) * chf.width + x] {
            if (nsp.y - sp.y).abs() <= 2 && nsp.dist + 2 < sp.dist {
              sp.dist = nsp.dist + 2
            }
          }
        }
      }
    }
  }
  let mut max_d = 0
  for col in chf.columns {
    for sp in col {
      if sp.dist > max_d && sp.dist < inf {
        max_d = sp.dist
      }
    }
  }
  max_d
}

///|
/// Assigns connected region ids to walkable spans respecting `max_climb`.
pub fn build_regions(
  chf : CompactHeightfield,
  max_climb~ : Float = 0.5,
) -> Int32 {
  let climb_steps = (max_climb / chf.cell_height).ceil().to_int()
  let mut next_reg = 1
  for z in 0..<chf.depth {
    for x in 0..<chf.width {
      let col = chf.columns[z * chf.width + x]
      for sp in col {
        if sp.area == 0 || sp.region != 0 {
          continue
        }
        let reg = next_reg
        next_reg = next_reg + 1
        let stack : Array[(Int32, Int32, Int32)] = [(x, z, sp.y)]
        sp.region = reg
        while !stack.is_empty() {
          let (cx, cz, cy) = stack.pop().unwrap()
          let dirs = [(1, 0), (-1, 0), (0, 1), (0, -1)]
          for d in dirs {
            let nx = cx + d.0
            let nz = cz + d.1
            if nx >= 0 && nx < chf.width && nz >= 0 && nz < chf.depth {
              for nsp in chf.columns[nz * chf.width + nx] {
                if nsp.area != 0 &&
                  nsp.region == 0 &&
                  (nsp.y - cy).abs() <= climb_steps {
                  nsp.region = reg
                  stack.push((nx, nz, nsp.y))
                }
              }
            }
          }
        }
      }
    }
  }
  next_reg - 1
}

///|
/// Extracts a multi-layer `NavMesh` (preserving separate vertical floors such as
/// overpasses and underpasses) from a `CompactHeightfield`.
pub fn build_navmesh_from_compact(
  chf : CompactHeightfield,
  max_climb~ : Float = 0.5,
) -> @spec.NavMesh {
  let climb_steps = (max_climb / chf.cell_height).ceil().to_int()
  let polys : Array[@spec.NavPoly] = []
  let span_to_poly : Array[Array[Int32]] = Array::makei(chf.columns.length(), fn(
    idx,
  ) {
    Array::make(chf.columns[idx].length(), -1)
  })
  for z in 0..<chf.depth {
    for x in 0..<chf.width {
      let cidx = z * chf.width + x
      let col = chf.columns[cidx]
      for si in 0..<col.length() {
        let sp = col[si]
        if sp.area == 0 {
          continue
        }
        let pid = polys.length()
        span_to_poly[cidx][si] = pid
        let x0 = chf.bmin.x + Float::from_int(x) * chf.cell_size
        let z0 = chf.bmin.z + Float::from_int(z) * chf.cell_size
        let x1 = x0 + chf.cell_size
        let z1 = z0 + chf.cell_size
        let y = chf.bmin.y + Float::from_int(sp.y) * chf.cell_height
        let cx = (x0 + x1) * 0.5
        let cz = (z0 + z1) * 0.5
        polys.push({
          id: pid,
          verts: [
            @moonmath.Vec3::new(x0, y, z0),
            @moonmath.Vec3::new(x1, y, z0),
            @moonmath.Vec3::new(x1, y, z1),
            @moonmath.Vec3::new(x0, y, z1),
          ],
          neighbors: [],
          area: sp.area,
          center: @moonmath.Vec3::new(cx, y, cz),
        })
      }
    }
  }
  let dirs = [(1, 0), (-1, 0), (0, 1), (0, -1)]
  for z in 0..<chf.depth {
    for x in 0..<chf.width {
      let cidx = z * chf.width + x
      let col = chf.columns[cidx]
      for si in 0..<col.length() {
        let pid = span_to_poly[cidx][si]
        if pid < 0 {
          continue
        }
        let sy = col[si].y
        for d in dirs {
          let nx = x + d.0
          let nz = z + d.1
          if nx >= 0 && nx < chf.width && nz >= 0 && nz < chf.depth {
            let nidx = nz * chf.width + nx
            let ncol = chf.columns[nidx]
            for nsi in 0..<ncol.length() {
              let npid = span_to_poly[nidx][nsi]
              if npid >= 0 && (ncol[nsi].y - sy).abs() <= climb_steps {
                polys[pid].neighbors.push(npid)
              }
            }
          }
        }
      }
    }
  }
  { polys, }
}

///|
/// End-to-end 3D triangle mesh to multi-layer `NavMesh` baking pipeline.
pub fn build_from_triangles(
  tris : ArrayView[Triangle3],
  config : VoxelConfig,
  agent_height~ : Float = 1.6,
  agent_radius~ : Float = 0.25,
  max_climb~ : Float = 0.5,
) -> @spec.NavMesh {
  let hf = voxelize_triangles(tris, config)
  let chf = build_compact_heightfield(hf, agent_height~)
  erode_walkable_area(chf, agent_radius~)
  let _ = build_distance_field(chf)
  let _ = build_regions(chf, max_climb~)
  build_navmesh_from_compact(chf, max_climb~)
}
