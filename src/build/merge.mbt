///|
/// Height sample recorded inside a merged navigation polygon.
#derive(Eq, Debug)
pub(all) struct DetailSample {
  poly_id : Int32
  pos : @moonmath.Vec3
}

///|
/// Detailed surface elevation samples accompanying a merged `NavMesh`.
#derive(Eq, Debug)
pub(all) struct DetailMesh {
  samples : Array[DetailSample]
}

///|
fn perp_dist(
  p : @moonmath.Vec2,
  a : @moonmath.Vec2,
  b : @moonmath.Vec2,
) -> Float {
  let dx = b.x - a.x
  let dy = b.y - a.y
  let len = (dx * dx + dy * dy).sqrt()
  if len < 1.0e-7 {
    let ex = p.x - a.x
    let ey = p.y - a.y
    return (ex * ex + ey * ey).sqrt()
  }
  ((p.x - a.x) * dy - (p.y - a.y) * dx).abs() / len
}

///|
fn dp_rec(
  pts : ArrayView[@moonmath.Vec2],
  lo : Int32,
  hi : Int32,
  eps : Float,
  keep : Array[Bool],
) -> Unit {
  if hi <= lo + 1 {
    return
  }
  let mut max_d : Float = -1.0
  let mut idx = lo
  for i = lo + 1; i < hi; i = i + 1 {
    let d = perp_dist(pts[i], pts[lo], pts[hi])
    if d > max_d {
      max_d = d
      idx = i
    }
  }
  if max_d > eps {
    keep[idx] = true
    dp_rec(pts, lo, idx, eps, keep)
    dp_rec(pts, idx, hi, eps, keep)
  }
}

///|
/// Simplifies a 2D contour polyline using the Douglas-Peucker algorithm.
pub fn douglas_peucker(
  pts : ArrayView[@moonmath.Vec2],
  eps : Float,
) -> Array[@moonmath.Vec2] {
  let n = pts.length()
  if n <= 2 {
    return pts.to_owned()
  }
  let keep = Array::make(n, false)
  keep[0] = true
  keep[n - 1] = true
  dp_rec(pts, 0, n - 1, eps, keep)
  let out : Array[@moonmath.Vec2] = []
  for i = 0; i < n; i = i + 1 {
    if keep[i] {
      out.push(pts[i])
    }
  }
  out
}

///|
fn rect_overlap_1d(a0 : Int32, a1 : Int32, b0 : Int32, b1 : Int32) -> Bool {
  a0 < b1 && b0 < a1
}

///|
/// Merges walkable grid cells into maximal axis-aligned convex rectangles
/// with exact bidirectional shared-edge neighbor links.
pub fn merge_grid_polys(
  cols : Int32,
  rows : Int32,
  cell_size : Float,
  blocked : Array[(Int32, Int32)],
) -> @spec.NavMesh {
  if cols <= 0 || rows <= 0 {
    return { polys: [], }
  }
  let total = cols * rows
  let is_blocked = Array::make(total, false)
  for b in blocked {
    if b.0 >= 0 && b.0 < cols && b.1 >= 0 && b.1 < rows {
      is_blocked[b.1 * cols + b.0] = true
    }
  }
  let used = Array::make(total, false)
  let rects : Array[(Int32, Int32, Int32, Int32)] = []
  let polys : Array[@spec.NavPoly] = []
  for z = 0; z < rows; z = z + 1 {
    for x = 0; x < cols; x = x + 1 {
      let i0 = z * cols + x
      if is_blocked[i0] || used[i0] {
        continue
      }
      let mut x1 = x + 1
      while x1 < cols {
        let idx = z * cols + x1
        if is_blocked[idx] || used[idx] {
          break
        }
        x1 = x1 + 1
      }
      let mut z1 = z + 1
      while z1 < rows {
        let mut ok = true
        for cx = x; cx < x1; cx = cx + 1 {
          let idx = z1 * cols + cx
          if is_blocked[idx] || used[idx] {
            ok = false
            break
          }
        }
        if !ok {
          break
        }
        z1 = z1 + 1
      }
      for cz = z; cz < z1; cz = cz + 1 {
        for cx = x; cx < x1; cx = cx + 1 {
          used[cz * cols + cx] = true
        }
      }
      let id = polys.length()
      rects.push((x, z, x1, z1))
      let fx0 = Float::from_int(x) * cell_size
      let fz0 = Float::from_int(z) * cell_size
      let fx1 = Float::from_int(x1) * cell_size
      let fz1 = Float::from_int(z1) * cell_size
      polys.push({
        id,
        verts: [
          @moonmath.Vec3::new(fx0, 0.0, fz0),
          @moonmath.Vec3::new(fx1, 0.0, fz0),
          @moonmath.Vec3::new(fx1, 0.0, fz1),
          @moonmath.Vec3::new(fx0, 0.0, fz1),
        ],
        neighbors: [],
        area: 0,
        center: @moonmath.Vec3::new((fx0 + fx1) * 0.5, 0.0, (fz0 + fz1) * 0.5),
      })
    }
  }
  let n = rects.length()
  for i = 0; i < n; i = i + 1 {
    let (ax0, az0, ax1, az1) = rects[i]
    for j = i + 1; j < n; j = j + 1 {
      let (bx0, bz0, bx1, bz1) = rects[j]
      let touch_x = (ax1 == bx0 || bx1 == ax0) &&
        rect_overlap_1d(az0, az1, bz0, bz1)
      let touch_z = (az1 == bz0 || bz1 == az0) &&
        rect_overlap_1d(ax0, ax1, bx0, bx1)
      if touch_x || touch_z {
        polys[i].neighbors.push(j)
        polys[j].neighbors.push(i)
      }
    }
  }
  { polys, }
}

///|
/// Merges co-planar, equal-area compact heightfield spans into convex
/// rectangular polygons while preserving vertical layers (e.g. bridges).
pub fn build_poly_mesh(
  chf : CompactHeightfield,
  max_climb~ : Float = 0.5,
) -> @spec.NavMesh {
  let climb_steps = (max_climb / chf.cell_height).ceil().to_int()
  let used : Array[Array[Bool]] = Array::makei(chf.columns.length(), fn(idx) {
    Array::make(chf.columns[idx].length(), false)
  })
  let boxes : Array[(Int32, Int32, Int32, Int32, Int32)] = []
  let polys : Array[@spec.NavPoly] = []
  let find_span = fn(x : Int32, z : Int32, y : Int32, area : Int32) -> Int32 {
    if x < 0 || x >= chf.width || z < 0 || z >= chf.depth {
      return -1
    }
    let cidx = z * chf.width + x
    let col = chf.columns[cidx]
    for si = 0; si < col.length(); si = si + 1 {
      if !used[cidx][si] && col[si].y == y && col[si].area == area {
        return si
      }
    }
    -1
  }
  for z = 0; z < chf.depth; z = z + 1 {
    for x = 0; x < chf.width; x = x + 1 {
      let cidx = z * chf.width + x
      let col = chf.columns[cidx]
      for si = 0; si < col.length(); si = si + 1 {
        if used[cidx][si] || col[si].area == 0 {
          continue
        }
        let sy = col[si].y
        let sarea = col[si].area
        let mut x1 = x + 1
        while x1 < chf.width && find_span(x1, z, sy, sarea) >= 0 {
          x1 = x1 + 1
        }
        let mut z1 = z + 1
        while z1 < chf.depth {
          let mut ok = true
          for cx = x; cx < x1; cx = cx + 1 {
            if find_span(cx, z1, sy, sarea) < 0 {
              ok = false
              break
            }
          }
          if !ok {
            break
          }
          z1 = z1 + 1
        }
        for cz = z; cz < z1; cz = cz + 1 {
          for cx = x; cx < x1; cx = cx + 1 {
            let fsi = find_span(cx, cz, sy, sarea)
            if fsi >= 0 {
              used[cz * chf.width + cx][fsi] = true
            }
          }
        }
        let pid = polys.length()
        boxes.push((x, z, x1, z1, sy))
        let fx0 = chf.bmin.x + Float::from_int(x) * chf.cell_size
        let fz0 = chf.bmin.z + Float::from_int(z) * chf.cell_size
        let fx1 = chf.bmin.x + Float::from_int(x1) * chf.cell_size
        let fz1 = chf.bmin.z + Float::from_int(z1) * chf.cell_size
        let fy = chf.bmin.y + Float::from_int(sy) * chf.cell_height
        polys.push({
          id: pid,
          verts: [
            @moonmath.Vec3::new(fx0, fy, fz0),
            @moonmath.Vec3::new(fx1, fy, fz0),
            @moonmath.Vec3::new(fx1, fy, fz1),
            @moonmath.Vec3::new(fx0, fy, fz1),
          ],
          neighbors: [],
          area: sarea,
          center: @moonmath.Vec3::new((fx0 + fx1) * 0.5, fy, (fz0 + fz1) * 0.5),
        })
      }
    }
  }
  let n = boxes.length()
  for i = 0; i < n; i = i + 1 {
    let (ax0, az0, ax1, az1, ay) = boxes[i]
    for j = i + 1; j < n; j = j + 1 {
      let (bx0, bz0, bx1, bz1, by) = boxes[j]
      if (ay - by).abs() > climb_steps {
        continue
      }
      let touch_x = (ax1 == bx0 || bx1 == ax0) &&
        rect_overlap_1d(az0, az1, bz0, bz1)
      let touch_z = (az1 == bz0 || bz1 == az0) &&
        rect_overlap_1d(ax0, ax1, bx0, bx1)
      if touch_x || touch_z {
        polys[i].neighbors.push(j)
        polys[j].neighbors.push(i)
      }
    }
  }
  { polys, }
}

///|
/// Samples center and corner elevations from `chf` for each polygon in `mesh`.
pub fn build_detail_mesh(
  mesh : @spec.NavMesh,
  chf : CompactHeightfield,
) -> DetailMesh {
  let samples : Array[DetailSample] = []
  for p in mesh.polys {
    let cx = ((p.center.x - chf.bmin.x) / chf.cell_size).floor().to_int()
    let cz = ((p.center.z - chf.bmin.z) / chf.cell_size).floor().to_int()
    let mut y = p.center.y
    if cx >= 0 && cx < chf.width && cz >= 0 && cz < chf.depth {
      let col = chf.columns[cz * chf.width + cx]
      if !col.is_empty() {
        let mut best_dy : Float = 1.0e30
        for sp in col {
          let sy = chf.bmin.y + Float::from_int(sp.y) * chf.cell_height
          let dy = (sy - p.center.y).abs()
          if dy < best_dy {
            best_dy = dy
            y = sy
          }
        }
      }
    }
    samples.push({
      poly_id: p.id,
      pos: @moonmath.Vec3::new(p.center.x, y, p.center.z),
    })
  }
  { samples, }
}
