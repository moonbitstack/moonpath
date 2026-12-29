// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Large-scale RTS vector FlowField integration: 4-neighbor BFS, weighted
// 8-neighbor Eikonal fast marching, multi-source targets, crowd-density
// congestion feedback, and bilinear continuous direction sampling.

///|
/// Integration flow field mapping every walkable cell to a unit steering
/// direction toward one or more goals (`O(1)` lookup per agent).
pub struct FlowField {
  cols : Int32
  rows : Int32
  costs : Array[Double]
  dirs : Array[@moonmath.Vec2]
}

///|
fn compute_gradient_dirs(
  cols : Int32,
  rows : Int32,
  blocked : Array[Bool],
  costs : Array[Double],
) -> Array[@moonmath.Vec2] {
  let n = cols * rows
  let dirs = Array::make(n, @moonmath.Vec2::new(0.0, 0.0))
  for y in 0..<rows {
    for x in 0..<cols {
      let i = y * cols + x
      if blocked[i] || costs[i] <= 0.0 || costs[i] >= 1.0e20 {
        continue
      }
      let cl = if x > 0 && !blocked[i - 1] && costs[i - 1] < 1.0e20 {
        costs[i - 1]
      } else {
        costs[i] + 1.0
      }
      let cr = if x + 1 < cols && !blocked[i + 1] && costs[i + 1] < 1.0e20 {
        costs[i + 1]
      } else {
        costs[i] + 1.0
      }
      let cu = if y > 0 && !blocked[i - cols] && costs[i - cols] < 1.0e20 {
        costs[i - cols]
      } else {
        costs[i] + 1.0
      }
      let cd = if y + 1 < rows && !blocked[i + cols] && costs[i + cols] < 1.0e20 {
        costs[i + cols]
      } else {
        costs[i] + 1.0
      }
      let gx = cl - cr
      let gy = cu - cd
      let len = (gx * gx + gy * gy).sqrt()
      if len > 1.0e-8 {
        dirs[i] = @moonmath.Vec2::new(
          Float::from_double(gx / len),
          Float::from_double(gy / len),
        )
      }
    }
  }
  dirs
}

///|
/// Builds a 4-neighbor unit-cost `FlowField` pointing toward `goal`.
pub fn FlowField::build(
  cols : Int32,
  rows : Int32,
  blocked_cells : ArrayView[(Int32, Int32)],
  goal : (Int32, Int32),
) -> FlowField {
  let n = cols * rows
  let blocked = make_blocked_mask(cols, rows, blocked_cells)
  let costs = Array::make(n, 1.0e30)
  let g_i = goal.1 * cols + goal.0
  costs[g_i] = 0.0
  let queue : Array[Int32] = [g_i]
  let mut head = 0
  let steps = [(1, 0), (-1, 0), (0, 1), (0, -1)]
  while head < queue.length() {
    let u = queue[head]
    head = head + 1
    let ux = u % cols
    let uy = u / cols
    for s in steps {
      let nx = ux + s.0
      let ny = uy + s.1
      if nx >= 0 && nx < cols && ny >= 0 && ny < rows {
        let v = ny * cols + nx
        if !blocked[v] && costs[u] + 1.0 < costs[v] {
          costs[v] = costs[u] + 1.0
          queue.push(v)
        }
      }
    }
  }
  let dirs = Array::make(n, @moonmath.Vec2::new(0.0, 0.0))
  for y in 0..<rows {
    for x in 0..<cols {
      let i = y * cols + x
      if blocked[i] || i == g_i || costs[i] >= 1.0e20 {
        continue
      }
      let mut best_c = costs[i]
      let mut bx = 0.0
      let mut by = 0.0
      for s in steps {
        let nx = x + s.0
        let ny = y + s.1
        if nx >= 0 && nx < cols && ny >= 0 && ny < rows {
          let nc = costs[ny * cols + nx]
          if nc < best_c {
            best_c = nc
            bx = s.0.to_double()
            by = s.1.to_double()
          }
        }
      }
      dirs[i] = @moonmath.Vec2::new(
        Float::from_double(bx),
        Float::from_double(by),
      )
    }
  }
  { cols, rows, costs, dirs, }
}

///|
/// Solves weighted Eikonal / 8-neighbor fast-marching flow field from one or more
/// `goals` with optional per-cell terrain `weights` (default 1.0 everywhere).
pub fn FlowField::build_multi(
  cols : Int32,
  rows : Int32,
  blocked_cells : ArrayView[(Int32, Int32)],
  goals : ArrayView[(Int32, Int32)],
  weights~ : ArrayView[Double] = [],
) -> FlowField {
  let n = cols * rows
  let blocked = make_blocked_mask(cols, rows, blocked_cells)
  let costs = Array::make(n, 1.0e30)
  let done = Array::make(n, false)
  let pq = make_pq()
  for g in goals {
    if g.0 >= 0 && g.0 < cols && g.1 >= 0 && g.1 < rows {
      let gi = g.1 * cols + g.0
      if !blocked[gi] {
        costs[gi] = 0.0
        ignore(pq.insert((0.0, gi)))
      }
    }
  }
  let w_at = fn(idx : Int32) -> Double {
    if idx >= 0 && idx < weights.length() {
      let w = weights[idx]
      if w > 0.01 {
        w
      } else {
        0.01
      }
    } else {
      1.0
    }
  }
  while !pq.is_empty() {
    let (_, u) = pq.pop().unwrap()
    if done[u] {
      continue
    }
    done[u] = true
    let ux = u % cols
    let uy = u / cols
    for dy in -1..<=1 {
      for dx in -1..<=1 {
        if dx == 0 && dy == 0 {
          continue
        }
        let nx = ux + dx
        let ny = uy + dy
        if nx < 0 || nx >= cols || ny < 0 || ny >= rows {
          continue
        }
        let v = ny * cols + nx
        if blocked[v] || done[v] {
          continue
        }
        let base_step = if dx != 0 && dy != 0 {
          1.4142135623730951
        } else {
          1.0
        }
        let cand = costs[u] + base_step * w_at(v)
        if cand < costs[v] {
          costs[v] = cand
          ignore(pq.insert((cand, v)))
        }
      }
    }
  }
  let dirs = compute_gradient_dirs(cols, rows, blocked, costs)
  { cols, rows, costs, dirs, }
}

///|
/// Builds a single-goal weighted Eikonal continuous-gradient flow field.
pub fn FlowField::build_eikonal(
  cols : Int32,
  rows : Int32,
  blocked_cells : ArrayView[(Int32, Int32)],
  goal : (Int32, Int32),
  weights~ : ArrayView[Double] = [],
) -> FlowField {
  FlowField::build_multi(cols, rows, blocked_cells, [goal], weights~)
}

///|
/// Builds a flow field incorporating a live per-cell crowd density penalty
/// so trailing units automatically detour around congested bottlenecks.
pub fn FlowField::build_crowded(
  cols : Int32,
  rows : Int32,
  blocked_cells : ArrayView[(Int32, Int32)],
  goals : ArrayView[(Int32, Int32)],
  density : ArrayView[Double],
  density_weight~ : Double = 4.0,
) -> FlowField {
  let n = cols * rows
  let weights = Array::make(n, 1.0)
  for i = 0; i < n && i < density.length(); i = i + 1 {
    let d = density[i]
    if d > 0.0 {
      weights[i] = 1.0 + d * density_weight
    }
  }
  FlowField::build_multi(cols, rows, blocked_cells, goals, weights=weights[:])
}

///|
/// Samples the unit flow direction at integer cell `(x, y)`.
pub fn FlowField::direction(
  self : FlowField,
  x : Int32,
  y : Int32,
) -> @moonmath.Vec2 {
  if x >= 0 && x < self.cols && y >= 0 && y < self.rows {
    self.dirs[y * self.cols + x]
  } else {
    @moonmath.Vec2::new(0.0, 0.0)
  }
}

///|
/// Bilinearly samples and normalizes the continuous flow direction at `(pos.x, pos.y)`.
pub fn FlowField::sample_direction(
  self : FlowField,
  pos : @moonmath.Vec2,
) -> @moonmath.Vec2 {
  if self.cols <= 0 || self.rows <= 0 {
    return @moonmath.Vec2::new(0.0, 0.0)
  }
  let fx = if pos.x < 0.0F {
    0.0F
  } else if pos.x > Float::from_int(self.cols - 1) {
    Float::from_int(self.cols - 1)
  } else {
    pos.x
  }
  let fy = if pos.y < 0.0F {
    0.0F
  } else if pos.y > Float::from_int(self.rows - 1) {
    Float::from_int(self.rows - 1)
  } else {
    pos.y
  }
  let x0 = fx.floor().to_int()
  let y0 = fy.floor().to_int()
  let x1 = if x0 + 1 < self.cols { x0 + 1 } else { x0 }
  let y1 = if y0 + 1 < self.rows { y0 + 1 } else { y0 }
  let tx = fx - Float::from_int(x0)
  let ty = fy - Float::from_int(y0)
  let d00 = self.direction(x0, y0)
  let d10 = self.direction(x1, y0)
  let d01 = self.direction(x0, y1)
  let d11 = self.direction(x1, y1)
  let wx0 = d00.x * (1.0F - tx) + d10.x * tx
  let wx1 = d01.x * (1.0F - tx) + d11.x * tx
  let wy0 = d00.y * (1.0F - tx) + d10.y * tx
  let wy1 = d01.y * (1.0F - tx) + d11.y * tx
  let rx = wx0 * (1.0F - ty) + wx1 * ty
  let ry = wy0 * (1.0F - ty) + wy1 * ty
  let len = (rx * rx + ry * ry).sqrt()
  if len > 1.0e-6 {
    @moonmath.Vec2::new(rx / len, ry / len)
  } else {
    @moonmath.Vec2::new(0.0, 0.0)
  }
}

///|
/// Returns the geodesic distance cost to the nearest goal from cell `(x, y)`.
pub fn FlowField::cost(self : FlowField, x : Int32, y : Int32) -> Double {
  if x >= 0 && x < self.cols && y >= 0 && y < self.rows {
    self.costs[y * self.cols + x]
  } else {
    1.0e30
  }
}
