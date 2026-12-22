// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Any-angle line-of-sight Theta* pathfinding and large-scale RTS vector
// FlowField integration over 2D obstacle grids.

///|
fn grid_los(
  cols : Int32,
  rows : Int32,
  blocked : Array[Bool],
  x0 : Int32,
  y0 : Int32,
  x1 : Int32,
  y1 : Int32,
) -> Bool {
  let dx = (x1 - x0).abs()
  let dy = (y1 - y0).abs()
  let sx = if x0 < x1 { 1 } else { -1 }
  let sy = if y0 < y1 { 1 } else { -1 }
  let mut err = dx - dy
  let mut x = x0
  let mut y = y0
  for _step in 0..<(cols + rows + 4) {
    if x < 0 || x >= cols || y < 0 || y >= rows || blocked[y * cols + x] {
      return false
    }
    if x == x1 && y == y1 {
      return true
    }
    let e2 = 2 * err
    if e2 > -dy {
      err = err - dy
      x = x + sx
    }
    if e2 < dx {
      err = err + dx
      y = y + sy
    }
  }
  false
}

///|
/// Finds an any-angle shortest grid path using `Theta*` line-of-sight parent
/// relaxation (strictly shorter than 8-neighbor grid A* on open fields).
pub fn theta_star(
  cols : Int32,
  rows : Int32,
  blocked_cells : ArrayView[(Int32, Int32)],
  start : (Int32, Int32),
  goal : (Int32, Int32),
) -> Array[(Int32, Int32)]? {
  let n = cols * rows
  let blocked = Array::make(n, false)
  for b in blocked_cells {
    if b.0 >= 0 && b.0 < cols && b.1 >= 0 && b.1 < rows {
      blocked[b.1 * cols + b.0] = true
    }
  }
  let idx = fn(x : Int32, y : Int32) { y * cols + x }
  let s_i = idx(start.0, start.1)
  let g_i = idx(goal.0, goal.1)
  if blocked[s_i] || blocked[g_i] {
    return None
  }
  let g_score = Array::make(n, 1.0e30)
  let parent = Array::make(n, -1)
  let closed = Array::make(n, false)
  g_score[s_i] = 0.0
  parent[s_i] = s_i
  let open : Array[Int32] = [s_i]
  let dist = fn(ax : Int32, ay : Int32, bx : Int32, by : Int32) -> Double {
    let dx = (bx - ax).to_double()
    let dy = (by - ay).to_double()
    (dx * dx + dy * dy).sqrt()
  }
  while !open.is_empty() {
    let mut bi = 0
    let mut best_f = 1.0e30
    for i in 0..<open.length() {
      let u = open[i]
      let ux = u % cols
      let uy = u / cols
      let f = g_score[u] + dist(ux, uy, goal.0, goal.1)
      if f < best_f {
        best_f = f
        bi = i
      }
    }
    let u = open.remove(bi)
    if u == g_i {
      let path : Array[(Int32, Int32)] = []
      let mut cur = g_i
      while cur != parent[cur] {
        path.push((cur % cols, cur / cols))
        cur = parent[cur]
      }
      path.push(start)
      path.rev_in_place()
      return Some(path)
    }
    closed[u] = true
    let ux = u % cols
    let uy = u / cols
    let pu = parent[u]
    let px = pu % cols
    let py = pu / cols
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
        let v = idx(nx, ny)
        if blocked[v] || closed[v] {
          continue
        }
        let (cand_p, cand_g) = if grid_los(cols, rows, blocked, px, py, nx, ny) {
          (pu, g_score[pu] + dist(px, py, nx, ny))
        } else {
          (u, g_score[u] + dist(ux, uy, nx, ny))
        }
        if cand_g < g_score[v] {
          g_score[v] = cand_g
          parent[v] = cand_p
          if !open.contains(v) {
            open.push(v)
          }
        }
      }
    }
  }
  None
}

///|
/// Dijkstra integration flow field mapping every walkable cell to a unit
/// steering direction toward a common goal cell (`O(1)` lookup per agent).
pub struct FlowField {
  cols : Int32
  rows : Int32
  costs : Array[Double]
  dirs : Array[@moonmath.Vec2]
}

///|
/// Builds a `FlowField` pointing toward `goal` avoiding `blocked_cells`.
pub fn FlowField::build(
  cols : Int32,
  rows : Int32,
  blocked_cells : ArrayView[(Int32, Int32)],
  goal : (Int32, Int32),
) -> FlowField {
  let n = cols * rows
  let blocked = Array::make(n, false)
  for b in blocked_cells {
    if b.0 >= 0 && b.0 < cols && b.1 >= 0 && b.1 < rows {
      blocked[b.1 * cols + b.0] = true
    }
  }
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
/// Returns the geodesic distance cost to the goal from cell `(x, y)`.
pub fn FlowField::cost(self : FlowField, x : Int32, y : Int32) -> Double {
  if x >= 0 && x < self.cols && y >= 0 && y < self.rows {
    self.costs[y * self.cols + x]
  } else {
    1.0e30
  }
}
