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
fn grid_dist(ax : Int32, ay : Int32, bx : Int32, by : Int32) -> Double {
  let dx = (bx - ax).to_double()
  let dy = (by - ay).to_double()
  (dx * dx + dy * dy).sqrt()
}

///|
fn make_blocked_mask(
  cols : Int32,
  rows : Int32,
  blocked_cells : ArrayView[(Int32, Int32)],
) -> Array[Bool] {
  let mask = Array::make(cols * rows, false)
  for b in blocked_cells {
    if b.0 >= 0 && b.0 < cols && b.1 >= 0 && b.1 < rows {
      mask[b.1 * cols + b.0] = true
    }
  }
  mask
}

///|
fn make_pq() -> @heap.IndexHeap[(Double, Int32)] {
  @heap.IndexHeap::new_by(cmp=fn(a, b) {
    if a.0 < b.0 {
      -1
    } else if a.0 > b.0 {
      1
    } else {
      a.1 - b.1
    }
  })
}

///|
fn rebuild_grid_path(
  cols : Int32,
  parent : Array[Int32],
  g_i : Int32,
  start : (Int32, Int32),
) -> Array[(Int32, Int32)] {
  let path : Array[(Int32, Int32)] = []
  let mut cur = g_i
  while cur != parent[cur] {
    path.push((cur % cols, cur / cols))
    cur = parent[cur]
  }
  path.push(start)
  path.rev_in_place()
  path
}

///|
/// Computes total Euclidean length of a grid polyline path.
pub fn grid_path_length(path : ArrayView[(Int32, Int32)]) -> Double {
  let mut total = 0.0
  for i = 0; i + 1 < path.length(); i = i + 1 {
    total = total +
      grid_dist(path[i].0, path[i].1, path[i + 1].0, path[i + 1].1)
  }
  total
}

///|
/// Heap-accelerated any-angle `Theta*` returning `(path, los_checks)`.
pub fn theta_star_stats(
  cols : Int32,
  rows : Int32,
  blocked_cells : ArrayView[(Int32, Int32)],
  start : (Int32, Int32),
  goal : (Int32, Int32),
) -> (Array[(Int32, Int32)]?, Int32) {
  let n = cols * rows
  let blocked = make_blocked_mask(cols, rows, blocked_cells)
  let s_i = start.1 * cols + start.0
  let g_i = goal.1 * cols + goal.0
  if blocked[s_i] || blocked[g_i] {
    return (None, 0)
  }
  let g_score = Array::make(n, 1.0e30)
  let parent = Array::make(n, -1)
  let closed = Array::make(n, false)
  g_score[s_i] = 0.0
  parent[s_i] = s_i
  let pq = make_pq()
  ignore(pq.insert((grid_dist(start.0, start.1, goal.0, goal.1), s_i)))
  let mut los_calls = 0
  while !pq.is_empty() {
    let (_, u) = pq.pop().unwrap()
    if closed[u] {
      continue
    }
    if u == g_i {
      return (Some(rebuild_grid_path(cols, parent, g_i, start)), los_calls)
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
        let v = ny * cols + nx
        if blocked[v] || closed[v] {
          continue
        }
        los_calls = los_calls + 1
        let (cand_p, cand_g) = if grid_los(cols, rows, blocked, px, py, nx, ny) {
          (pu, g_score[pu] + grid_dist(px, py, nx, ny))
        } else {
          (u, g_score[u] + grid_dist(ux, uy, nx, ny))
        }
        if cand_g < g_score[v] {
          g_score[v] = cand_g
          parent[v] = cand_p
          ignore(pq.insert((cand_g + grid_dist(nx, ny, goal.0, goal.1), v)))
        }
      }
    }
  }
  (None, los_calls)
}

///|
/// Finds an any-angle shortest grid path using heap-accelerated `Theta*`.
pub fn theta_star(
  cols : Int32,
  rows : Int32,
  blocked_cells : ArrayView[(Int32, Int32)],
  start : (Int32, Int32),
  goal : (Int32, Int32),
) -> Array[(Int32, Int32)]? {
  theta_star_stats(cols, rows, blocked_cells, start, goal).0
}

///|
/// `Lazy Theta*` (Nash et al., AAAI 2010): defers line-of-sight checks until
/// node expansion, returning `(path, los_checks)`.
pub fn lazy_theta_star_stats(
  cols : Int32,
  rows : Int32,
  blocked_cells : ArrayView[(Int32, Int32)],
  start : (Int32, Int32),
  goal : (Int32, Int32),
) -> (Array[(Int32, Int32)]?, Int32) {
  let n = cols * rows
  let blocked = make_blocked_mask(cols, rows, blocked_cells)
  let s_i = start.1 * cols + start.0
  let g_i = goal.1 * cols + goal.0
  if blocked[s_i] || blocked[g_i] {
    return (None, 0)
  }
  let g_score = Array::make(n, 1.0e30)
  let parent = Array::make(n, -1)
  let closed = Array::make(n, false)
  g_score[s_i] = 0.0
  parent[s_i] = s_i
  let pq = make_pq()
  ignore(pq.insert((grid_dist(start.0, start.1, goal.0, goal.1), s_i)))
  let mut los_calls = 0
  while !pq.is_empty() {
    let (_, u) = pq.pop().unwrap()
    if closed[u] {
      continue
    }
    let ux = u % cols
    let uy = u / cols
    let pu = parent[u]
    if pu != u {
      los_calls = los_calls + 1
      if !grid_los(cols, rows, blocked, pu % cols, pu / cols, ux, uy) {
        let mut best_p = u
        let mut best_g = 1.0e30
        for dy in -1..<=1 {
          for dx in -1..<=1 {
            if dx == 0 && dy == 0 {
              continue
            }
            let nx = ux + dx
            let ny = uy + dy
            if nx >= 0 && nx < cols && ny >= 0 && ny < rows {
              let v = ny * cols + nx
              if closed[v] {
                let g = g_score[v] + grid_dist(nx, ny, ux, uy)
                if g < best_g {
                  best_g = g
                  best_p = v
                }
              }
            }
          }
        }
        parent[u] = best_p
        g_score[u] = best_g
      }
    }
    if u == g_i {
      return (Some(rebuild_grid_path(cols, parent, g_i, start)), los_calls)
    }
    closed[u] = true
    let par = parent[u]
    let px = par % cols
    let py = par / cols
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
        if blocked[v] || closed[v] {
          continue
        }
        let cand_g = g_score[par] + grid_dist(px, py, nx, ny)
        if cand_g < g_score[v] {
          g_score[v] = cand_g
          parent[v] = par
          ignore(pq.insert((cand_g + grid_dist(nx, ny, goal.0, goal.1), v)))
        }
      }
    }
  }
  (None, los_calls)
}

///|
/// Finds an any-angle path using `Lazy Theta*`.
pub fn lazy_theta_star(
  cols : Int32,
  rows : Int32,
  blocked_cells : ArrayView[(Int32, Int32)],
  start : (Int32, Int32),
  goal : (Int32, Int32),
) -> Array[(Int32, Int32)]? {
  lazy_theta_star_stats(cols, rows, blocked_cells, start, goal).0
}

///|
/// Standard 8-neighbor grid A* with octile heuristic returning `(path, expanded)`.
pub fn astar_grid8(
  cols : Int32,
  rows : Int32,
  blocked_cells : ArrayView[(Int32, Int32)],
  start : (Int32, Int32),
  goal : (Int32, Int32),
) -> (Array[(Int32, Int32)]?, Int32) {
  let n = cols * rows
  let blocked = make_blocked_mask(cols, rows, blocked_cells)
  let s_i = start.1 * cols + start.0
  let g_i = goal.1 * cols + goal.0
  if blocked[s_i] || blocked[g_i] {
    return (None, 0)
  }
  let g_score = Array::make(n, 1.0e30)
  let parent = Array::make(n, -1)
  let closed = Array::make(n, false)
  g_score[s_i] = 0.0
  parent[s_i] = s_i
  let pq = make_pq()
  let octile = fn(x : Int32, y : Int32) -> Double {
    let dx = (goal.0 - x).abs().to_double()
    let dy = (goal.1 - y).abs().to_double()
    let mn = if dx < dy { dx } else { dy }
    let mx = if dx > dy { dx } else { dy }
    mx + 0.41421356237309515 * mn
  }
  ignore(pq.insert((octile(start.0, start.1), s_i)))
  let mut expanded = 0
  while !pq.is_empty() {
    let (_, u) = pq.pop().unwrap()
    if closed[u] {
      continue
    }
    expanded = expanded + 1
    if u == g_i {
      return (Some(rebuild_grid_path(cols, parent, g_i, start)), expanded)
    }
    closed[u] = true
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
        if blocked[v] || closed[v] {
          continue
        }
        let step = if dx != 0 && dy != 0 { 1.4142135623730951 } else { 1.0 }
        let ng = g_score[u] + step
        if ng < g_score[v] {
          g_score[v] = ng
          parent[v] = u
          ignore(pq.insert((ng + octile(nx, ny), v)))
        }
      }
    }
  }
  (None, expanded)
}
