///|
fn is_free_cell(
  cols : Int32,
  rows : Int32,
  blocked : Array[Bool],
  x : Int32,
  y : Int32,
) -> Bool {
  x >= 0 && x < cols && y >= 0 && y < rows && !blocked[y * cols + x]
}

///|
fn jps_jump(
  cols : Int32,
  rows : Int32,
  blocked : Array[Bool],
  x : Int32,
  y : Int32,
  dx : Int32,
  dy : Int32,
  gx : Int32,
  gy : Int32,
) -> (Int32, Int32)? {
  let mut cx = x + dx
  let mut cy = y + dy
  while is_free_cell(cols, rows, blocked, cx, cy) {
    if cx == gx && cy == gy {
      return Some((cx, cy))
    }
    if dx != 0 && dy != 0 {
      if (
          !is_free_cell(cols, rows, blocked, cx - dx, cy) &&
          is_free_cell(cols, rows, blocked, cx - dx, cy + dy)
        ) ||
        (
          !is_free_cell(cols, rows, blocked, cx, cy - dy) &&
          is_free_cell(cols, rows, blocked, cx + dx, cy - dy)
        ) {
        return Some((cx, cy))
      }
      if jps_jump(cols, rows, blocked, cx, cy, dx, 0, gx, gy) is Some(_) {
        return Some((cx, cy))
      }
      if jps_jump(cols, rows, blocked, cx, cy, 0, dy, gx, gy) is Some(_) {
        return Some((cx, cy))
      }
    } else if dx != 0 {
      if (
          !is_free_cell(cols, rows, blocked, cx, cy + 1) &&
          is_free_cell(cols, rows, blocked, cx + dx, cy + 1)
        ) ||
        (
          !is_free_cell(cols, rows, blocked, cx, cy - 1) &&
          is_free_cell(cols, rows, blocked, cx + dx, cy - 1)
        ) {
        return Some((cx, cy))
      }
    } else if (
        !is_free_cell(cols, rows, blocked, cx + 1, cy) &&
        is_free_cell(cols, rows, blocked, cx + 1, cy + dy)
      ) ||
      (
        !is_free_cell(cols, rows, blocked, cx - 1, cy) &&
        is_free_cell(cols, rows, blocked, cx - 1, cy + dy)
      ) {
      return Some((cx, cy))
    }
    cx = cx + dx
    cy = cy + dy
  }
  None
}

///|
/// Jump Point Search (Harabor & Grastien, AAAI 2011) over an 8-neighbor
/// uniform grid, returning `(jump_point_path, expanded_count)`.
pub fn jps_stats(
  cols : Int32,
  rows : Int32,
  blocked_cells : ArrayView[(Int32, Int32)],
  start : (Int32, Int32),
  goal : (Int32, Int32),
) -> (Array[(Int32, Int32)]?, Int32) {
  let n = cols * rows
  let blocked = make_blocked_mask(cols, rows, blocked_cells)
  if !is_free_cell(cols, rows, blocked, start.0, start.1) ||
    !is_free_cell(cols, rows, blocked, goal.0, goal.1) {
    return (None, 0)
  }
  let s_i = start.1 * cols + start.0
  let g_i = goal.1 * cols + goal.0
  let g_score = Array::make(n, 1.0e30)
  let parent = Array::make(n, -1)
  let closed = Array::make(n, false)
  g_score[s_i] = 0.0
  parent[s_i] = s_i
  let octile = fn(ax : Int32, ay : Int32) -> Double {
    let dx = (goal.0 - ax).abs().to_double()
    let dy = (goal.1 - ay).abs().to_double()
    let mn = if dx < dy { dx } else { dy }
    let mx = if dx > dy { dx } else { dy }
    mx + 0.41421356237309515 * mn
  }
  let step_octile = fn(
    ax : Int32,
    ay : Int32,
    bx : Int32,
    by : Int32,
  ) -> Double {
    let dx = (bx - ax).abs().to_double()
    let dy = (by - ay).abs().to_double()
    let mn = if dx < dy { dx } else { dy }
    let mx = if dx > dy { dx } else { dy }
    mx + 0.41421356237309515 * mn
  }
  let pq = make_pq()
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
        match jps_jump(cols, rows, blocked, ux, uy, dx, dy, goal.0, goal.1) {
          Some((jx, jy)) => {
            let v = jy * cols + jx
            if closed[v] {
              continue
            }
            let ng = g_score[u] + step_octile(ux, uy, jx, jy)
            if ng < g_score[v] {
              g_score[v] = ng
              parent[v] = u
              ignore(pq.insert((ng + octile(jx, jy), v)))
            }
          }
          None => ()
        }
      }
    }
  }
  (None, expanded)
}

///|
/// Finds an exact 8-neighbor shortest path using Jump Point Search (`JPS`).
pub fn jps(
  cols : Int32,
  rows : Int32,
  blocked_cells : ArrayView[(Int32, Int32)],
  start : (Int32, Int32),
  goal : (Int32, Int32),
) -> Array[(Int32, Int32)]? {
  jps_stats(cols, rows, blocked_cells, start, goal).0
}

///|
/// Hierarchical Path-Finding A* (`HPA*`) border-portal abstract graph.
pub struct HpaGraph {
  cols : Int32
  rows : Int32
  chunk_size : Int32
  chunks_x : Int32
  chunks_y : Int32
  blocked : Array[Bool]
  portals : Array[(Int32, Int32)]
  adj : Array[Array[(Int32, Double)]]
  dirty_chunks : Array[Bool]
}

///|
/// Builds an `HpaGraph` over a `cols x rows` obstacle grid partitioned into
/// `chunk_size x chunk_size` chunks with inter-chunk border portals.
pub fn HpaGraph::build(
  cols : Int32,
  rows : Int32,
  chunk_size : Int32,
  blocked_cells : ArrayView[(Int32, Int32)],
) -> HpaGraph {
  let cs = if chunk_size < 2 { 2 } else { chunk_size }
  let chunks_x = (cols + cs - 1) / cs
  let chunks_y = (rows + cs - 1) / cs
  let blocked = make_blocked_mask(cols, rows, blocked_cells)
  let portals : Array[(Int32, Int32)] = []
  let portal_map : Map[(Int32, Int32), Int32] = Map([])
  let add_portal = fn(x : Int32, y : Int32) -> Int32 {
    match portal_map.get((x, y)) {
      Some(id) => id
      None => {
        let id = portals.length()
        portals.push((x, y))
        portal_map[(x, y)] = id
        id
      }
    }
  }
  let edges : Array[(Int32, Int32, Double)] = []
  // Vertical chunk boundaries.
  for cx = 1; cx < chunks_x; cx = cx + 1 {
    let bx = cx * cs
    for cy = 0; cy < chunks_y; cy = cy + 1 {
      let y0 = cy * cs
      let y1 = if y0 + cs < rows { y0 + cs } else { rows }
      let mut y = y0
      while y < y1 {
        if is_free_cell(cols, rows, blocked, bx - 1, y) &&
          is_free_cell(cols, rows, blocked, bx, y) {
          let s = y
          while y < y1 &&
                is_free_cell(cols, rows, blocked, bx - 1, y) &&
                is_free_cell(cols, rows, blocked, bx, y) {
            y = y + 1
          }
          let mid = (s + y - 1) / 2
          let p0 = add_portal(bx - 1, mid)
          let p1 = add_portal(bx, mid)
          edges.push((p0, p1, 1.0))
          edges.push((p1, p0, 1.0))
        } else {
          y = y + 1
        }
      }
    }
  }
  // Horizontal chunk boundaries.
  for cy = 1; cy < chunks_y; cy = cy + 1 {
    let by = cy * cs
    for cx = 0; cx < chunks_x; cx = cx + 1 {
      let x0 = cx * cs
      let x1 = if x0 + cs < cols { x0 + cs } else { cols }
      let mut x = x0
      while x < x1 {
        if is_free_cell(cols, rows, blocked, x, by - 1) &&
          is_free_cell(cols, rows, blocked, x, by) {
          let s = x
          while x < x1 &&
                is_free_cell(cols, rows, blocked, x, by - 1) &&
                is_free_cell(cols, rows, blocked, x, by) {
            x = x + 1
          }
          let mid = (s + x - 1) / 2
          let p0 = add_portal(mid, by - 1)
          let p1 = add_portal(mid, by)
          edges.push((p0, p1, 1.0))
          edges.push((p1, p0, 1.0))
        } else {
          x = x + 1
        }
      }
    }
  }
  let np = portals.length()
  let adj : Array[Array[(Int32, Double)]] = Array::makei(np, fn(_) { [] })
  for e in edges {
    adj[e.0].push((e.1, e.2))
  }
  // Intra-chunk portal-to-portal Euclidean edges (validated via chunk LOS).
  for i = 0; i < np; i = i + 1 {
    let (ax, ay) = portals[i]
    let acx = ax / cs
    let acy = ay / cs
    for j = i + 1; j < np; j = j + 1 {
      let (bx, by) = portals[j]
      if bx / cs == acx && by / cs == acy {
        if grid_los(cols, rows, blocked, ax, ay, bx, by) {
          let d = grid_dist(ax, ay, bx, by)
          adj[i].push((j, d))
          adj[j].push((i, d))
        }
      }
    }
  }
  {
    cols,
    rows,
    chunk_size: cs,
    chunks_x,
    chunks_y,
    blocked,
    portals,
    adj,
    dirty_chunks: Array::make(chunks_x * chunks_y, false),
  }
}

///|
/// Marks a chunk dirty after dynamic obstacle edits inside chunk `(cx, cy)`.
pub fn HpaGraph::invalidate_chunk(
  self : HpaGraph,
  cx : Int32,
  cy : Int32,
) -> Unit {
  if cx >= 0 && cx < self.chunks_x && cy >= 0 && cy < self.chunks_y {
    self.dirty_chunks[cy * self.chunks_x + cx] = true
  }
}

///|
/// Returns the number of abstract border portal nodes in the graph.
pub fn HpaGraph::portal_count(self : HpaGraph) -> Int32 {
  self.portals.length()
}

///|
/// Searches across the abstract portal graph from `start` to `goal`.
pub fn HpaGraph::search(
  self : HpaGraph,
  start : (Int32, Int32),
  goal : (Int32, Int32),
) -> Array[(Int32, Int32)]? {
  if !is_free_cell(self.cols, self.rows, self.blocked, start.0, start.1) ||
    !is_free_cell(self.cols, self.rows, self.blocked, goal.0, goal.1) {
    return None
  }
  let cs = self.chunk_size
  if start.0 / cs == goal.0 / cs && start.1 / cs == goal.1 / cs {
    return if grid_los(
        self.cols,
        self.rows,
        self.blocked,
        start.0,
        start.1,
        goal.0,
        goal.1,
      ) {
      Some([start, goal])
    } else {
      astar_grid8(self.cols, self.rows, [], start, goal).0
    }
  }
  let np = self.portals.length()
  let s_id = np
  let g_id = np + 1
  let total = np + 2
  let g_score = Array::make(total, 1.0e30)
  let parent = Array::make(total, -1)
  let closed = Array::make(total, false)
  g_score[s_id] = 0.0
  parent[s_id] = s_id
  let pq = make_pq()
  let scx = start.0 / cs
  let scy = start.1 / cs
  let gcx = goal.0 / cs
  let gcy = goal.1 / cs
  for i = 0; i < np; i = i + 1 {
    let p = self.portals[i]
    if p.0 / cs == scx && p.1 / cs == scy {
      let d = grid_dist(start.0, start.1, p.0, p.1)
      g_score[i] = d
      parent[i] = s_id
      ignore(pq.insert((d + grid_dist(p.0, p.1, goal.0, goal.1), i)))
    }
  }
  while !pq.is_empty() {
    let (_, u) = pq.pop().unwrap()
    if closed[u] {
      continue
    }
    if u == g_id {
      let out : Array[(Int32, Int32)] = []
      let mut cur = parent[g_id]
      while cur != s_id && cur >= 0 {
        out.push(self.portals[cur])
        cur = parent[cur]
      }
      out.push(start)
      out.rev_in_place()
      out.push(goal)
      return Some(out)
    }
    closed[u] = true
    let pu = self.portals[u]
    if pu.0 / cs == gcx && pu.1 / cs == gcy {
      let ng = g_score[u] + grid_dist(pu.0, pu.1, goal.0, goal.1)
      if ng < g_score[g_id] {
        g_score[g_id] = ng
        parent[g_id] = u
        ignore(pq.insert((ng, g_id)))
      }
    }
    for edge in self.adj[u] {
      let v = edge.0
      if closed[v] {
        continue
      }
      let ng = g_score[u] + edge.1
      if ng < g_score[v] {
        g_score[v] = ng
        parent[v] = u
        let pv = self.portals[v]
        ignore(pq.insert((ng + grid_dist(pv.0, pv.1, goal.0, goal.1), v)))
      }
    }
  }
  None
}
