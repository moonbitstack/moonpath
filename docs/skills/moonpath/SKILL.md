---
name: moonpath
description: "NavMesh building, polygon A* with funnel smoothing, AreaCostFilter terrain pricing, and reciprocal ORCA crowd avoidance in MoonBit."
---

# moonpath

Use `moonpath` for grid NavMesh construction, corridor queries, path smoothing, and local crowd avoidance on `wasm`, `wasm-gc`, `js` and `native`.

Install with `moon add moonbitstack/moonpath`. The root package re-exports `build_grid`, `find_poly` and `find_path`; import subpackages when you need `AreaCostFilter`, a direct corridor, or the crowd loop.

## Build a NavMesh and query a path

```mbt
test "skill_route" {
  let blocked = [(2, 0), (2, 1), (2, 2), (2, 3)]
  let mesh = @moonpath.build_grid(5, 5, 1.0, blocked)
  assert_eq(mesh.polys.length(), 21)
  let path = @moonpath.find_path(
    mesh,
    @moonmath.Vec3::new(0.5, 0.0, 0.5),
    @moonmath.Vec3::new(4.5, 0.0, 0.5),
  )
  assert_eq(path.length(), 13)
  let start_poly = @moonpath.find_poly(mesh, @moonmath.Vec3::new(0.5, 0.0, 0.5)).unwrap()
  let corridor = @query.find_poly_path(mesh, start_poly, 3).unwrap()
  assert_eq(corridor.length(), 13)
}
```

## Price terrain with AreaCostFilter

```mbt
pub struct MudCost {}

pub fn MudCost::new() -> MudCost {
  MudCost::{}
}

pub impl @spec.AreaCostFilter for MudCost with fn cost(_self, area) {
  if area == 3 {
    4.0
  } else {
    1.0
  }
}

test "skill_area_cost" {
  let mesh = @moonpath.build_grid(5, 5, 1.0, [(2, 0), (2, 1), (2, 2), (2, 3)])
  let corridor = @query.find_poly_path(mesh, 0, 3, filter=MudCost::new()).unwrap()
  assert_eq(corridor.length(), 13)
}
```

## Step a crowd

```mbt
test "skill_crowd" {
  let a : @spec.CrowdAgent = {
    id: 0,
    pos: @moonmath.Vec2::new(0.0, 0.0),
    vel: @moonmath.Vec2::new(1.0, 0.0),
    pref_vel: @moonmath.Vec2::new(1.0, 0.0),
    radius: 0.5,
    max_speed: 2.0,
  }
  let b : @spec.CrowdAgent = {
    id: 1,
    pos: @moonmath.Vec2::new(1.0, 0.1),
    vel: @moonmath.Vec2::new(-1.0, 0.0),
    pref_vel: @moonmath.Vec2::new(-1.0, 0.0),
    radius: 0.5,
    max_speed: 2.0,
  }
  let crowd = @crowd.Crowd::new([a, b])
  crowd.step(0.1, @crowd.OrcaAvoidance::new(time_horizon=2.0))
  let dx = b.pos.x - a.pos.x
  let dz = b.pos.y - a.pos.y
  assert_true((dx * dx + dz * dz).sqrt() > 1.0)
}
```

## Rules to remember

- `find_poly` returns the polygon whose centre is nearest the point; it returns `None` only for an empty mesh. Check endpoints yourself when points may fall off the walkable area.
- `find_poly_path` takes polygon ids (`Int32`), not world points, and returns `None` for out-of-range ids or a disconnected corridor. `smooth_funnel` accepts an `ArrayView[Int32]` via `corridor[:]`.
- `AreaCostFilter.cost(area)` multiplies edges entering a polygon with that area id. Grid cells start with `area = 0`; set polygon areas after building if your terrain uses several costs.
- `Crowd::step` needs a model value (`@crowd.OrcaAvoidance::new()`); `CrowdAgent.pos` and `vel` are mutable fields, while `pref_vel` is fixed at construction.
- Custom filters and avoidance models are external impls of open traits: declare `pub struct MyFilter {}`, a constructor, and `pub impl @spec.AreaCostFilter for MyFilter with fn cost(...)`, then pass `filter=MyFilter::new()`.
- The five predicates in `moonpath/laws` mirror the formal proofs; use them for input checks (for example `law_grid_index_bounds(r, c, rows, cols)` requires non-negative indices inside the grid).
