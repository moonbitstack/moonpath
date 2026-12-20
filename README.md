# moonpath

<img src="docs/assets/logo.svg" width="76" height="76" align="right" alt="moonpath logo">

**Navigation for MoonBit: voxel NavMesh building, funnel path queries with `AreaCostFilter`, and reciprocal ORCA crowd avoidance.**

[Homepage](https://moonbitstack.github.io/moonpath/) &nbsp;|&nbsp; [Guide](https://moonbitstack.github.io/moonpath/guide.html) &nbsp;|&nbsp; [API reference](https://moonbitstack.github.io/moonpath/api.html) &nbsp;|&nbsp; [Playground](https://moonbitstack.github.io/moonpath/playground.html) &nbsp;|&nbsp; [mooncakes](https://mooncakes.io/docs/moonbitstack/moonpath)

moonpath turns marked ground into a walkable polygon mesh, answers start-to-goal queries with polygon A* and funnel smoothing, and advances a group of agents with one shared local avoidance model. It is a pure MoonBit library that builds for `wasm`, `wasm-gc`, `js` and `native`.

| | |
|:--|:--|
| **Build** | `build_grid(cols, rows, cell_size, blocked)` creates one convex polygon per walkable cell with linked neighbours, centres and area ids. |
| **Query** | `find_poly(mesh, pt)` and `find_path(mesh, start, goal)` combine polygon lookup, A* over the polygon graph and funnel smoothing. |
| **Crowd** | `Crowd::new(agents)` and `Crowd::step(dt, model)` advance every agent; `OrcaAvoidance` is the built-in `AvoidanceModel`. |
| **Extend** | Implement the open `AreaCostFilter` trait to price terrain, or the open `AvoidanceModel` trait to replace avoidance with your own rule. |
| **Prove** | `moonpath/laws` states five boundary predicates suitable for `moon prove`. |

## Install

```bash
moon add moonbitstack/moonpath
```

## Quick Start

```mbt
test "readme_quick_start" {
  let blocked = [(2, 0), (2, 1), (2, 2), (2, 3)]
  let mesh = @moonpath.build_grid(5, 5, 1.0, blocked)
  let path = @moonpath.find_path(
    mesh,
    @moonmath.Vec3::new(0.5, 0.0, 0.5),
    @moonmath.Vec3::new(4.5, 0.0, 0.5),
  )
  assert_eq(mesh.polys.length(), 21)
  assert_eq(path.length(), 13)
}
```

## Packages

| Package | What it owns | Main entries |
|:--|:--|:--|
| `moonpath` | Root facade for the common trip from ground to path | `build_grid`, `find_poly`, `find_path` |
| `moonpath/spec` | Data contracts and the two open traits | `NavMesh`, `NavPoly`, `CrowdAgent`, `AreaCostFilter`, `AvoidanceModel` |
| `moonpath/build` | Grid NavMesh construction | `VoxelConfig`, `build_grid_navmesh` |
| `moonpath/query` | Point location, corridor search and funnel smoothing | `find_poly`, `find_poly_path`, `smooth_funnel` |
| `moonpath/crowd` | Local avoidance and the shared crowd step | `OrcaAvoidance`, `Crowd` |
| `moonpath/laws` | Boundary predicates for formal proof | `law_voxel_cell_nonneg`, `law_poly_min_verts`, `law_path_len_bound`, `law_agent_radius_pos`, `law_grid_index_bounds` |

## Public API at a glance

| Function or method | Result |
|:--|:--|
| `@moonpath.build_grid(cols, rows, cell_size, blocked)` | Builds a `NavMesh` whose polygons carry four vertices, linked neighbours and centre coordinates. |
| `@moonpath.find_poly(mesh, pt)` | Returns the id of the polygon whose centre is nearest `pt`, or `None` for an empty mesh. |
| `@moonpath.find_path(mesh, start, goal)` | Returns path points from `start` through interior polygon centres to `goal`, or an empty array when no route exists. |
| `@query.find_poly_path(mesh, start_poly, goal_poly, filter~)` | Runs A* over the polygon graph and returns the polygon corridor; costs are multiplied by `filter.cost(area)`. |
| `@query.smooth_funnel(mesh, poly_path, start, goal)` | Unfolds a polygon corridor into path points with exact start and goal. |
| `@crowd.OrcaAvoidance::new(time_horizon~)` | Creates the built-in avoidance model (default horizon 2.0 seconds). |
| `@crowd.Crowd::new(agents)` / `@crowd.Crowd::step(dt, model)` | Wraps agents and advances them together by `dt` with the supplied model. |

## Custom area cost

Any struct can price terrain by implementing `AreaCostFilter`. The returned multiplier is applied to the distance of an edge entering a polygon with that area id.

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

test "readme_area_cost" {
  let mesh = @moonpath.build_grid(5, 5, 1.0, [(2, 0), (2, 1), (2, 2), (2, 3)])
  let corridor = @query.find_poly_path(mesh, 0, 3, filter=MudCost::new()).unwrap()
  assert_eq(corridor.length(), 13)
}
```

## Crowd step

```mbt
test "readme_crowd_step" {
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
  crowd.step(0.1, @crowd.OrcaAvoidance::new())
  let dx = b.pos.x - a.pos.x
  let dz = b.pos.y - a.pos.y
  assert_true((dx * dx + dz * dz).sqrt() > 1.0)
}
```

## Examples in the repository

- `src/examples/01-nav-crowd` — builds a walled field, prints the polygon count and the path length.
- `src/examples/browser` — exports the compiled engine (`moonpath_route` and `moonpath_crowd_step`) used by the interactive plates on the documentation site; `moonpath_crowd_step` also takes static obstacle records so the avoidance model steers around stones.

## Conformance

CI verifies all targets on `ubuntu-26.04`, `macos-26`, and `windows-2025`, and runs a parallel `conformance` job covering `moon prove src/laws` formal invariants, `scripts/verify_path_ref.py`, `moon test` conformance suite.

## License

Apache-2.0. See [LICENSE](LICENSE).
