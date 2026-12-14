---
name: moonpath
description: NavMesh building, A* and funnel path query, AreaCostFilter, and ORCA crowd avoidance in MoonBit.
---

# moonpath

Use `@moonpath` for NavMesh generation, A* polygon pathfinding, and ORCA crowd avoidance.

```moonbit
test "skill_navmesh" {
  let mesh = @moonpath.build_grid(3, 3, 1.0, [(1, 1)])
  assert_eq(mesh.polys.length(), 8)
}
```
