# moonpath

3D voxel NavMesh builder, A* and funnel path query with `AreaCostFilter`, and ORCA reciprocal crowd avoidance in MoonBit.

## Quick Start

```moonbit
test "readme_quick_start" {
  let mesh = @moonpath.build_grid(4, 4, 1.0, [(1, 0), (1, 1)])
  let path = @moonpath.find_path(
    mesh,
    @moonmath.Vec3::new(0.5, 0.0, 0.5),
    @moonmath.Vec3::new(3.5, 0.0, 0.5),
  )
  assert_true(path.length() >= 4)
}
```

## Conformance

- Grid/NavMesh A*, Theta*, JPS, and ORCA collision-avoidance invariants proved in `src/laws` (`moon prove src/laws`) and checked via `scripts/verify_path_ref.py`.
