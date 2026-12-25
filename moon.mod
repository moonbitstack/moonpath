name = "moonbitstack/moonpath"

version = "0.1.5"

readme = "README.md"

repository = "https://github.com/moonbitstack/moonpath"

license = "Apache-2.0"

keywords = [
  "navmesh",
  "navmesh-generation",
  "recast",
  "detour",
  "pathfinding",
  "astar",
  "theta-star",
  "flow-field",
  "funnel",
  "funnel-algorithm",
  "area-cost-filter",
  "orca",
  "rvo",
  "crowd",
  "crowd-simulation",
  "octree",
  "collision-avoidance",
  "game-ai",
  "robotics",
]

description = "3D voxel NavMesh builder, tiled dynamic obstacles, BVH/sliced A*, raycast, Theta*, FlowField, funnel path query, ORCA crowd avoidance, and 3D octree navigation."

source = "src"

import {
  "moonbitstack/moongraph@0.4.1",
  "moonbitstack/moonmath@0.5.0",
  "moonbitstack/moonstl@0.7.1",
}
