///|
/// Errors raised when navigation inputs or resource budgets are invalid.
#derive(Eq, Debug)
pub suberror PathError {
  Refused(String)
  Exceeded(String)
}

///|
/// Constructs a `PathError::Refused` error.
pub fn PathError::refused(msg : String) -> PathError {
  PathError::Refused(msg)
}

///|
/// Constructs a `PathError::Exceeded` error.
pub fn PathError::exceeded(msg : String) -> PathError {
  PathError::Exceeded(msg)
}

///|
/// A walkable polygon of a navigation mesh: vertices in order, linked neighbours, area id and centre.
#derive(Eq, Debug)
pub(all) struct NavPoly {
  id : Int32
  verts : Array[@moonmath.Vec3]
  neighbors : Array[Int32]
  area : Int32
  center : @moonmath.Vec3
}

///|
/// Shared portal edge between two consecutive corridor polygons ordered left-to-right.
#derive(Eq, Debug)
pub(all) struct PortalEdge {
  neighbor : Int32
  left : @moonmath.Vec3
  right : @moonmath.Vec3
}

///|
/// A navigation mesh made of convex polygons linked by shared edges.
#derive(Eq, Debug)
pub(all) struct NavMesh {
  polys : Array[NavPoly]
}

///|
/// Prices entering a polygon by its area id; distances are multiplied by `cost(area)`.
pub(open) trait AreaCostFilter {
  /// Multiplier applied to the distance of an edge that enters `area`.
  fn cost(Self, Int32) -> Double
}

///|
/// Filters polygon traversability by area id and capability bit flags.
pub(open) trait AreaMaskFilter {
  /// Returns `true` when an agent may traverse a polygon with `(area, flags)`.
  fn pass_filter(Self, Int32, UInt32) -> Bool
}

///|
/// Unit-cost filter with optional include/exclude capability bit masks.
pub struct DefaultAreaCost {
  include_flags : UInt32
  exclude_flags : UInt32
}

///|
/// Creates a unit-cost filter that allows all polygons.
pub fn DefaultAreaCost::new() -> DefaultAreaCost {
  DefaultAreaCost::{ include_flags: 0xFFFFFFFFU, exclude_flags: 0U, }
}

///|
/// Creates a unit-cost filter admitting polygons whose flags intersect
/// `include_flags` and do not intersect `exclude_flags`.
pub fn DefaultAreaCost::with_flags(
  include_flags : UInt32,
  exclude_flags : UInt32,
) -> DefaultAreaCost {
  DefaultAreaCost::{ include_flags, exclude_flags, }
}

///|
pub impl AreaCostFilter for DefaultAreaCost with fn cost(_self, _area) {
  1.0
}

///|
pub impl AreaMaskFilter for DefaultAreaCost with fn pass_filter(
  self,
  _area,
  flags,
) {
  if (flags & self.exclude_flags) != 0U {
    return false
  }
  if flags == 0U && self.include_flags == 0xFFFFFFFFU {
    return true
  }
  (flags & self.include_flags) != 0U
}

///|
/// One agent in a crowd simulation: identity, pose, preferred velocity, radius and speed cap.
#derive(Eq, Debug)
pub(all) struct CrowdAgent {
  id : Int32
  mut pos : @moonmath.Vec2
  mut vel : @moonmath.Vec2
  pref_vel : @moonmath.Vec2
  radius : Float
  max_speed : Float
}

///|
/// Computes a safe velocity for one agent from its neighbours and the time step.
pub(open) trait AvoidanceModel {
  /// Returns the velocity `agent` should take given all `others` and `dt`.
  fn compute_velocity(Self, CrowdAgent, ArrayView[CrowdAgent], Float) -> @moonmath.Vec2
}
