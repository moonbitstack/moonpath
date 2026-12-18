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
/// Unit-cost filter: every area id costs 1.0.
pub struct DefaultAreaCost {}

///|
/// Creates a unit-cost filter.
pub fn DefaultAreaCost::new() -> DefaultAreaCost {
  DefaultAreaCost::{ }
}

///|
pub impl AreaCostFilter for DefaultAreaCost with fn cost(_self, _area) {
  1.0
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
