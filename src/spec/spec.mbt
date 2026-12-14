///|
#derive(Eq, Debug)
pub(all) struct NavPoly {
  id : Int32
  verts : Array[@moonmath.Vec3]
  neighbors : Array[Int32]
  area : Int32
  center : @moonmath.Vec3
}

///|
#derive(Eq, Debug)
pub(all) struct NavMesh {
  polys : Array[NavPoly]
}

///|
pub(open) trait AreaCostFilter {
  fn cost(Self, Int32) -> Double
}

///|
pub struct DefaultAreaCost {}

///|
pub fn DefaultAreaCost::new() -> DefaultAreaCost {
  DefaultAreaCost::{ }
}

///|
pub impl AreaCostFilter for DefaultAreaCost with fn cost(_self, _area) {
  1.0
}

///|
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
pub(open) trait AvoidanceModel {
  fn compute_velocity(Self, CrowdAgent, ArrayView[CrowdAgent], Float) -> @moonmath.Vec2
}
