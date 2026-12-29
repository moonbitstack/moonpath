///|
/// Resource limits guarding navigation baking and search routines.
#derive(Eq, Debug)
pub(all) struct PathLimits {
  max_iters : Int32
  max_voxels : Int32
  max_polys : Int32
}

///|
/// Returns conservative default resource limits.
pub fn PathLimits::default() -> PathLimits {
  { max_iters: 100000, max_voxels: 4000000, max_polys: 100000, }
}

///|
/// Validates that all resource limits are strictly positive.
pub fn PathLimits::validate(self : PathLimits) -> Unit raise PathError {
  if self.max_iters <= 0 {
    raise PathError::Refused("max_iters must be positive")
  }
  if self.max_voxels <= 0 {
    raise PathError::Refused("max_voxels must be positive")
  }
  if self.max_polys <= 0 {
    raise PathError::Refused("max_polys must be positive")
  }
}

///|
/// Configuration parameters for voxel-based NavMesh baking.
#derive(Eq, Debug)
pub(all) struct NavBuildConfig {
  cell_size : Float
  cell_height : Float
  agent_height : Float
  agent_radius : Float
  max_climb : Float
  max_slope_deg : Float
  max_voxels : Int32
  max_merge_verts : Int32
}

///|
/// Returns sensible default parameters for human-scale 3D navigation baking.
pub fn NavBuildConfig::default() -> NavBuildConfig {
  {
    cell_size: 0.3,
    cell_height: 0.2,
    agent_height: 1.8,
    agent_radius: 0.3,
    max_climb: 0.5,
    max_slope_deg: 45.0,
    max_voxels: 4000000,
    max_merge_verts: 6,
  }
}

///|
/// Validates baking dimensions and raises `PathError::Refused` on invalid values.
pub fn NavBuildConfig::validate(self : NavBuildConfig) -> Unit raise PathError {
  if self.cell_size <= 0.0 {
    raise PathError::Refused("cell_size must be positive")
  }
  if self.cell_height <= 0.0 {
    raise PathError::Refused("cell_height must be positive")
  }
  if self.agent_height <= 0.0 {
    raise PathError::Refused("agent_height must be positive")
  }
  if self.agent_radius < 0.0 {
    raise PathError::Refused("agent_radius must be non-negative")
  }
  if self.max_climb < 0.0 {
    raise PathError::Refused("max_climb must be non-negative")
  }
  if self.max_slope_deg <= 0.0 || self.max_slope_deg >= 90.0 {
    raise PathError::Refused("max_slope_deg must be in (0, 90)")
  }
  if self.max_voxels <= 0 {
    raise PathError::Refused("max_voxels must be positive")
  }
  if self.max_merge_verts < 3 {
    raise PathError::Refused("max_merge_verts must be at least 3")
  }
}

///|
/// Configuration parameters for ORCA crowd simulation.
#derive(Eq, Debug)
pub(all) struct CrowdConfig {
  time_horizon : Float
  neighbor_dist : Float
  max_neighbors : Int32
  max_speed : Float
  wall_margin : Float
}

///|
/// Returns sensible default ORCA crowd parameters.
pub fn CrowdConfig::default() -> CrowdConfig {
  {
    time_horizon: 2.0,
    neighbor_dist: 6.0,
    max_neighbors: 16,
    max_speed: 3.5,
    wall_margin: 0.05,
  }
}

///|
/// Validates crowd simulation parameters.
pub fn CrowdConfig::validate(self : CrowdConfig) -> Unit raise PathError {
  if self.time_horizon <= 0.0 {
    raise PathError::Refused("time_horizon must be positive")
  }
  if self.neighbor_dist <= 0.0 {
    raise PathError::Refused("neighbor_dist must be positive")
  }
  if self.max_neighbors <= 0 {
    raise PathError::Refused("max_neighbors must be positive")
  }
  if self.max_speed < 0.0 {
    raise PathError::Refused("max_speed must be non-negative")
  }
  if self.wall_margin < 0.0 {
    raise PathError::Refused("wall_margin must be non-negative")
  }
}
