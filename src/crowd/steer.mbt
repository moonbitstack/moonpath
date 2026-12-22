// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Local path corridor progression (`CrowdCorridor`) and squad formation offsets.

///|
/// Tracks an agent's active polygon corridor, trimming visited polygons and
/// exposing the next target corner.
pub struct CrowdCorridor {
  polys : Array[Int32]
  mut cursor : Int32
}

///|
/// Creates a `CrowdCorridor` from a polygon path.
pub fn CrowdCorridor::new(path : ArrayView[Int32]) -> CrowdCorridor {
  { polys: path.to_owned(), cursor: 0, }
}

///|
/// Advances the corridor cursor when the agent enters a later polygon.
pub fn CrowdCorridor::advance(
  self : CrowdCorridor,
  current_poly : Int32,
) -> Unit {
  for i in self.cursor..<self.polys.length() {
    if self.polys[i] == current_poly {
      self.cursor = i
      return
    }
  }
}

///|
/// Returns the remaining polygon ids starting at the current cursor.
pub fn CrowdCorridor::remaining(self : CrowdCorridor) -> Array[Int32] {
  let out : Array[Int32] = []
  for i in self.cursor..<self.polys.length() {
    out.push(self.polys[i])
  }
  out
}

///|
/// Returns `true` when the agent has reached the final polygon in the corridor.
pub fn CrowdCorridor::at_goal(self : CrowdCorridor) -> Bool {
  self.polys.is_empty() || self.cursor >= self.polys.length() - 1
}

///|
/// Squad formation layouts.
#derive(Eq, Debug)
pub(all) enum FormationKind {
  /// Single-file column trailing behind leader.
  Line
  /// V-shaped wedge flanking the leader.
  Wedge
  /// Circular ring around the leader.
  Ring
}

///|
/// Computes local 2D slot offsets `(right, back)` for `count` squad members.
pub fn formation_offsets(
  kind : FormationKind,
  count : Int32,
  spacing~ : Float = 1.5,
) -> Array[@moonmath.Vec2] {
  let out : Array[@moonmath.Vec2] = []
  match kind {
    Line =>
      for i in 0..<count {
        out.push(@moonmath.Vec2::new(0.0, -Float::from_int(i + 1) * spacing))
      }
    Wedge =>
      for i in 0..<count {
        let rank = i / 2 + 1
        let side = if i % 2 == 0 { -1.0 } else { 1.0 }
        out.push(
          @moonmath.Vec2::new(
            Float::from_double(side) * Float::from_int(rank) * spacing,
            -Float::from_int(rank) * spacing,
          ),
        )
      }
    Ring => {
      let r = spacing *
        Float::from_int(if count < 2 { 1 } else { count }) *
        0.25
      let denom = Float::from_int(if count < 1 { 1 } else { count }).to_double()
      for i in 0..<count {
        let ang = 6.283185307179586 * i.to_double() / denom
        out.push(
          @moonmath.Vec2::new(
            Float::from_double(@math.cos(ang) * r.to_double()),
            Float::from_double(@math.sin(ang) * r.to_double()),
          ),
        )
      }
    }
  }
  out
}
