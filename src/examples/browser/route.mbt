///|
fn write_pair(buf : StringBuilder, x : Float, z : Float) -> Unit {
  buf.write_string("[")
  buf.write_string(x.to_string())
  buf.write_string(",")
  buf.write_string(z.to_string())
  buf.write_string("]")
}

///|
fn write_poly(buf : StringBuilder, poly : @spec.NavPoly) -> Unit {
  buf.write_string("{\"id\":")
  buf.write_string(poly.id.to_string())
  buf.write_string(",\"area\":")
  buf.write_string(poly.area.to_string())
  buf.write_string(",\"center\":")
  write_pair(buf, poly.center.x, poly.center.z)
  buf.write_string(",\"verts\":[")
  for i = 0; i < poly.verts.length(); i = i + 1 {
    if i > 0 {
      buf.write_string(",")
    }
    let v = poly.verts[i]
    write_pair(buf, v.x, v.z)
  }
  buf.write_string("],\"neighbors\":[")
  for i = 0; i < poly.neighbors.length(); i = i + 1 {
    if i > 0 {
      buf.write_string(",")
    }
    buf.write_string(poly.neighbors[i].to_string())
  }
  buf.write_string("]}")
}

///|
fn write_poly_ref(buf : StringBuilder, id : Int32?) -> Unit {
  match id {
    Some(v) => buf.write_string(v.to_string())
    None => buf.write_string("null")
  }
}

///|
/// Builds a NavMesh from a grid and runs the library path query.
/// Blocked cells are `"x,z;x,z"`; returns mesh polygons, corridor indices and path points as JSON.
#export_name("moonpath_route")
pub fn route(
  cols : Int32,
  rows : Int32,
  cell_size : Double,
  blocked : String,
  sx : Double,
  sz : Double,
  gx : Double,
  gz : Double,
) -> String {
  let cell = Float::from_double(cell_size)
  let mesh = @moonpath.build_grid(cols, rows, cell, parse_blocked(blocked))
  let start_v = @moonmath.Vec3::new(
    Float::from_double(sx),
    0.0,
    Float::from_double(sz),
  )
  let goal_v = @moonmath.Vec3::new(
    Float::from_double(gx),
    0.0,
    Float::from_double(gz),
  )
  let start_poly = @query.find_poly(mesh, start_v)
  let goal_poly = @query.find_poly(mesh, goal_v)
  let path = @moonpath.find_path(mesh, start_v, goal_v)
  let corridor : Array[Int32]? = match (start_poly, goal_poly) {
    (Some(sp), Some(gp)) => @query.find_poly_path(mesh, sp, gp)
    _ => None
  }
  let buf = StringBuilder()
  buf.write_string("{\"ok\":true,\"polys\":[")
  for i = 0; i < mesh.polys.length(); i = i + 1 {
    if i > 0 {
      buf.write_string(",")
    }
    write_poly(buf, mesh.polys[i])
  }
  buf.write_string("],\"start_poly\":")
  write_poly_ref(buf, start_poly)
  buf.write_string(",\"goal_poly\":")
  write_poly_ref(buf, goal_poly)
  buf.write_string(",\"corridor\":[")
  match corridor {
    Some(ids) =>
      for i = 0; i < ids.length(); i = i + 1 {
        if i > 0 {
          buf.write_string(",")
        }
        buf.write_string(ids[i].to_string())
      }
    None => ()
  }
  buf.write_string("],\"path\":[")
  for i = 0; i < path.length(); i = i + 1 {
    if i > 0 {
      buf.write_string(",")
    }
    write_pair(buf, path[i].x, path[i].z)
  }
  buf.write_string("]}")
  buf.to_string()
}
