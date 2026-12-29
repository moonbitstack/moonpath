#!/usr/bin/env python3
"""Generate docs/api.html from pkg.generated.mbti files and /// source comments.

Also refreshes the generated numbers used by the static pages:
version, package count, target count, proved-law count and API item count.
"""

import html
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DOCS = ROOT / "docs"
SRC = ROOT / "src"
TEMPLATES = ROOT / "scripts" / "templates"

PACKAGES = [
    ("moonpath", SRC, "moonpath",
     "Root facade: builds a grid NavMesh, locates polygons and returns a smoothed path."),
    ("moonpath/spec", SRC / "spec", "spec",
     "Shared contracts: NavMesh, NavPoly, CrowdAgent, DefaultAreaCost and the open AreaCostFilter and AvoidanceModel traits."),
    ("moonpath/build", SRC / "build", "build",
     "Grid NavMesh construction: VoxelConfig and build_grid_navmesh."),
    ("moonpath/query", SRC / "query", "query",
     "Polygon lookup, A* corridor query with AreaCostFilter and funnel smoothing."),
    ("moonpath/crowd", SRC / "crowd", "crowd",
     "OrcaAvoidance, static-wall ORCA, corridor progression, squad formations, and Crowd loop."),
    ("moonpath/octree", SRC / "octree", "octree",
     "3D volumetric obstacle-inflated octree navigation, SafeCorridor3D, and orca_3d."),
    ("moonpath/laws", SRC / "laws", "laws",
     "Twelve proved invariants checked by the formal proof pipeline."),
]

FUNC_PARAMS = {
    "build_grid": [
        ("cols", "Field width in cells."),
        ("rows", "Field height in cells."),
        ("cell_size", "World size of one cell edge."),
        ("blocked", "Cells excluded from the mesh, each an (x, z) pair."),
    ],
    "build_grid_navmesh": [
        ("cols", "Field width in cells."),
        ("rows", "Field height in cells."),
        ("cell_size", "World size of one cell edge."),
        ("blocked", "Cells excluded from the mesh, each an (x, z) pair."),
    ],
    "find_poly": [
        ("mesh", "Navigation mesh to inspect."),
        ("pt", "World-space query point."),
    ],
    "find_poly_path": [
        ("mesh", "Navigation mesh to search."),
        ("start_poly", "Index of the start polygon."),
        ("goal_poly", "Index of the goal polygon."),
        ("filter?", "Area cost filter; defaults to DefaultAreaCost."),
    ],
    "smooth_funnel": [
        ("mesh", "Navigation mesh."),
        ("poly_path", "Polygon corridor, usually returned by find_poly_path."),
        ("start", "Exact start point of the path."),
        ("goal", "Exact goal point of the path."),
    ],
    "find_path": [
        ("mesh", "Navigation mesh to search."),
        ("start", "World-space start point."),
        ("goal", "World-space goal point."),
    ],
    "DefaultAreaCost::new": [],
    "Crowd::new": [
        ("agents", "Agents to advance together."),
    ],
    "Crowd::step": [
        ("self", "Crowd to advance."),
        ("dt", "Time step in seconds."),
        ("model", "Avoidance model returning one safe velocity per agent."),
    ],
    "OrcaAvoidance::new": [
        ("time_horizon?", "Look-ahead horizon in seconds; default 2.0."),
    ],
    "law_voxel_cell_nonneg": [
        ("cx", "Cell x coordinate."),
        ("cz", "Cell z coordinate."),
    ],
    "law_poly_min_verts": [
        ("n_verts", "Number of vertices in a polygon."),
    ],
    "law_path_len_bound": [
        ("path_len", "Number of polygons on the path."),
        ("n_polys", "Total number of polygons in the mesh."),
    ],
    "law_agent_radius_pos": [
        ("radius_mm", "Agent radius in millimetres."),
    ],
    "law_grid_index_bounds": [
        ("r", "Row index."),
        ("c", "Column index."),
        ("rows", "Number of rows."),
        ("cols", "Number of columns."),
    ],
    "export_wireframe": [("mesh", "Navigation mesh to export.")],
    "Triangle3::new": [("a", "First vertex."), ("b", "Second vertex."), ("c", "Third vertex."), ("area?", "Area id (default 1).")],
    "voxelize_triangles": [("tris", "World-space triangles."), ("config", "Voxelization settings.")],
    "build_compact_heightfield": [("hf", "Raw heightfield."), ("agent_height?", "Minimum headroom (default 1.6).")],
    "erode_walkable_area": [("chf", "Compact heightfield to erode."), ("agent_radius?", "Clearance radius (default 0.25).")],
    "build_distance_field": [("chf", "Compact heightfield.")],
    "build_regions": [("chf", "Compact heightfield."), ("max_climb?", "Maximum step height (default 0.5).")],
    "build_navmesh_from_compact": [("chf", "Compact heightfield."), ("max_climb?", "Maximum step height (default 0.5).")],
    "build_from_triangles": [("tris", "World-space triangles."), ("config", "Voxelization settings."), ("agent_height?", "Minimum headroom."), ("agent_radius?", "Clearance radius."), ("max_climb?", "Maximum step height.")],
    "TileCache::new": [("cols", "Grid columns."), ("rows", "Grid rows."), ("cell_size", "Cell edge length."), ("base_blocked?", "Static blocked cells.")],
    "TileCache::add_box": [("self", "Tile cache."), ("min_x", "Minimum X."), ("min_z", "Minimum Z."), ("max_x", "Maximum X."), ("max_z", "Maximum Z.")],
    "TileCache::add_cylinder": [("self", "Tile cache."), ("cx", "Center X."), ("cz", "Center Z."), ("radius", "Obstacle radius.")],
    "TileCache::remove_obstacle": [("self", "Tile cache."), ("id", "Obstacle handle id.")],
    "TileCache::add_link": [("self", "Tile cache."), ("from_poly", "Source polygon id."), ("to_poly", "Destination polygon id."), ("bidirectional?", "Link both directions (default true).")],
    "TileCache::rebuild": [("self", "Tile cache.")],
    "find_nearest_point": [("mesh", "Navigation mesh."), ("pt", "Query point.")],
    "SlicedPathQuery::start": [("mesh", "Navigation mesh."), ("start_poly", "Start polygon id."), ("goal_poly", "Goal polygon id.")],
    "SlicedPathQuery::step": [("self", "Active query."), ("max_iters", "Expansion budget for this frame.")],
    "SlicedPathQuery::path": [("self", "Active query.")],
    "raycast": [("mesh", "Navigation mesh."), ("start_poly", "Starting polygon id."), ("start", "Ray origin."), ("goal", "Ray target."), ("steps?", "Sample steps (default 32).")],
    "move_along_surface": [("mesh", "Navigation mesh."), ("start_poly", "Starting polygon id."), ("start", "Start position."), ("desired", "Desired target position.")],
    "distance_to_wall": [("mesh", "Navigation mesh."), ("poly_id", "Current polygon id."), ("pos", "Query position."), ("max_radius?", "Probe radius (default 10.0).")],
    "theta_star": [("cols", "Grid columns."), ("rows", "Grid rows."), ("blocked_cells", "Blocked `(x, y)` cells."), ("start", "Start cell."), ("goal", "Goal cell.")],
    "FlowField::build": [("cols", "Grid columns."), ("rows", "Grid rows."), ("blocked_cells", "Blocked `(x, y)` cells."), ("goal", "Target cell.")],
    "FlowField::direction": [("self", "Flow field."), ("x", "Cell X."), ("y", "Cell Y.")],
    "FlowField::cost": [("self", "Flow field."), ("x", "Cell X."), ("y", "Cell Y.")],
    "orca_with_walls": [("agent", "Active agent."), ("others", "Neighboring agents."), ("walls", "Static wall segments."), ("dt", "Time step in seconds.")],
    "CrowdCorridor::new": [("path", "Initial polygon corridor.")],
    "CrowdCorridor::advance": [("self", "Corridor."), ("current_poly", "Current polygon id.")],
    "CrowdCorridor::remaining": [("self", "Corridor.")],
    "CrowdCorridor::at_goal": [("self", "Corridor.")],
    "formation_offsets": [("kind", "Formation layout."), ("count", "Number of members."), ("spacing?", "Slot spacing (default 1.5).")],
    "Aabb3::new": [("min", "Minimum corner."), ("max", "Maximum corner.")],
    "Aabb3::intersects": [("self", "First box."), ("other", "Second box.")],
    "Aabb3::contains": [("self", "Bounding box."), ("pt", "Query point.")],
    "SafeCorridor3D::boxes": [("self", "Safe flight corridor.")],
    "OctreeNav::new": [("origin", "Volume origin."), ("voxel_size", "Voxel edge size."), ("nx", "Cells along X."), ("ny", "Cells along Y."), ("nz", "Cells along Z.")],
    "OctreeNav::add_obstacle": [("self", "Navigation volume."), ("box", "Obstacle AABB."), ("margin?", "Inflation margin (default 0.0).")],
    "OctreeNav::is_free": [("self", "Navigation volume."), ("pt", "Query point.")],
    "OctreeNav::find_corridor": [("self", "Navigation volume."), ("start", "Start point."), ("goal", "Goal point.")],
    "orca_3d": [("pos", "Agent position."), ("pref_vel", "Preferred 3D velocity."), ("radius", "Agent radius."), ("max_speed", "Speed limit."), ("others", "Neighbors as `(pos, radius)`."), ("time_horizon?", "Look-ahead horizon in seconds (default 2.0).")],
    "PathError::refused": [("msg", "Error message.")],
    "PathError::exceeded": [("msg", "Error message.")],
    "DefaultAreaCost::with_flags": [("include_flags", "Required capability bit mask."), ("exclude_flags", "Forbidden capability bit mask.")],
    "PathLimits::default": [],
    "PathLimits::validate": [("self", "Resource limits.")],
    "NavBuildConfig::default": [],
    "NavBuildConfig::validate": [("self", "Build configuration.")],
    "CrowdConfig::default": [],
    "CrowdConfig::validate": [("self", "Crowd configuration.")],
    "douglas_peucker": [("pts", "Input 2D polyline."), ("eps", "Simplification tolerance.")],
    "merge_grid_polys": [("cols", "Grid columns."), ("rows", "Grid rows."), ("cell_size", "Cell edge length."), ("blocked", "Blocked `(x, z)` cells.")],
    "build_poly_mesh": [("chf", "Compact heightfield."), ("max_climb?", "Maximum step height (default 0.5).")],
    "build_detail_mesh": [("mesh", "Merged navigation mesh."), ("chf", "Compact heightfield.")],
    "voxelize_checked": [("tris", "World-space triangles."), ("cfg", "Validated build configuration with voxel limit.")],
    "TileCache::new_tiled": [("cols", "Grid columns."), ("rows", "Grid rows."), ("cell_size", "Cell edge length."), ("tile_size?", "Tile width in cells (default 8)."), ("base_blocked?", "Static blocked cells.")],
    "TileCache::dirty_count": [("self", "Tile cache.")],
    "TileCache::last_rebuilt_tiles": [("self", "Tile cache.")],
    "TileCache::add_link_ex": [("self", "Tile cache."), ("from_poly", "Source polygon id."), ("to_poly", "Destination polygon id."), ("bidirectional?", "Link both directions (default true)."), ("radius?", "Traversal radius (default 0.5)."), ("area?", "Area id (default 0).")],
    "build_nav_bvh": [("mesh", "Navigation mesh.")],
    "find_poly_bvh": [("mesh", "Navigation mesh."), ("bvh", "Prebuilt BVH."), ("pt", "Query point.")],
    "find_nearest_point_bvh": [("mesh", "Navigation mesh."), ("bvh", "Prebuilt BVH."), ("pt", "Query point.")],
    "find_poly_path_masked": [("mesh", "Navigation mesh."), ("start_poly", "Start polygon id."), ("goal_poly", "Goal polygon id."), ("flags", "Per-polygon capability bit flags."), ("cost_filter", "Area cost filter."), ("mask_filter", "Area mask filter.")],
    "extract_portals": [("mesh", "Navigation mesh."), ("poly_path", "Corridor polygon ids.")],
    "SlicedPathQuery::start_with_filter": [("mesh", "Navigation mesh."), ("start_poly", "Start polygon id."), ("goal_poly", "Goal polygon id."), ("filter", "Area cost filter.")],
    "grid_path_length": [("path", "Grid path cells.")],
    "theta_star_stats": [("cols", "Grid columns."), ("rows", "Grid rows."), ("blocked_cells", "Blocked `(x, y)` cells."), ("start", "Start cell."), ("goal", "Goal cell.")],
    "lazy_theta_star_stats": [("cols", "Grid columns."), ("rows", "Grid rows."), ("blocked_cells", "Blocked `(x, y)` cells."), ("start", "Start cell."), ("goal", "Goal cell.")],
    "lazy_theta_star": [("cols", "Grid columns."), ("rows", "Grid rows."), ("blocked_cells", "Blocked `(x, y)` cells."), ("start", "Start cell."), ("goal", "Goal cell.")],
    "astar_grid8": [("cols", "Grid columns."), ("rows", "Grid rows."), ("blocked_cells", "Blocked `(x, y)` cells."), ("start", "Start cell."), ("goal", "Goal cell.")],
    "jps_stats": [("cols", "Grid columns."), ("rows", "Grid rows."), ("blocked_cells", "Blocked `(x, y)` cells."), ("start", "Start cell."), ("goal", "Goal cell.")],
    "jps": [("cols", "Grid columns."), ("rows", "Grid rows."), ("blocked_cells", "Blocked `(x, y)` cells."), ("start", "Start cell."), ("goal", "Goal cell.")],
    "HpaGraph::build": [("cols", "Grid columns."), ("rows", "Grid rows."), ("chunk_size", "Chunk side length in cells."), ("blocked_cells", "Blocked `(x, y)` cells.")],
    "HpaGraph::invalidate_chunk": [("self", "HPA* graph."), ("cx", "Chunk X index."), ("cy", "Chunk Y index.")],
    "HpaGraph::portal_count": [("self", "HPA* graph.")],
    "HpaGraph::search": [("self", "HPA* graph."), ("start", "Start cell."), ("goal", "Goal cell.")],
    "FlowField::build_multi": [("cols", "Grid columns."), ("rows", "Grid rows."), ("blocked_cells", "Blocked `(x, y)` cells."), ("goals", "Target cells."), ("weights?", "Per-cell traversal weights.")],
    "FlowField::build_eikonal": [("cols", "Grid columns."), ("rows", "Grid rows."), ("blocked_cells", "Blocked `(x, y)` cells."), ("goal", "Target cell."), ("weights?", "Per-cell traversal weights.")],
    "FlowField::build_crowded": [("cols", "Grid columns."), ("rows", "Grid rows."), ("blocked_cells", "Blocked `(x, y)` cells."), ("goals", "Target cells."), ("density", "Per-cell crowd density."), ("density_weight?", "Density penalty multiplier (default 4.0).")],
    "FlowField::sample_direction": [("self", "Flow field."), ("pos", "Continuous 2D query position.")],
    "agent_orca_line": [("agent", "Active agent."), ("other", "Neighboring agent."), ("time_horizon", "Look-ahead horizon in seconds."), ("dt", "Time step in seconds.")],
    "extract_boundary_walls": [("mesh", "Navigation mesh.")],
    "morton_encode3": [("x", "X coordinate."), ("y", "Y coordinate."), ("z", "Z coordinate.")],
    "morton_decode3": [("code", "63-bit Morton code.")],
    "OctreeNav::occupied_count": [("self", "Navigation volume.")],
    "OctreeNav::memory_ratio": [("self", "Navigation volume.")],
    "OctreeNav::is_cell_blocked": [("self", "Navigation volume."), ("x", "Cell X."), ("y", "Cell Y."), ("z", "Cell Z.")],
    "merge_corridor_boxes": [("oct", "Navigation volume."), ("cells", "Voxel path cells.")],
    "law_flat_index_in_bounds": [("x", "Column index."), ("z", "Row index."), ("width", "Grid width."), ("depth", "Grid depth.")],
    "law_flat3_index_in_bounds": [("x", "X index."), ("y", "Y index."), ("z", "Z index."), ("nx", "Volume width."), ("ny", "Volume height."), ("nz", "Volume depth.")],
    "law_manhattan_triangle": [("x1", "First X."), ("y1", "First Y."), ("x2", "Second X."), ("y2", "Second Y."), ("x3", "Third X."), ("y3", "Third Y.")],
    "law_chebyshev_le_manhattan": [("dx", "Delta X."), ("dy", "Delta Y.")],
    "law_funnel_wedge_nonneg": [("rx", "Right ray X."), ("rz", "Right ray Z."), ("nlx", "New left ray X."), ("nlz", "New left ray Z.")],
    "law_orca_reciprocal_half": [("v_rel", "Relative velocity."), ("u", "Even separation shift.")],
    "law_morton_roundtrip_3bit": [("x", "X bit."), ("y", "Y bit."), ("z", "Z bit.")],
}

FIELD_DOCS = {
    "NavPoly.id": "Polygon identifier.",
    "NavPoly.verts": "Polygon vertices in winding order.",
    "NavPoly.neighbors": "Ids of polygons that share an edge.",
    "NavPoly.area": "Area id passed to AreaCostFilter.cost.",
    "NavPoly.center": "Centre used by A* estimates and point lookup.",
    "NavMesh.polys": "Walkable polygons in the mesh.",
    "CrowdAgent.id": "Agent identifier; neighbours with the same id are ignored.",
    "CrowdAgent.pos": "Current position in world space.",
    "CrowdAgent.vel": "Current velocity in world space.",
    "CrowdAgent.pref_vel": "Preferred velocity before avoidance.",
    "CrowdAgent.radius": "Collision radius of the agent.",
    "CrowdAgent.max_speed": "Speed cap applied after avoidance.",
    "VoxelConfig.cell_size": "Footprint of one voxel cell.",
    "VoxelConfig.cell_height": "Height of one voxel layer.",
    "VoxelConfig.walkable_slope_deg": "Maximum walkable slope in degrees.",
    "Crowd.agents": "Agents managed by this crowd.",
    "OrcaAvoidance.time_horizon": "Look-ahead horizon in seconds.",
    "OrcaAvoidance.walls": "Static boundary wall segments.",
    "DefaultAreaCost.include_flags": "Required capability bit mask.",
    "DefaultAreaCost.exclude_flags": "Forbidden capability bit mask.",
    "PortalEdge.neighbor": "Next polygon id across the portal.",
    "PortalEdge.left": "Left portal endpoint.",
    "PortalEdge.right": "Right portal endpoint.",
    "PathLimits.max_iters": "Maximum search iterations.",
    "PathLimits.max_voxels": "Maximum voxel count.",
    "PathLimits.max_polys": "Maximum polygon count.",
    "NavBuildConfig.cell_size": "Voxel horizontal cell size.",
    "NavBuildConfig.cell_height": "Voxel vertical cell height.",
    "NavBuildConfig.agent_height": "Minimum agent headroom.",
    "NavBuildConfig.agent_radius": "Agent clearance radius.",
    "NavBuildConfig.max_climb": "Maximum step height.",
    "NavBuildConfig.max_slope_deg": "Maximum walkable slope in degrees.",
    "NavBuildConfig.max_voxels": "Maximum allowed voxel count.",
    "NavBuildConfig.max_merge_verts": "Maximum vertices per merged polygon.",
    "CrowdConfig.time_horizon": "Look-ahead time horizon in seconds.",
    "CrowdConfig.neighbor_dist": "Neighbor query radius.",
    "CrowdConfig.max_neighbors": "Maximum considered neighbors.",
    "CrowdConfig.max_speed": "Default speed cap.",
    "CrowdConfig.wall_margin": "Static wall clearance margin.",
    "DetailSample.poly_id": "Owning polygon id.",
    "DetailSample.pos": "Sampled world-space position.",
    "DetailMesh.samples": "Collected surface height samples.",
    "OffMeshLink.radius": "Traversal clearance radius.",
    "OffMeshLink.area": "Area id for cost filtering.",
    "OrcaLine.point": "Point on half-plane boundary.",
    "OrcaLine.dir": "Unit tangent direction of half-plane.",
}

IMPL_DOCS = {
    "DefaultAreaCost": "Implements AreaCostFilter with unit cost for every area id.",
    "OrcaAvoidance": "Implements AvoidanceModel: steers away from close neighbours and caps speed.",
}

KIND_LABEL = {
    "value": "function",
    "type": "struct",
    "enum": "enum",
    "method": "method",
    "impl": "impl",
    "trait": "trait",
}


def inline_md(text):
    """Escape text, then turn `code` spans into <code> elements."""
    out = html.escape(text, quote=False)
    out = re.sub(r"`([^`]+)`", r"<code>\1</code>", out)
    return out


def extract_docs(directory):
    """Collect /// doc blocks from the package's non-test .mbt files."""
    docs = {}
    for path in sorted(Path(directory).glob("*.mbt")):
        if path.name.endswith(("_test.mbt", "_wbtest.mbt")):
            continue
        pending = []
        trait = None
        for raw in path.read_text(encoding="utf-8").splitlines():
            line = raw.strip()
            if line.startswith("///"):
                content = line[3:].strip()
                if content and content != "|":
                    pending.append(content)
                continue
            if not line or line.startswith("#") or line.startswith("@"):
                continue
            trait_match = re.match(r"pub(?:\([^)]*\))?\s+trait\s+([A-Za-z0-9_]+)", line)
            if trait_match:
                trait = trait_match.group(1)
            if pending:
                decl = re.match(r"pub(?:\([^)]*\))?\s+(?:fn|struct|enum|suberror|trait)\s+([A-Za-z0-9_]+(?:::[A-Za-z0-9_]+)?)", line)
                if decl:
                    docs[decl.group(1)] = " ".join(pending)
                else:
                    method = re.match(r"fn\s+([A-Za-z0-9_]+)\s*\(", line)
                    if method and trait:
                        docs[trait + "::" + method.group(1)] = " ".join(pending)
            pending = []
            if trait and line == "}":
                trait = None
    return docs


def parse_mbti(short, directory):
    """Parse pkg.generated.mbti into ordered API entries."""
    text = (Path(directory) / "pkg.generated.mbti").read_text(encoding="utf-8")
    lines = text.splitlines()
    entries = []
    section = ""
    i = 0
    while i < len(lines):
        raw = lines[i]
        line = raw.strip()
        if line.startswith("// Values"):
            section = "values"
            i += 1
            continue
        if line.startswith("// Types and methods"):
            section = "types"
            i += 1
            continue
        if line.startswith("// Traits"):
            section = "traits"
            i += 1
            continue
        if line.startswith("// Errors"):
            section = "errors"
            i += 1
            continue
        if line.startswith("// Type aliases") or line.startswith("// Generated") or line.startswith("package "):
            if line.startswith("// Type aliases"):
                section = "none"
            i += 1
            continue
        if line.startswith("import {") or line.startswith("}"):
            i += 1
            continue
        if line.startswith("#derive"):
            i += 1
            continue
        if section == "values" and line.startswith("pub fn "):
            name = re.match(r"pub fn ([A-Za-z0-9_]+)", line).group(1)
            entries.append({"kind": "value", "name": name, "sig": line})
        elif line.startswith("pub suberror "):
            name = re.search(r"suberror\s+([A-Za-z0-9_]+)", line).group(1)
            j = i + 1
            while j < len(lines) and lines[j].strip() != "}":
                j += 1
            entries.append({"kind": "enum", "name": name, "sig": line})
            i = j + 1
            continue
        elif line.startswith("pub(all) enum ") or line.startswith("pub enum "):
            name = re.search(r"enum\s+([A-Za-z0-9_]+)", line).group(1)
            j = i + 1
            while j < len(lines) and lines[j].strip() != "}":
                j += 1
            entries.append({"kind": "enum", "name": name, "sig": line})
            i = j + 1
            continue
        elif line.startswith("pub(all) struct ") or line.startswith("pub struct "):
            name = re.search(r"struct\s+([A-Za-z0-9_]+)", line).group(1)
            fields = []
            j = i + 1
            while j < len(lines) and lines[j].strip() != "}":
                if lines[j].strip():
                    fields.append(lines[j].strip())
                j += 1
            entries.append({"kind": "type", "name": name, "sig": line, "fields": fields})
            i = j + 1
            continue
        elif section in ("types", "errors") and line.startswith("pub fn "):
            name = re.match(r"pub fn ([A-Za-z0-9_:]+)", line).group(1)
            entries.append({"kind": "method", "name": name, "sig": line})
        elif line.startswith("pub impl "):
            impl_for = re.search(r"for\s+([A-Za-z0-9_]+)", line)
            entries.append({"kind": "impl", "name": impl_for.group(1) if impl_for else line, "sig": line})
        elif line.startswith("pub(open) trait ") or line.startswith("pub trait "):
            name = re.search(r"trait\s+([A-Za-z0-9_]+)", line).group(1)
            members = []
            j = i + 1
            while j < len(lines) and lines[j].strip() != "}":
                if lines[j].strip():
                    members.append(lines[j].strip())
                j += 1
            entries.append({"kind": "trait", "name": name, "sig": line, "members": members})
            i = j + 1
            continue
        i += 1
    return entries


def slugify(name):
    return re.sub(r"[^A-Za-z0-9]+", "-", name).strip("-").lower()


def render_entry(short, entry, docs):
    kind = entry["kind"]
    name = entry["name"]
    anchor = "api-" + short + "-" + ("impl-" + slugify(entry["sig"].split(" with ")[0]) + "-" if kind == "impl" else "") + slugify(name)
    sig = html.escape(" ".join(entry["sig"].split()), quote=False)
    parts = [
        f'<article class="api-item" id="{anchor}" data-kind="{kind}" data-pkg="{short}">',
        '<div class="api-item-head">',
        f"<h3><code>{html.escape(name, quote=False)}</code></h3>",
        f'<span class="api-kind">{KIND_LABEL[kind]}</span>',
        "</div>",
        f'<pre class="api-sig scroll"><code>{sig}</code></pre>',
    ]
    if kind == "impl":
        desc = IMPL_DOCS.get(name, "Trait implementation.")
        parts.append(f'<p class="api-desc">{inline_md(desc)}</p>')
    else:
        doc = docs.get(name)
        if not doc:
            raise SystemExit(f"missing /// documentation for {short}:{name}")
        parts.append(f'<p class="api-desc">{inline_md(doc)}</p>')
    params = FUNC_PARAMS.get(name)
    if params is None and kind in ("value", "method"):
        raise SystemExit(f"missing parameter notes for {short}:{name}")
    if params:
        parts.append('<table class="api-table"><thead><tr><th>Parameter</th><th>Notes</th></tr></thead><tbody>')
        for pname, pdoc in params:
            parts.append(f"<tr><td><code>{html.escape(pname)}</code></td><td>{inline_md(pdoc)}</td></tr>")
        parts.append("</tbody></table>")
    if kind == "type" and entry.get("fields"):
        parts.append('<table class="api-table"><thead><tr><th>Field</th><th>Type</th><th>Notes</th></tr></thead><tbody>')
        for field in entry["fields"]:
            fm = re.match(r"(?:mut\s+)?([A-Za-z0-9_]+)\s*:\s*(.+)", field)
            if not fm:
                continue
            fname, ftype = fm.group(1), fm.group(2).strip()
            fdoc = FIELD_DOCS.get(name + "." + fname, "")
            parts.append(
                "<tr><td><code>" + html.escape(fname) + "</code></td><td><code>"
                + html.escape(ftype, quote=False) + "</code></td><td>" + inline_md(fdoc) + "</td></tr>"
            )
        parts.append("</tbody></table>")
    if kind == "trait" and entry.get("members"):
        parts.append('<ul class="api-members">')
        for member in entry["members"]:
            mm = re.match(r"fn\s+([A-Za-z0-9_]+)", member)
            mdoc = docs.get(name + "::" + mm.group(1), "") if mm else ""
            parts.append(
                "<li><code>" + html.escape(" ".join(member.split()), quote=False) + "</code>"
                + (" &mdash; " + inline_md(mdoc) if mdoc else "") + "</li>"
            )
        parts.append("</ul>")
    parts.append("</article>")
    return "\n".join(parts)


def read_template(name):
    return (TEMPLATES / name).read_text(encoding="utf-8")


def build_api_page(pkg_data, total_items):
    head = read_template("head.html")
    foot = read_template("foot.html")
    head = (head
            .replace("{{TITLE}}", "moonpath — API reference")
            .replace("{{DESC}}", "Complete API reference for moonpath: every public package, type, trait, function and field generated from pkg.generated.mbti.")
            .replace("{{PAGE}}", "api")
            .replace("{{EXTRA_HEAD}}", '<script src="assets/api.js" defer></script>'))
    head = head.replace('<a data-nav="api"', '<a data-nav="api" aria-current="page"')
    toc = []
    sections = []
    for full, directory, short, desc in PACKAGES:
        entries = pkg_data[short]["entries"]
        toc.append(
            f'<li><a href="#pkg-{short}">{html.escape(full)}<span>{len(entries)}</span></a></li>'
        )
        body = []
        body.append(f'<section class="api-pkg" id="pkg-{short}" data-pkg="{short}">')
        body.append('<div class="api-pkg-head"><div>')
        body.append(f"<h2><code>{html.escape(full)}</code></h2>")
        body.append(f'<p class="api-pkg-desc">{inline_md(desc)}</p>')
        body.append("</div>")
        body.append(f'<span class="api-count">{len(entries)} declarations</span></div>')
        for entry in entries:
            body.append(render_entry(short, entry, pkg_data[short]["docs"]))
        body.append("</section>")
        sections.append("\n".join(body))
    body_html = f"""<main id="main">
  <section class="page-hero">
    <div class="wrap">
      <nav class="breadcrumbs" aria-label="Breadcrumb" data-zh-aria-label="面包屑"><a href="./index.html" data-zh="总览">Overview</a><span>/</span><span data-zh="API 参考">API reference</span></nav>
      <p class="tagline"><b>03</b> <span class="only-light" data-zh="完整参考 &mdash; 由 mbti 与文档注释生成">Complete reference &mdash; generated from mbti and /// docs</span><span class="only-dark" data-zh="完整参考 &mdash; 由 mbti 与源码注释生成">Complete reference &mdash; generated from mbti and source docs</span></p>
      <h1 class="display only-light" data-zh="<em>标本</em>索引。">Specimen <em>index.</em></h1>
      <h1 class="display only-dark" data-zh="接口<span class=&quot;mint&quot;>参考。</span>">API <span class="mint">reference.</span></h1>
      <p class="lead" data-zh="六个包的全部公开类型、trait、函数、方法与字段，均由各包的 <code>pkg.generated.mbti</code> 与源码里的 <code>///</code> 注释生成。页面上的计数与版本号由同一脚本刷新。">
        Every public type, trait, function, method and field of the six packages, generated from each package's <code>pkg.generated.mbti</code> and the <code>///</code> comments in source. Counts and the version on this and every page are refreshed by the same script.
      </p>
    </div>
  </section>
  <div class="wrap page-shell">
    <div class="api-layout">
      <aside class="api-toc scroll" aria-label="Packages" data-zh-aria-label="包列表">
        <h2 data-zh="包">Packages</h2>
        <ol>
          {"".join(toc)}
        </ol>
      </aside>
      <div class="api-main">
        <div class="api-searchbar">
          <label for="api-search" data-zh="筛选">Filter</label>
          <input id="api-search" type="search" autocomplete="off" spellcheck="false" placeholder="Search functions, types, fields..." data-zh-placeholder="搜索函数、类型、字段……" aria-label="Filter API entries" data-zh-aria-label="筛选 API 条目">
          <span class="api-match" id="api-match"><!--gen:api_items-->{total_items}<!--/gen--> entries</span>
        </div>
        <p class="api-empty" id="api-empty" data-zh="没有匹配的声明。">No declarations match this filter.</p>
        {"".join(sections)}
        <noscript><p class="api-empty is-visible">Search needs JavaScript; every declaration is visible without it.</p></noscript>
      </div>
    </div>
  </div>
</main>
"""
    return head + body_html + "\n" + foot


def replace_markers(text, values):
    for key, value in values.items():
        pattern = re.compile(r"<!--gen:" + re.escape(key) + r"-->.*?<!--/gen-->", re.S)
        text = pattern.sub(f"<!--gen:{key}-->{value}<!--/gen-->", text)
    return text


def main():
    pkg_data = {}
    total_items = 0
    laws_count = 0
    for full, directory, short, _desc in PACKAGES:
        if not (Path(directory) / "pkg.generated.mbti").exists():
            raise SystemExit(f"missing pkg.generated.mbti in {directory}")
        entries = parse_mbti(short, directory)
        docs = extract_docs(directory)
        pkg_data[short] = {"entries": entries, "docs": docs}
        total_items += len(entries)
        if short == "laws":
            laws_count = sum(1 for e in entries if e["kind"] == "value" and e["name"].startswith("law_"))
    mod_text = (ROOT / "moon.mod").read_text(encoding="utf-8")
    version = re.search(r'^version\s*=\s*"([^"]+)"', mod_text, re.M).group(1)
    targets = 4
    values = {
        "version": version,
        "packages": str(len(PACKAGES)),
        "targets": str(targets),
        "laws": str(laws_count),
        "api_items": str(total_items),
    }
    api_html = build_api_page(pkg_data, total_items)
    api_html = replace_markers(api_html, values)
    (DOCS / "api.html").write_text(api_html, encoding="utf-8", newline="\n")
    for name in ("index.html", "guide.html", "playground.html"):
        page = DOCS / name
        if page.exists():
            original = page.read_text(encoding="utf-8")
            updated = replace_markers(original, values)
            if updated != original:
                page.write_text(updated, encoding="utf-8", newline="\n")
    print(
        f"generated docs/api.html: {len(PACKAGES)} packages, {total_items} entries, "
        f"version {version}, {laws_count} laws"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
