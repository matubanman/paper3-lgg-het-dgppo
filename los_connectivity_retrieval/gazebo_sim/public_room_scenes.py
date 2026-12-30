#!/usr/bin/env python3
"""Public room-based indoor Gazebo building benchmarks & unified SDF/COLLADA/OBJ geometry.

Strictly excludes all maze-type worlds per user requirement ("不要迷宫类的地图，要房间类地图").
Preserves 100% authentic original Gazebo .world layouts (including SDF <state> world poses,
original textures, and full COLLADA <matrix>/<translate>/<rotate>/<scale>/<instance_node>
and Wavefront .obj geometry) so Gazebo 3-D rendering and RViz /map + 3-D RobotModel align 1:1:

1. `office`            : CURE Multi-Room Office Building (30 x 22 m, 8 robots)
                         `/home/c216/hunter_ws/src/CURE1/cure_planner/worlds/office.world`
2. `willowgarage_west` : Official OSRF Willow Garage HQ — West Office Wing (58.6 x 45.7 m full building, 8 robots)
                         `/usr/share/gazebo-11/worlds/willowgarage.world`
3. `willowgarage_east` : Official OSRF Willow Garage HQ — East & North Office Wing (58.6 x 45.7 m full building, 8 robots)
                         `/usr/share/gazebo-11/worlds/willowgarage.world`
4. `ward_clinic`       : Public `gazebo_maps` 7-Ward Clinic Building (48 x 30 m, 8 robots: 1 per ward)
                         `/home/c216/shiyan/src/worlds/gazebo_maps-master/exploration_complex/2dmap.world`
                         (exact original textured walls with open top so rooms & robots are unobstructed)
5. `turtlebot3_house`  : Official ROBOTIS TurtleBot3 House 4-Room Residence (15.5 x 10.7 m, 6 robots)
                         `/home/c216/XTDrone/sitl_config/worlds/indoor2.world` (exact original <state> poses)
6. `aws_hospital`      : Official AWS RoboMaker Multi-Room Hospital Floorplan (25 x 56 m, 8 robots)
                         `/home/c216/shiyan/src/worlds/Dataset-of-Gazebo-Worlds-Models-and-Maps-master/worlds/hospital/hospital.world`
7. `robocup_indoor`    : Public RoboCup Indoor Hall & Partitioned Side Offices (10.5 x 8.2 m, 6 robots)
                         `/home/c216/XTDrone/sitl_config/worlds/robocup_indoor.world` (exact original <state> poses)
"""

from __future__ import annotations

import copy
import hashlib
import heapq
import math
import os
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
from scipy.ndimage import distance_transform_edt

GAZEBO_SIM_DIR = Path(__file__).resolve().parent
PKG_ROOT = GAZEBO_SIM_DIR.parent
FROM_SCRATCH_SRC = PKG_ROOT / "from_scratch" / "src"
if str(FROM_SCRATCH_SRC) not in sys.path:
    sys.path.insert(0, str(FROM_SCRATCH_SRC))

from connectivity_retrieval_sim import (  # noqa: E402
    Config,
    obstacle_retrieval_scene,
    open_retrieval_scene,
)
from los_scene_sim import Scene, polyline_sample  # noqa: E402
from mission_scene import office_retrieval_scene  # noqa: E402
from theory_refined_controller import RefinedConfig  # noqa: E402

PKG_WORLDS_DIR = GAZEBO_SIM_DIR / "catkin_ws" / "src" / "los_retrieval_gazebo" / "worlds"
PKG_RVIZ_DIR = GAZEBO_SIM_DIR / "catkin_ws" / "src" / "los_retrieval_gazebo" / "rviz"
WORLD_CACHE_DIR = GAZEBO_SIM_DIR / "world_cache"

MODEL_SEARCH_DIRS = [
    Path("/home/c216/shiyan/src/worlds/Dataset-of-Gazebo-Worlds-Models-and-Maps-master/worlds/hospital/models"),
    Path("/home/c216/shiyan/src/worlds/Dataset-of-Gazebo-Worlds-Models-and-Maps-master/worlds/bookstore/bookstore/models"),
    Path("/home/c216/shiyan/src/worlds/gazebo_maps-master/exploration_complex"),
    Path("/home/c216/XTDrone/sitl_config/models"),
    Path("/home/c216/.gazebo/models"),
    Path("/usr/share/gazebo-11/models"),
]

PUBLIC_ROOM_SCENES = (
    "office",
    "willowgarage_west",
    "willowgarage_east",
    "ward_clinic",
    "turtlebot3_house",
    "aws_hospital",
    "robocup_indoor",
    "forest",
    "forest_thin",
    "barn_mid",
    "ego_swarm_8",
)


def parse_pose(text: Optional[str]) -> Tuple[float, float, float, float, float, float]:
    if not text:
        return (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    vals = [float(v) for v in text.strip().split()]
    while len(vals) < 6:
        vals.append(0.0)
    return (vals[0], vals[1], vals[2], vals[3], vals[4], vals[5])


def compose_planar_pose(
    parent: Tuple[float, float, float, float, float, float],
    child: Tuple[float, float, float, float, float, float],
) -> Tuple[float, float, float, float, float, float]:
    px, py, pz, pr, pp, pyaw = parent
    cx, cy, cz, cr, cp, cyaw = child
    c, s = math.cos(pyaw), math.sin(pyaw)
    wx = px + c * cx - s * cy
    wy = py + s * cx + c * cy
    wz = pz + cz
    return (wx, wy, wz, pr + cr, pp + cp, pyaw + cyaw)


def resolve_gazebo_uri(uri: str) -> Optional[Path]:
    if not uri:
        return None
    u = uri.strip()
    if u.startswith("model:///"):
        u = "model://" + u[len("model:///"):]
    if u.startswith("model://"):
        rel = u[len("model://"):].lstrip("/")
        for base in MODEL_SEARCH_DIRS:
            cand = base / rel
            if cand.exists():
                return cand
    elif u.startswith("file://"):
        rel_f = u[len("file://"):]
        cand = Path(rel_f)
        if cand.exists():
            return cand
        cand2 = PKG_WORLDS_DIR / rel_f
        if cand2.exists():
            return cand2
    else:
        cand = Path(u)
        if cand.exists():
            return cand
        cand2 = PKG_WORLDS_DIR / u
        if cand2.exists():
            return cand2
    return None


def _physics_xml(fast: bool) -> str:
    if fast:
        return """    <physics name="default_physics" default="0" type="ode">
      <max_step_size>0.005</max_step_size>
      <real_time_factor>2.2</real_time_factor>
      <real_time_update_rate>440</real_time_update_rate>
      <ode>
        <solver>
          <type>quick</type>
          <iters>50</iters>
          <sor>1.3</sor>
        </solver>
      </ode>
    </physics>"""
    return """    <physics name="default_physics" default="0" type="ode">
      <max_step_size>0.002</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>500</real_time_update_rate>
      <ode>
        <solver>
          <type>quick</type>
          <iters>50</iters>
          <sor>1.3</sor>
        </solver>
      </ode>
    </physics>"""


def _write_scene_rviz_configs(
    override_scene: Optional[str] = None,
    override_num_robots: int = 0,
) -> None:
    """Write per-scene RViz configs with North-Up Orbit camera (+Y UP, +X RIGHT, matching Gazebo 1:1)
    and full 3-D URDF RobotModel displays for every robot in the team."""
    PKG_RVIZ_DIR.mkdir(parents=True, exist_ok=True)
    # (focal_x, focal_y, orbit_distance_m, grid_cell_m, grid_count, n_robots)
    rviz_specs: Dict[str, Tuple[float, float, float, float, int, int]] = {
        "office": (0.55, -0.48, 34.0, 2.0, 24, 8),
        "willowgarage_west": (-11.0, 0.50, 42.0, 4.0, 24, 8),
        "willowgarage_east": (15.5, 4.00, 46.0, 4.0, 24, 8),
        "ward_clinic": (20.50, -1.00, 52.0, 2.0, 32, 8),
        "turtlebot3_house": (2.22, -3.76, 20.5, 1.0, 24, 6),
        "aws_hospital": (0.00, 2.50, 46.0, 2.0, 32, 8),
        "robocup_indoor": (5.10, 0.00, 14.5, 1.0, 18, 6),
        "forest": (29.50, -4.00, 52.0, 4.0, 28, 8),
        "forest_thin": (29.50, -4.00, 52.0, 4.0, 28, 8),
        "barn_mid": (-2.25, 5.20, 13.5, 1.0, 16, 7),
        "ego_swarm_8": (2.20, 0.00, 24.5, 2.0, 14, 8),
        "obstacles": (-0.10, 0.00, 9.5, 1.0, 12, 7),
        "open": (-0.10, 0.00, 9.5, 1.0, 12, 7),
    }
    for sc, (cx, cy, dist, cell_sz, cell_cnt, n_rob_default) in rviz_specs.items():
        n_rob = (
            int(override_num_robots)
            if (override_scene == sc and int(override_num_robots) > 0)
            else n_rob_default
        )
        robot_displays = []
        for r_idx in range(n_rob):
            r_label = f"Robot_{r_idx}_Leader" if r_idx == 0 else f"Robot_{r_idx}_Follower"
            robot_displays.append(f"""    - Alpha: 1
      Class: rviz/RobotModel
      Collision Enabled: false
      Enabled: true
      Links:
        All Links Enabled: true
      Name: {r_label}
      Robot Description: /robot_{r_idx}/robot_description
      TF Prefix: ""
      Update Interval: 0
      Visual Enabled: true""")
        robots_yaml = "\n".join(robot_displays)

        txt = f"""Panels:
  - Class: rviz/Displays
    Name: Displays
  - Class: rviz/Views
    Name: Views
Visualization Manager:
  Class: ""
  Displays:
    - Alpha: 0.40
      Cell Size: {cell_sz}
      Class: rviz/Grid
      Color: 160; 160; 164
      Enabled: true
      Name: Grid
      Offset:
        X: {cx}
        Y: {cy}
        Z: 0
      Plane: XY
      Plane Cell Count: {cell_cnt}
      Reference Frame: <Fixed Frame>
    - Alpha: 0.88
      Class: rviz/Map
      Color Scheme: map
      Draw Behind: true
      Enabled: true
      Name: StaticMapReference
      Topic: /map
    - Class: rviz/MarkerArray
      Enabled: true
      Marker Topic: /los_retrieval/markers
      Name: SmoothLGGTopology
      Queue Size: 10
{robots_yaml}
    - Alpha: 0.90
      Class: rviz/LaserScan
      Color: 20; 110; 250
      Color Transformer: FlatColor
      Enabled: true
      Name: Leader_LiDAR
      Size (m): 0.045
      Style: Flat Squares
      Topic: /robot_0/scan
    - Alpha: 0.90
      Class: rviz/LaserScan
      Color: 255; 75; 55
      Color Transformer: FlatColor
      Enabled: true
      Name: Follower1_LiDAR
      Size (m): 0.045
      Style: Flat Squares
      Topic: /robot_1/scan
  Enabled: true
  Global Options:
    Background Color: 245; 247; 250
    Fixed Frame: map
    Frame Rate: 30
  Name: root
  Tools:
    - Class: rviz/Interact
    - Class: rviz/MoveCamera
  Value: true
  Views:
    Current:
      Class: rviz/Orbit
      Distance: {dist}
      Enable Stereo Rendering:
        Stereo Eye Separation: 0.06
        Stereo Focal Distance: 1
        Swap Stereo Eyes: false
        Value: false
      Field of View: 0.785398185
      Focal Point:
        X: {cx}
        Y: {cy}
        Z: 0
      Focal Shape Fixed Size: true
      Focal Shape Size: 0.05
      Invert Z Axis: false
      Name: Current View
      Near Clip Distance: 0.01
      Pitch: 1.5697963
      Target Frame: <Fixed Frame>
      Yaw: 4.712389
Window Geometry:
  Height: 960
  Width: 1680
  X: 80
  Y: 40
"""
        rp = PKG_RVIZ_DIR / f"los_retrieval_{sc}.rviz"
        if not rp.exists() or rp.read_text(encoding="utf-8") != txt:
            rp.write_text(txt, encoding="utf-8")


def _ensure_ward_clinic_open_roof_mesh() -> Path:
    """Create `ward_clinic_open.dae` from `2dmap/2d.dae` by removing ONLY `<node id='Plane'>`
    (the z=2.7m solid roof slab that blocks top-down Gazebo camera view due to Gazebo's CULL_NONE),
    while symlinking the exact original wall textures beside it so walls look 100% authentic."""
    src_dir = Path("/home/c216/shiyan/src/worlds/gazebo_maps-master/exploration_complex/2dmap")
    src_dae = src_dir / "2d.dae"
    dst_dae = PKG_WORLDS_DIR / "ward_clinic_open.dae"
    if not src_dae.exists():
        return dst_dae

    for tex_name in ("ceiling_tiled.jpg.003.jpg", "digital_wall.jpg.001.jpg"):
        src_tex = src_dir / tex_name
        dst_tex = PKG_WORLDS_DIR / tex_name
        if src_tex.exists() and not dst_tex.exists():
            try:
                dst_tex.symlink_to(src_tex)
            except OSError:
                dst_tex.write_bytes(src_tex.read_bytes())

    ET.register_namespace("", "http://www.collada.org/2005/11/COLLADASchema")
    tree = ET.parse(src_dae)
    root = tree.getroot()
    ns = {"c": "http://www.collada.org/2005/11/COLLADASchema"}
    for vs in root.findall(".//c:visual_scene", ns):
        for n in list(vs.findall("c:node", ns)):
            if n.attrib.get("id") == "Plane" or n.attrib.get("name") == "Plane":
                vs.remove(n)
    xml_bytes = ET.tostring(root, encoding="utf-8", xml_declaration=True)
    if not dst_dae.exists() or dst_dae.read_bytes() != xml_bytes:
        dst_dae.write_bytes(xml_bytes)
    return dst_dae


def _ensure_willowgarage_clean_visual_mesh() -> Optional[Path]:
    """Fix Gazebo 11 black/striped z-fighting floor in OSRF's willowgarage_visual.dae.

    In OSRF's SketchUp COLLADA export (`willowgarage_visual.dae`), the indoor floor is a
    zero-thickness double-sided sheet at z = 0.00000 where every upward (+Z) triangle shares
    the exact same vertices with a duplicate downward (-Z) triangle (without explicit NORMALs).
    Gazebo 11 averages (+Z) + (-Z) vertex normals to (0, 0, 0), rendering the floor pitch black
    and z-fighting with `ground_plane` at z = 0. Removing duplicate downward (-Z) floor faces
    and flipping the 8 downward-only floor faces restores the authentic bright OSRF indoor floor.
    """
    src_model_dir = Path("/home/c216/.gazebo/models/willowgarage")
    if not src_model_dir.exists():
        src_model_dir = Path("/usr/share/gazebo-11/models/willowgarage")
    src_dae = src_model_dir / "meshes" / "willowgarage_visual.dae"
    pkg_dir = PKG_WORLDS_DIR.parent
    dst_meshes_dir = pkg_dir / "meshes"
    dst_meshes_dir.mkdir(parents=True, exist_ok=True)
    dst_dae = dst_meshes_dir / "willowgarage_visual_clean.dae"
    if not src_dae.exists():
        return None

    # Symlink original Willow Garage textures into ../materials/textures/ relative to meshes/
    src_tex_dir = src_model_dir / "materials" / "textures"
    if src_tex_dir.exists():
        dst_tex_dir = pkg_dir / "materials" / "textures"
        dst_tex_dir.mkdir(parents=True, exist_ok=True)
        for tex_file in src_tex_dir.iterdir():
            if tex_file.is_file():
                dst_tex = dst_tex_dir / tex_file.name
                if not dst_tex.exists():
                    try:
                        dst_tex.symlink_to(tex_file)
                    except OSError:
                        dst_tex.write_bytes(tex_file.read_bytes())

    if dst_dae.exists() and dst_dae.stat().st_size > 1_000_000:
        return dst_dae

    ET.register_namespace("", "http://www.collada.org/2005/11/COLLADASchema")
    tree = ET.parse(src_dae)
    root = tree.getroot()
    ns = {"c": "http://www.collada.org/2005/11/COLLADASchema"}
    unit_el = root.find(".//c:unit", ns)
    unit_m = float(unit_el.attrib.get("meter", "1.0")) if unit_el is not None else 1.0

    # Pass 1: collect all upward-facing (+Z) floor triangle 2-D keys across the building
    upward_floor_keys = set()
    geom_cache = []
    for geom in root.findall(".//c:geometry", ns):
        mesh = geom.find("c:mesh", ns)
        if mesh is None:
            continue
        sources = {}
        for s in mesh.findall("c:source", ns):
            fa = s.find("c:float_array", ns)
            if fa is not None and fa.text:
                sources[s.attrib["id"]] = np.fromstring(fa.text, sep=" ")
        v_inp_el = mesh.find("c:vertices/c:input[@semantic='POSITION']", ns)
        if v_inp_el is None:
            continue
        pos = sources[v_inp_el.attrib["source"].lstrip("#")].reshape(-1, 3) * unit_m
        geom_cache.append((mesh, pos))
        for tri in mesh.findall("c:triangles", ns):
            p_el = tri.find("c:p", ns)
            if p_el is None or not p_el.text:
                continue
            inputs = tri.findall("c:input", ns)
            stride = max(int(i.attrib.get("offset", "0")) for i in inputs) + 1
            v_off = [int(i.attrib.get("offset", "0")) for i in inputs if i.attrib["semantic"] == "VERTEX"][0]
            raw_idx = np.fromstring(p_el.text, dtype=int, sep=" ").reshape(-1, 3, stride)
            v_idx = raw_idx[:, :, v_off]
            pts = pos[v_idx]
            near_zero = np.all(np.abs(pts[:, :, 2]) < 0.02, axis=1)
            for t_pts in pts[near_zero]:
                nz = np.cross(t_pts[1] - t_pts[0], t_pts[2] - t_pts[0])[2]
                if nz > 1e-8:
                    key = tuple(sorted(tuple(np.round(p[:2], 3)) for p in t_pts))
                    upward_floor_keys.add(key)

    # Pass 2: remove duplicate downward (-Z) floor faces and flip standalone downward floor faces to (+Z)
    for mesh, pos in geom_cache:
        for tri in list(mesh.findall("c:triangles", ns)):
            p_el = tri.find("c:p", ns)
            if p_el is None or not p_el.text:
                continue
            inputs = tri.findall("c:input", ns)
            stride = max(int(i.attrib.get("offset", "0")) for i in inputs) + 1
            v_off = [int(i.attrib.get("offset", "0")) for i in inputs if i.attrib["semantic"] == "VERTEX"][0]
            raw_idx = np.fromstring(p_el.text, dtype=int, sep=" ").reshape(-1, 3, stride)
            v_idx = raw_idx[:, :, v_off]
            pts = pos[v_idx]
            near_zero = np.all(np.abs(pts[:, :, 2]) < 0.02, axis=1)
            if not np.any(near_zero):
                continue
            keep_rows = []
            changed = False
            for k in range(raw_idx.shape[0]):
                if not near_zero[k]:
                    keep_rows.append(raw_idx[k])
                    continue
                t_pts = pts[k]
                nz = np.cross(t_pts[1] - t_pts[0], t_pts[2] - t_pts[0])[2]
                if nz < -1e-8:
                    changed = True
                    key = tuple(sorted(tuple(np.round(p[:2], 3)) for p in t_pts))
                    if key in upward_floor_keys:
                        # Drop duplicate coplanar (-Z) back-face so vertex normals stay (+Z)
                        continue
                    # Standalone downward floor face: flip vertex order (0, 2, 1) so normal is (+Z)
                    flipped = raw_idx[k][[0, 2, 1], :]
                    keep_rows.append(flipped)
                else:
                    keep_rows.append(raw_idx[k])
            if changed:
                if len(keep_rows) == 0:
                    mesh.remove(tri)
                else:
                    new_arr = np.asarray(keep_rows, dtype=int).reshape(-1)
                    tri.attrib["count"] = str(len(keep_rows))
                    p_el.text = " ".join(map(str, new_arr.tolist()))

    xml_bytes = ET.tostring(root, encoding="utf-8", xml_declaration=True)
    dst_dae.write_bytes(xml_bytes)
    return dst_dae


def _build_world_preserving_original_sdf(
    src_world_path: Path,
    camera_pose_str: str,
    fast: bool,
    strip_models: Sequence[str] = (),
    fix_triple_slash_uri: bool = True,
    world_name: str = "los_retrieval_world",
) -> str:
    """Load an original Gazebo .world file and preserve 100% of its models, <state>, lights,
    and ground plane, only setting <physics>, <gui><camera>, and unique world_name."""
    raw = src_world_path.read_text(encoding="utf-8")
    if fix_triple_slash_uri:
        raw = raw.replace("model:///", "model://")
    root = ET.fromstring(raw)
    world = root.find("world")
    if world is None:
        return raw
    world.attrib["name"] = world_name
    st_top = world.find("state")
    if st_top is not None:
        st_top.attrib["world_name"] = world_name

    for m in list(world.findall("model")):
        if m.attrib.get("name", "") in strip_models:
            world.remove(m)
            continue
        # Ensure all environment obstacles/walls in the world are strictly static (immovable)
        st_m = m.find("static")
        if st_m is None:
            st_m = ET.SubElement(m, "static")
        st_m.text = "1"
    st = world.find("state")
    if st is not None and strip_models:
        for sm in list(st.findall("model")):
            if sm.attrib.get("name", "") in strip_models:
                st.remove(sm)

    # Replace physics block cleanly
    old_phys = world.find("physics")
    if old_phys is not None:
        world.remove(old_phys)
    world.insert(0, ET.fromstring(_physics_xml(fast).strip()))

    # Disable shadows only in fast headless benchmark mode
    if fast:
        sc_el = world.find("scene")
        if sc_el is not None:
            sh_el = sc_el.find("shadows")
            if sh_el is not None:
                sh_el.text = "0"
        for lt in world.findall("light"):
            cs = lt.find("cast_shadows")
            if cs is not None:
                cs.text = "0"

    # Set North-Up initial GUI camera (+Y UP, +X RIGHT, matching RViz 1:1)
    old_gui = world.find("gui")
    if old_gui is not None:
        world.remove(old_gui)
    gui_el = ET.fromstring(
        f"""<gui fullscreen="0">
      <camera name="user_camera">
        <pose>{camera_pose_str}</pose>
        <view_controller>orbit</view_controller>
        <projection_type>perspective</projection_type>
      </camera>
    </gui>"""
    )
    world.append(gui_el)
    return '<?xml version="1.0" ?>\n' + ET.tostring(root, encoding="unicode")


def ensure_public_room_world_files() -> Dict[str, Tuple[Path, Path]]:
    """Generate clean, authentic normal and fast Gazebo .world files for all public room buildings."""
    PKG_WORLDS_DIR.mkdir(parents=True, exist_ok=True)
    _write_scene_rviz_configs()
    out: Dict[str, Tuple[Path, Path]] = {}

    # 1. Official OSRF Willow Garage Multi-Room Office HQ (/usr/share/gazebo-11/worlds/willowgarage.world)
    #    Complete 58.6 x 45.7 m building at native pose (-20 -20 0); clean +Z indoor floor (no z=0 black z-fighting)
    clean_wg_dae = _ensure_willowgarage_clean_visual_mesh()
    wg_visual_uri = (
        f"file://{clean_wg_dae}"
        if clean_wg_dae is not None
        else "model://willowgarage/meshes/willowgarage_visual.dae"
    )
    wg_cameras = {
        "willowgarage_west": "-11.0 -9.0 34.0 0 1.35 1.570796",
        "willowgarage_east": "15.5 -4.0 38.0 0 1.36 1.570796",
    }
    for wg_scene, cam_pose in wg_cameras.items():
        for fast in (False, True):
            suffix = "_fast" if fast else ""
            shadows = "0" if fast else "1"
            p = PKG_WORLDS_DIR / f"{wg_scene}{suffix}.world"
            xml_txt = f"""<?xml version="1.0" ?>
<sdf version="1.6">
  <world name="los_{wg_scene}_world">
    <gui>
      <camera name="user_camera">
        <pose>{cam_pose}</pose>
      </camera>
    </gui>
    <scene>
      <ambient>0.62 0.62 0.62 1</ambient>
      <background>0.7 0.7 0.7 1</background>
      <shadows>{shadows}</shadows>
    </scene>
{_physics_xml(fast)}
    <include>
      <uri>model://ground_plane</uri>
    </include>
    <include>
      <uri>model://sun</uri>
    </include>
    <model name="willowgarage">
      <static>true</static>
      <pose>-20 -20 0 0 0 0</pose>
      <link name="walls">
        <collision name="collision">
          <geometry>
            <mesh>
              <uri>model://willowgarage/meshes/willowgarage_collision.dae</uri>
            </mesh>
          </geometry>
        </collision>
        <visual name="visual">
          <pose>0 0 0.004 0 0 0</pose>
          <geometry>
            <mesh>
              <uri>{wg_visual_uri}</uri>
            </mesh>
          </geometry>
          <cast_shadows>false</cast_shadows>
        </visual>
      </link>
    </model>
  </world>
</sdf>
"""
            if not p.exists() or p.read_text(encoding="utf-8") != xml_txt:
                p.write_text(xml_txt, encoding="utf-8")
        out[wg_scene] = (
            PKG_WORLDS_DIR / f"{wg_scene}.world",
            PKG_WORLDS_DIR / f"{wg_scene}_fast.world",
        )

    # 2. Public gazebo_maps 7-Ward Clinic Building (2dmap.world with open top so rooms & robots are visible)
    open_dae_path = _ensure_ward_clinic_open_roof_mesh()
    for fast in (False, True):
        suffix = "_fast" if fast else ""
        p = PKG_WORLDS_DIR / f"ward_clinic{suffix}.world"
        sky_xml = "" if fast else """      <sky>
        <clouds>
          <speed>3</speed>
        </clouds>
      </sky>"""
        xml_txt = f"""<?xml version="1.0" ?>
<sdf version="1.6">
  <world name="los_ward_clinic_world">
    <gui>
      <camera name="user_camera">
        <pose>20.5 -5.5 48.0 0 1.48 1.570796</pose>
      </camera>
    </gui>
    <scene>
{sky_xml}
      <ambient>0.75 0.75 0.75 1</ambient>
      <background>0.5 0.5 0.5 1</background>
      <shadows>0</shadows>
    </scene>
{_physics_xml(fast)}
    <light type="directional" name="sun_1">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 500 0 -0.9 0</pose>
      <diffuse>0.95 0.95 0.95 1</diffuse>
      <specular>0.4 0.4 0.4 1</specular>
      <attenuation>
        <range>2000</range>
        <constant>1.0</constant>
        <linear>0.0</linear>
        <quadratic>0.0</quadratic>
      </attenuation>
      <direction>-0.1 0.05 -1.0</direction>
    </light>
    <light type="directional" name="sun_2">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 500 0 0.9 0</pose>
      <diffuse>0.95 0.95 0.95 1</diffuse>
      <specular>0.4 0.4 0.4 1</specular>
      <attenuation>
        <range>2000</range>
        <constant>1.0</constant>
        <linear>0.0</linear>
        <quadratic>0.0</quadratic>
      </attenuation>
      <direction>0.1 -0.05 -1.0</direction>
    </light>
    <model name="ground_flat">
      <static>true</static>
      <link name="ground">
        <pose>21 0 -0.03 0 0 0</pose>
        <collision name="groundc">
          <geometry>
            <box>
              <size>70 46 0.03</size>
            </box>
          </geometry>
        </collision>
        <visual name="groundv">
          <geometry>
            <box>
              <size>70 46 0.03</size>
            </box>
          </geometry>
          <material>
            <script>
              <uri>file://media/materials/scripts/gazebo.material</uri>
              <name>Gazebo/DarkGrey</name>
            </script>
          </material>
        </visual>
      </link>
    </model>
    <model name="2dmap">
      <pose>0 0 0 0 0 0</pose>
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry>
            <mesh>
              <scale>1 1 1</scale>
              <uri>file://{open_dae_path}</uri>
            </mesh>
          </geometry>
        </collision>
        <visual name="visual">
          <cast_shadows>0</cast_shadows>
          <geometry>
            <mesh>
              <scale>1 1 1</scale>
              <uri>file://{open_dae_path}</uri>
            </mesh>
          </geometry>
        </visual>
      </link>
    </model>
  </world>
</sdf>
"""
        if not p.exists() or p.read_text(encoding="utf-8") != xml_txt:
            p.write_text(xml_txt, encoding="utf-8")
    out["ward_clinic"] = (PKG_WORLDS_DIR / "ward_clinic.world", PKG_WORLDS_DIR / "ward_clinic_fast.world")

    # 3. Official ROBOTIS TurtleBot3 House (100% original indoor2.world + <state> poses; only strip z=5m drone ceiling)
    tb3_src = Path("/home/c216/XTDrone/sitl_config/worlds/indoor2.world")
    if tb3_src.exists():
        for fast in (False, True):
            suffix = "_fast" if fast else ""
            p = PKG_WORLDS_DIR / f"turtlebot3_house{suffix}.world"
            xml_txt = _build_world_preserving_original_sdf(
                tb3_src,
                camera_pose_str="2.22 -6.8 19.5 0 1.42 1.570796",
                fast=fast,
                strip_models=("ceiling",),
                world_name="los_turtlebot3_house_world",
            )
            if not p.exists() or p.read_text(encoding="utf-8") != xml_txt:
                p.write_text(xml_txt, encoding="utf-8")
    out["turtlebot3_house"] = (
        PKG_WORLDS_DIR / "turtlebot3_house.world",
        PKG_WORLDS_DIR / "turtlebot3_house_fast.world",
    )

    # 4. Official AWS RoboMaker Multi-Room Hospital (100% original hospital.world + top-down sun & camera)
    hosp_src = Path(
        "/home/c216/shiyan/src/worlds/Dataset-of-Gazebo-Worlds-Models-and-Maps-master/worlds/hospital/hospital.world"
    )
    if hosp_src.exists():
        raw_hosp = hosp_src.read_text(encoding="utf-8")
        for fast in (False, True):
            suffix = "_fast" if fast else ""
            p = PKG_WORLDS_DIR / f"aws_hospital{suffix}.world"
            h_root = ET.fromstring(raw_hosp)
            h_world = h_root.find("world")
            if h_world is not None:
                h_world.attrib["name"] = "los_aws_hospital_world"
                old_phys = h_world.find("physics")
                if old_phys is not None:
                    h_world.remove(old_phys)
                h_world.insert(0, ET.fromstring(_physics_xml(fast).strip()))
                h_world.insert(
                    1,
                    ET.fromstring(
                        """<scene>
      <ambient>0.65 0.65 0.65 1</ambient>
      <background>0.75 0.77 0.80 1</background>
      <shadows>0</shadows>
    </scene>"""
                    ),
                )
                h_world.insert(
                    2,
                    ET.fromstring(
                        """<include>
      <uri>model://sun</uri>
    </include>"""
                    ),
                )
                h_world.append(
                    ET.fromstring(
                        """<gui fullscreen="0">
      <camera name="user_camera">
        <pose>0.0 -5.5 38.0 0 1.40 1.570796</pose>
        <view_controller>orbit</view_controller>
        <projection_type>perspective</projection_type>
      </camera>
    </gui>"""
                    )
                )
            xml_txt = '<?xml version="1.0" encoding="utf-8"?>\n' + ET.tostring(h_root, encoding="unicode")
            if not p.exists() or p.read_text(encoding="utf-8") != xml_txt:
                p.write_text(xml_txt, encoding="utf-8")
    out["aws_hospital"] = (
        PKG_WORLDS_DIR / "aws_hospital.world",
        PKG_WORLDS_DIR / "aws_hospital_fast.world",
    )

    # 5. Public RoboCup Indoor Hall & Side Offices (100% original robocup_indoor.world WITH <state> intact)
    rc_src = Path("/home/c216/XTDrone/sitl_config/worlds/robocup_indoor.world")
    if rc_src.exists():
        for fast in (False, True):
            suffix = "_fast" if fast else ""
            p = PKG_WORLDS_DIR / f"robocup_indoor{suffix}.world"
            xml_txt = _build_world_preserving_original_sdf(
                rc_src,
                camera_pose_str="5.1 -2.3 15.8 0 1.42 1.570796",
                fast=fast,
                world_name="los_robocup_indoor_world",
            )
            if not p.exists() or p.read_text(encoding="utf-8") != xml_txt:
                p.write_text(xml_txt, encoding="utf-8")
    out["robocup_indoor"] = (
        PKG_WORLDS_DIR / "robocup_indoor.world",
        PKG_WORLDS_DIR / "robocup_indoor_fast.world",
    )

    # 6. Existing CURE Office (regenerated directly from authentic CURE1 office.world with unique world_name), Obstacles, and Open worlds
    off_src = Path("/home/c216/hunter_ws/src/CURE1/cure_planner/worlds/office.world")
    if off_src.exists():
        for fast in (False, True):
            suffix = "_fast" if fast else ""
            p = PKG_WORLDS_DIR / f"office{suffix}.world"
            xml_txt = _build_world_preserving_original_sdf(
                off_src,
                camera_pose_str="0.55 -6.5 38.5 0 1.40 1.570796",
                fast=fast,
                world_name="los_office_world",
            )
            if not p.exists() or p.read_text(encoding="utf-8") != xml_txt:
                p.write_text(xml_txt, encoding="utf-8")
    out["office"] = (
        PKG_WORLDS_DIR / "office.world",
        PKG_WORLDS_DIR / "office_fast.world",
    )

    # 7. Authentic 3-D Woodland Forest (CMU 342-tree oak + pine forest: `forest` full canopy & `forest_thin` open-canopy trunk view)
    forest_src_candidates = [
        Path("/home/c216/lwa/rl/los/realm_navigation_stack/src/development_environment/vehicle_simulator/world/forest.world"),
        Path("/home/c216/lwa/rl/los/realm_navigation_stack/src/p2os_urdf/world/forest_thin.world"),
    ]
    forest_src = next((c for c in forest_src_candidates if c.exists()), None)
    if forest_src is not None:
        raw_forest_resolved = forest_src.read_text(encoding="utf-8").replace("model://forest/", "model://")
        for f_scene, strip_canopy, cam_pose in (
            ("forest", False, "29.5 -36.0 21.0 0 0.85 1.570796"),
            ("forest_thin", True, "29.5 -9.0 46.0 0 1.44 1.570796"),
        ):
            for fast in (False, True):
                suffix = "_fast" if fast else ""
                p = PKG_WORLDS_DIR / f"{f_scene}{suffix}.world"
                f_root = ET.fromstring(raw_forest_resolved)
                f_world = f_root.find("world")
                if f_world is not None:
                    wname = f"los_{f_scene}_world"
                    f_world.attrib["name"] = wname
                    st_el = f_world.find("state")
                    if st_el is not None:
                        st_el.attrib["world_name"] = wname
                    for m_el in f_world.findall("model"):
                        st_m = m_el.find("static")
                        if st_m is None:
                            st_m = ET.SubElement(m_el, "static")
                        st_m.text = "1"
                        if strip_canopy:
                            for lk_el in m_el.findall("link"):
                                for vis_el in list(lk_el.findall("visual")):
                                    if vis_el.attrib.get("name", "") == "branch":
                                        lk_el.remove(vis_el)
                    old_phys = f_world.find("physics")
                    if old_phys is not None:
                        f_world.remove(old_phys)
                    f_world.insert(0, ET.fromstring(_physics_xml(fast).strip()))
                    sc_el = f_world.find("scene")
                    if sc_el is not None:
                        f_world.remove(sc_el)
                    f_world.insert(
                        1,
                        ET.fromstring(
                            """<scene>
      <ambient>0.65 0.65 0.65 1</ambient>
      <background>0.75 0.80 0.85 1</background>
      <shadows>0</shadows>
    </scene>"""
                        ),
                    )
                    old_gui = f_world.find("gui")
                    if old_gui is not None:
                        f_world.remove(old_gui)
                    f_world.append(
                        ET.fromstring(
                            f"""<gui fullscreen="0">
      <camera name="user_camera">
        <pose>{cam_pose}</pose>
        <view_controller>orbit</view_controller>
        <projection_type>perspective</projection_type>
      </camera>
    </gui>"""
                        )
                    )
                xml_txt = '<?xml version="1.0" ?>\n' + ET.tostring(f_root, encoding="unicode")
                if not p.exists() or p.read_text(encoding="utf-8") != xml_txt:
                    p.write_text(xml_txt, encoding="utf-8")
            out[f_scene] = (
                PKG_WORLDS_DIR / f"{f_scene}.world",
                PKG_WORLDS_DIR / f"{f_scene}_fast.world",
            )

    # 8. UT Austin ICRA BARN High-Density 245-Cylinder Forest (barn_mid_w195.world)
    barn_src = Path("/home/c216/shiyan/src/worlds/barn/barn_mid_w195.world")
    if barn_src.exists():
        raw_barn = barn_src.read_text(encoding="utf-8")
        for fast in (False, True):
            suffix = "_fast" if fast else ""
            p = PKG_WORLDS_DIR / f"barn_mid{suffix}.world"
            b_root = ET.fromstring(raw_barn)
            b_world = b_root.find("world")
            if b_world is not None:
                b_world.attrib["name"] = "los_barn_mid_world"
                for m_el in b_world.findall("model"):
                    st_m = m_el.find("static")
                    if st_m is None:
                        st_m = ET.SubElement(m_el, "static")
                    st_m.text = "1"
                    if m_el.attrib.get("name", "").startswith("unit_cylinder"):
                        for vis_el in m_el.findall(".//visual"):
                            mats = vis_el.findall("material")
                            if len(mats) >= 2:
                                # Keep BARN's intended steel-blue cylinder material instead of duplicate Gazebo/Grey override
                                vis_el.remove(mats[-1])
                old_phys = b_world.find("physics")
                if old_phys is not None:
                    b_world.remove(old_phys)
                b_world.insert(0, ET.fromstring(_physics_xml(fast).strip()))
                sc_el = b_world.find("scene")
                if sc_el is not None:
                    b_world.remove(sc_el)
                b_world.insert(
                    1,
                    ET.fromstring(
                        """<scene>
      <ambient>0.60 0.60 0.60 1</ambient>
      <background>0.72 0.74 0.77 1</background>
      <shadows>0</shadows>
    </scene>"""
                    ),
                )
                old_gui = b_world.find("gui")
                if old_gui is not None:
                    b_world.remove(old_gui)
                b_world.append(
                    ET.fromstring(
                        """<gui fullscreen="0">
      <camera name="user_camera">
        <pose>-2.25 3.6 13.8 0 1.46 1.570796</pose>
        <view_controller>orbit</view_controller>
        <projection_type>perspective</projection_type>
      </camera>
    </gui>"""
                    )
                )
            xml_txt = '<?xml version="1.0" ?>\n' + ET.tostring(b_root, encoding="unicode")
            if not p.exists() or p.read_text(encoding="utf-8") != xml_txt:
                p.write_text(xml_txt, encoding="utf-8")
    out["barn_mid"] = (
        PKG_WORLDS_DIR / "barn_mid.world",
        PKG_WORLDS_DIR / "barn_mid_fast.world",
    )

    # 9. ZJU FAST-Lab EGO-Swarm Cylindrical Pillar Forest (ego_swarm_8.world with 1:1 visual/collision r=0.30m cylinders)
    ego_src = Path("/home/c216/XTDrone/sitl_config/worlds/ego_swarm_8.world")
    if ego_src.exists():
        raw_ego = ego_src.read_text(encoding="utf-8")
        for fast in (False, True):
            suffix = "_fast" if fast else ""
            p = PKG_WORLDS_DIR / f"ego_swarm_8{suffix}.world"
            e_root = ET.fromstring(raw_ego)
            e_world = e_root.find("world")
            if e_world is not None:
                wname = "los_ego_swarm_8_world"
                e_world.attrib["name"] = wname
                st_el = e_world.find("state")
                if st_el is not None:
                    st_el.attrib["world_name"] = wname
                for m_el in e_world.findall("model"):
                    st_m = m_el.find("static")
                    if st_m is None:
                        st_m = ET.SubElement(m_el, "static")
                    st_m.text = "1"
                    if m_el.attrib.get("name", "").startswith("unit_cylinder"):
                        for col_r in m_el.findall(".//collision/geometry/cylinder/radius"):
                            col_r.text = "0.3"
                        for vis_l in m_el.findall(".//visual/geometry/cylinder/length"):
                            vis_l.text = "2.5"
                old_phys = e_world.find("physics")
                if old_phys is not None:
                    e_world.remove(old_phys)
                e_world.insert(0, ET.fromstring(_physics_xml(fast).strip()))
                sc_el = e_world.find("scene")
                if sc_el is not None:
                    e_world.remove(sc_el)
                e_world.insert(
                    1,
                    ET.fromstring(
                        f"""<scene>
      <ambient>0.58 0.58 0.58 1</ambient>
      <background>0.72 0.74 0.77 1</background>
      <shadows>{"0" if fast else "1"}</shadows>
    </scene>"""
                    ),
                )
                old_gui = e_world.find("gui")
                if old_gui is not None:
                    e_world.remove(old_gui)
                e_world.append(
                    ET.fromstring(
                        """<gui fullscreen="0">
      <camera name="user_camera">
        <pose>2.2 -2.2 25.0 0 1.45 1.570796</pose>
        <view_controller>orbit</view_controller>
        <projection_type>perspective</projection_type>
      </camera>
    </gui>"""
                    )
                )
            xml_txt = '<?xml version="1.0" ?>\n' + ET.tostring(e_root, encoding="unicode")
            if not p.exists() or p.read_text(encoding="utf-8") != xml_txt:
                p.write_text(xml_txt, encoding="utf-8")
    out["ego_swarm_8"] = (
        PKG_WORLDS_DIR / "ego_swarm_8.world",
        PKG_WORLDS_DIR / "ego_swarm_8_fast.world",
    )

    out["obstacles"] = (PKG_WORLDS_DIR / "obstacles.world", PKG_WORLDS_DIR / "obstacles_fast.world")
    out["open"] = (PKG_WORLDS_DIR / "open.world", PKG_WORLDS_DIR / "open_fast.world")
    return out


def _collada_node_local_matrix(node_el: ET.Element) -> np.ndarray:
    """Compose all COLLADA <matrix>, <translate>, <rotate>, <scale> child transforms in XML order."""
    mat = np.eye(4, dtype=float)
    for ch in node_el:
        tag = ch.tag.split("}")[-1]
        if tag == "matrix" and ch.text:
            vals = np.fromstring(ch.text, sep=" ", dtype=float)
            if vals.size == 16:
                mat = mat @ vals.reshape(4, 4)
        elif tag == "translate" and ch.text:
            vals = [float(x) for x in ch.text.split()]
            if len(vals) >= 3:
                t_mat = np.eye(4, dtype=float)
                t_mat[:3, 3] = vals[:3]
                mat = mat @ t_mat
        elif tag == "scale" and ch.text:
            vals = [float(x) for x in ch.text.split()]
            if len(vals) >= 3:
                mat = mat @ np.diag([vals[0], vals[1], vals[2], 1.0])
        elif tag == "rotate" and ch.text:
            vals = [float(x) for x in ch.text.split()]
            if len(vals) >= 4:
                ax, ay, az, ang_deg = vals[:4]
                nrm = math.hypot(math.hypot(ax, ay), az)
                if nrm > 1e-12:
                    ax, ay, az = ax / nrm, ay / nrm, az / nrm
                    th = math.radians(ang_deg)
                    c, s = math.cos(th), math.sin(th)
                    k_mat = np.array([[0.0, -az, ay], [az, 0.0, -ax], [-ay, ax, 0.0]], dtype=float)
                    r3 = np.eye(3, dtype=float) + s * k_mat + (1.0 - c) * (k_mat @ k_mat)
                    r4 = np.eye(4, dtype=float)
                    r4[:3, :3] = r3
                    mat = mat @ r4
    return mat


def _slice_triangles_at_z_cuts(
    pts_w: np.ndarray,
    tri_idx: np.ndarray,
    z_cuts_world: Sequence[float],
) -> List[Tuple[float, float, float, float]]:
    segs: List[Tuple[float, float, float, float]] = []
    if tri_idx.size == 0:
        return segs
    tp = pts_w[tri_idx]  # (T, 3, 3)
    # Filter out corrupted far-away SketchUp outlier vertices (> 120 m, e.g. willowgarage ID635 at 751 m)
    in_range = (np.max(np.abs(tp[:, :, 0]), axis=1) < 120.0) & (np.max(np.abs(tp[:, :, 1]), axis=1) < 120.0)
    z_min = tp[:, :, 2].min(axis=1)
    z_max = tp[:, :, 2].max(axis=1)
    non_flat = in_range & ((z_max - z_min) > 0.02)
    for z_cut in z_cuts_world:
        hits = np.where(non_flat & (z_min <= z_cut) & (z_max >= z_cut))[0]
        for ti in hits:
            tv = tp[ti]
            pts_2d = []
            for a, b in ((0, 1), (1, 2), (2, 0)):
                za, zb = tv[a, 2], tv[b, 2]
                if (za - z_cut) * (zb - z_cut) <= 0.0 and abs(zb - za) > 1e-9:
                    lam = (z_cut - za) / (zb - za)
                    pts_2d.append(tv[a, :2] + lam * (tv[b, :2] - tv[a, :2]))
            if len(pts_2d) >= 2:
                p0, p1 = pts_2d[0], pts_2d[1]
                if float(np.hypot(p1[0] - p0[0], p1[1] - p0[1])) > 1e-4:
                    segs.append((float(p0[0]), float(p0[1]), float(p1[0]), float(p1[1])))
    return segs


def _slice_collada_mesh_segments(
    dae_path: Path,
    world_pose: Tuple[float, float, float, float, float, float],
    scale_xyz: Tuple[float, float, float] = (1.0, 1.0, 1.0),
    z_cuts_world: Sequence[float] = (0.07, 0.15, 0.23),
) -> np.ndarray:
    """Slice a COLLADA .dae 3-D mesh (with full node transforms & library_nodes) at robot/LiDAR heights."""
    if not dae_path.exists() or dae_path.suffix.lower() != ".dae":
        return np.zeros((0, 4), dtype=float)
    root = ET.fromstring(dae_path.read_text(encoding="utf-8", errors="ignore"))
    ns = {"c": "http://www.collada.org/2005/11/COLLADASchema"}
    u_el = root.find(".//c:asset/c:unit", ns)
    unit_meter = float(u_el.attrib.get("meter", "1.0")) if u_el is not None else 1.0

    lib_nodes: Dict[str, ET.Element] = {
        n.attrib["id"]: n
        for n in root.findall(".//c:library_nodes/c:node", ns)
        if n.attrib.get("id")
    }
    geom_matrices: Dict[str, List[np.ndarray]] = {}

    def _walk_nodes(node_el: ET.Element, parent_mat: np.ndarray, depth: int = 0) -> None:
        if depth > 20:
            return
        cur_mat = parent_mat @ _collada_node_local_matrix(node_el)
        for ig in node_el.findall("c:instance_geometry", ns):
            gid = ig.attrib.get("url", "").lstrip("#")
            if gid:
                geom_matrices.setdefault(gid, []).append(cur_mat)
        for ino in node_el.findall("c:instance_node", ns):
            nid = ino.attrib.get("url", "").lstrip("#")
            if nid in lib_nodes:
                _walk_nodes(lib_nodes[nid], cur_mat, depth + 1)
        for child_n in node_el.findall("c:node", ns):
            _walk_nodes(child_n, cur_mat, depth + 1)

    for vs in root.findall(".//c:visual_scene", ns):
        for top_n in vs.findall("c:node", ns):
            _walk_nodes(top_n, np.eye(4, dtype=float), 0)

    wx, wy, wz, _, _, wyaw = world_pose
    cy, sy = math.cos(wyaw), math.sin(wyaw)
    sx, sy_s, sz = scale_xyz
    segs: List[Tuple[float, float, float, float]] = []

    for geom_parent in root.findall(".//c:geometry", ns):
        gid = geom_parent.attrib.get("id", "")
        if gid not in geom_matrices and geom_matrices:
            # Unreferenced geometry (such as stripped roof Plane-mesh) is not instantiated in visual_scene
            continue
        geom = geom_parent.find("c:mesh", ns)
        if geom is None:
            continue
        node_mats = geom_matrices.get(gid, [np.eye(4, dtype=float)])
        srcs: Dict[str, np.ndarray] = {}
        for src in geom.findall("c:source", ns):
            fa = src.find("c:float_array", ns)
            if fa is not None and fa.text:
                srcs[src.attrib["id"]] = np.fromstring(fa.text, sep=" ", dtype=float)
        vmap: Dict[str, np.ndarray] = {}
        for v in geom.findall("c:vertices", ns):
            inp = v.find("c:input", ns)
            if inp is not None:
                sid = inp.attrib["source"].lstrip("#")
                if sid in srcs:
                    vmap[v.attrib["id"]] = srcs[sid]

        for tag in ("triangles", "polylist"):
            for tri in geom.findall(f"c:{tag}", ns):
                inps = tri.findall("c:input", ns)
                if not inps:
                    continue
                stride = max(int(i.attrib.get("offset", "0")) for i in inps) + 1
                v_inps = [i for i in inps if i.attrib.get("semantic") == "VERTEX"]
                if not v_inps:
                    continue
                v_off = int(v_inps[0].attrib.get("offset", "0"))
                v_id = v_inps[0].attrib["source"].lstrip("#")
                if v_id not in vmap:
                    continue
                pts_raw = vmap[v_id].reshape(-1, 3)
                p_el = tri.find("c:p", ns)
                if p_el is None or not p_el.text:
                    continue
                raw_idx = np.fromstring(p_el.text, sep=" ", dtype=int)[v_off::stride]
                vcount_el = tri.find("c:vcount", ns)
                if tag == "polylist" and vcount_el is not None and vcount_el.text:
                    vcounts = np.fromstring(vcount_el.text, sep=" ", dtype=int)
                    tri_list = []
                    cursor = 0
                    for vc in vcounts:
                        poly = raw_idx[cursor:cursor + vc]
                        cursor += vc
                        for k in range(1, vc - 1):
                            tri_list.append((poly[0], poly[k], poly[k + 1]))
                    if not tri_list:
                        continue
                    idx = np.asarray(tri_list, dtype=int)
                else:
                    n_tri = (raw_idx.size // 3) * 3
                    if n_tri == 0:
                        continue
                    idx = raw_idx[:n_tri].reshape(-1, 3)

                ones = np.ones((pts_raw.shape[0], 1), dtype=float)
                for node_mat in node_mats:
                    pts_n = (np.hstack([pts_raw, ones]) @ node_mat.T)[:, :3] * unit_meter
                    pts_n[:, 0] *= sx
                    pts_n[:, 1] *= sy_s
                    pts_n[:, 2] *= sz

                    xw = wx + cy * pts_n[:, 0] - sy * pts_n[:, 1]
                    yw = wy + sy * pts_n[:, 0] + cy * pts_n[:, 1]
                    zw = wz + pts_n[:, 2]
                    pts_w = np.column_stack((xw, yw, zw))
                    segs.extend(_slice_triangles_at_z_cuts(pts_w, idx, z_cuts_world))

    if not segs:
        return np.zeros((0, 4), dtype=float)
    arr = np.asarray(segs, dtype=float)
    rounded = np.round(arr, 3)
    _, unique_idx = np.unique(rounded, axis=0, return_index=True)
    return arr[np.sort(unique_idx)]


def _slice_obj_mesh_segments(
    obj_path: Path,
    world_pose: Tuple[float, float, float, float, float, float],
    scale_xyz: Tuple[float, float, float] = (1.0, 1.0, 1.0),
    z_cuts_world: Sequence[float] = (0.07, 0.15, 0.23),
) -> np.ndarray:
    """Slice a Wavefront .obj triangle/polygon mesh at robot/LiDAR heights into 2-D segments."""
    if not obj_path.exists() or obj_path.suffix.lower() != ".obj":
        return np.zeros((0, 4), dtype=float)
    verts: List[Tuple[float, float, float]] = []
    tris: List[Tuple[int, int, int]] = []
    sx, sy_s, sz = scale_xyz
    for line in obj_path.read_text(encoding="utf-8", errors="ignore").splitlines():
        if line.startswith("v "):
            parts = line.split()
            if len(parts) >= 4:
                verts.append((float(parts[1]) * sx, float(parts[2]) * sy_s, float(parts[3]) * sz))
        elif line.startswith("f "):
            parts = line.split()[1:]
            if len(parts) >= 3:
                f_idx = []
                for tok in parts:
                    vi = int(tok.split("/")[0])
                    f_idx.append(vi - 1 if vi > 0 else len(verts) + vi)
                for k in range(1, len(f_idx) - 1):
                    tris.append((f_idx[0], f_idx[k], f_idx[k + 1]))
    if not verts or not tris:
        return np.zeros((0, 4), dtype=float)
    pts_n = np.asarray(verts, dtype=float)
    wx, wy, wz, _, _, wyaw = world_pose
    cy, sy = math.cos(wyaw), math.sin(wyaw)
    pts_w = np.column_stack((
        wx + cy * pts_n[:, 0] - sy * pts_n[:, 1],
        wy + sy * pts_n[:, 0] + cy * pts_n[:, 1],
        wz + pts_n[:, 2],
    ))
    segs = _slice_triangles_at_z_cuts(pts_w, np.asarray(tris, dtype=int), z_cuts_world)
    if not segs:
        return np.zeros((0, 4), dtype=float)
    arr = np.asarray(segs, dtype=float)
    rounded = np.round(arr, 3)
    _, unique_idx = np.unique(rounded, axis=0, return_index=True)
    return arr[np.sort(unique_idx)]


def extract_sdf_world_primitives(
    world_sdf_path: Path,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Recursively extract all 2-D boxes, cylinders, and mesh segments in z in [0.02, 0.34] m,
    honoring Gazebo SDF <state> world-frame poses for models, nested submodels, and links."""
    boxes: List[Tuple[float, float, float, float, float, float, float, float]] = []
    cylinders: List[Tuple[float, float, float]] = []
    segments_list: List[np.ndarray] = []

    tree = ET.parse(world_sdf_path)
    root = tree.getroot()
    world = root.find("world") if root.tag != "world" else root
    if world is None:
        return np.zeros((0, 8)), np.zeros((0, 3)), np.zeros((0, 4))

    # Gazebo <state> stores WORLD-FRAME poses for top-level models, nested <model>s, and <link>s!
    state_model_world_poses: Dict[str, Tuple[float, float, float, float, float, float]] = {}
    state_link_world_poses: Dict[Tuple[str, str], Tuple[float, float, float, float, float, float]] = {}

    def _collect_state_models(sm_el: ET.Element, prefix: str = "") -> None:
        mname = sm_el.attrib.get("name", "")
        scoped = f"{prefix}::{mname}" if prefix else mname
        p_el = sm_el.find("pose")
        if p_el is not None and p_el.text:
            state_model_world_poses[scoped] = parse_pose(p_el.text)
        for slk in sm_el.findall("link"):
            lname = slk.attrib.get("name", "")
            lp_el = slk.find("pose")
            if lp_el is not None and lp_el.text:
                state_link_world_poses[(scoped, lname)] = parse_pose(lp_el.text)
        for child_sm in sm_el.findall("model"):
            _collect_state_models(child_sm, scoped)

    st = world.find("state")
    if st is not None:
        for sm in st.findall("model"):
            _collect_state_models(sm, "")

    def visit_model_elem(
        m_el: ET.Element,
        parent_pose: Tuple[float, float, float, float, float, float],
        override_pose: Optional[Tuple[float, float, float, float, float, float]] = None,
        scoped_name: Optional[str] = None,
    ) -> None:
        mname = m_el.attrib.get("name", "")
        if mname in ("ground_plane", "ground_flat", "sun", "ceiling"):
            return
        cur_scope = scoped_name if scoped_name is not None else mname

        if cur_scope in state_model_world_poses:
            mp = state_model_world_poses[cur_scope]
        else:
            local_mp = override_pose if override_pose is not None else parse_pose(
                m_el.find("pose").text if m_el.find("pose") is not None else None
            )
            mp = compose_planar_pose(parent_pose, local_mp)

        for lk in m_el.findall("link"):
            lname = lk.attrib.get("name", "")
            if (cur_scope, lname) in state_link_world_poses:
                lp = state_link_world_poses[(cur_scope, lname)]
            else:
                lp = compose_planar_pose(
                    mp, parse_pose(lk.find("pose").text if lk.find("pose") is not None else None)
                )
            for col in lk.findall("collision"):
                cp = compose_planar_pose(
                    lp, parse_pose(col.find("pose").text if col.find("pose") is not None else None)
                )
                geom = col.find("geometry")
                if geom is None:
                    continue
                b_el = geom.find("box/size")
                if b_el is not None and b_el.text:
                    sx, sy, sz = [float(v) for v in b_el.text.split()]
                    if sx < 90.0 and sy < 90.0 and (cp[2] - 0.5 * sz) < 0.34 and (cp[2] + 0.5 * sz) > 0.02:
                        yaw = cp[5]
                        boxes.append((
                            cp[0], cp[1], 0.5 * sx, 0.5 * sy,
                            math.cos(-yaw), math.sin(-yaw), math.cos(yaw), math.sin(yaw),
                        ))
                c_el = geom.find("cylinder")
                if c_el is not None:
                    r_el = c_el.find("radius")
                    l_el = c_el.find("length")
                    if r_el is not None and l_el is not None:
                        rad = float(r_el.text)
                        length = float(l_el.text)
                        if (cp[2] - 0.5 * length) < 0.34 and (cp[2] + 0.5 * length) > 0.02:
                            cylinders.append((cp[0], cp[1], rad))
                mesh_el = geom.find("mesh")
                if mesh_el is not None:
                    uri_el = mesh_el.find("uri")
                    if uri_el is not None and uri_el.text:
                        mesh_path = resolve_gazebo_uri(uri_el.text)
                        if mesh_path is not None:
                            sc_el = mesh_el.find("scale")
                            sc = (
                                tuple(float(v) for v in sc_el.text.split())
                                if (sc_el is not None and sc_el.text)
                                else (1.0, 1.0, 1.0)
                            )
                            ext = mesh_path.suffix.lower()
                            if ext == ".dae":
                                segs = _slice_collada_mesh_segments(mesh_path, cp, scale_xyz=sc)
                            elif ext == ".obj":
                                segs = _slice_obj_mesh_segments(mesh_path, cp, scale_xyz=sc)
                            else:
                                segs = np.zeros((0, 4), dtype=float)
                            if segs.shape[0] > 0:
                                segments_list.append(segs)

        for sub_m in m_el.findall("model"):
            sub_name = sub_m.attrib.get("name", "")
            sub_scope = f"{cur_scope}::{sub_name}" if cur_scope else sub_name
            visit_model_elem(sub_m, mp, scoped_name=sub_scope)
        for inc in m_el.findall("include"):
            visit_include_elem(inc, mp, parent_scope=cur_scope)

    def visit_include_elem(
        inc_el: ET.Element,
        parent_pose: Tuple[float, float, float, float, float, float],
        parent_scope: str = "",
    ) -> None:
        uri_el = inc_el.find("uri")
        if uri_el is None or not uri_el.text:
            return
        u = uri_el.text.strip()
        if any(skip in u for skip in ("ground_plane", "sun", "floor_01_floor")):
            return
        model_dir = resolve_gazebo_uri(u)
        if model_dir is None:
            return
        sdf_file = model_dir / "model.sdf" if model_dir.is_dir() else model_dir
        if not sdf_file.exists():
            return
        inc_pose = parse_pose(inc_el.find("pose").text if inc_el.find("pose") is not None else None)
        inc_root = ET.parse(sdf_file).getroot()
        m_el = inc_root.find("model") if inc_root.tag != "model" else inc_root
        if m_el is not None:
            inc_name_el = inc_el.find("name")
            inc_name = (
                inc_name_el.text.strip()
                if (inc_name_el is not None and inc_name_el.text)
                else m_el.attrib.get("name", "")
            )
            inc_scope = f"{parent_scope}::{inc_name}" if parent_scope else inc_name
            has_inc_pose = inc_el.find("pose") is not None
            visit_model_elem(
                m_el,
                parent_pose,
                override_pose=inc_pose if has_inc_pose else None,
                scoped_name=inc_scope,
            )

    zero_pose = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    for m_el in world.findall("model"):
        mname = m_el.attrib.get("name", "")
        visit_model_elem(m_el, zero_pose, scoped_name=mname)
    for inc_el in world.findall("include"):
        visit_include_elem(inc_el, zero_pose, parent_scope="")

    box_arr = np.asarray(boxes, dtype=float) if boxes else np.zeros((0, 8), dtype=float)
    cyl_arr = np.asarray(cylinders, dtype=float) if cylinders else np.zeros((0, 3), dtype=float)
    seg_arr = np.vstack(segments_list) if segments_list else np.zeros((0, 4), dtype=float)
    return box_arr, cyl_arr, seg_arr


class UnifiedGazeboWorldScene:
    """Exact + cached sub-centimeter SDF/COLLADA/OBJ 2-D geometry for Gazebo worlds."""

    def __init__(
        self,
        world_sdf_path: Path,
        bounds: Tuple[float, float, float, float],
        grid_resolution: float = 0.04,
    ) -> None:
        self.world_sdf_path = Path(world_sdf_path).resolve()
        self.name = f"gazebo_world_{self.world_sdf_path.stem}"
        self.bounds = tuple(float(b) for b in bounds)
        self.occupancy_flag = True
        self.obstacles = None
        self.grid_resolution = float(grid_resolution)

        WORLD_CACHE_DIR.mkdir(parents=True, exist_ok=True)
        mtime_ns = self.world_sdf_path.stat().st_mtime_ns if self.world_sdf_path.exists() else 0
        key_str = f"v5|{self.world_sdf_path}|{mtime_ns}|{self.bounds}|{self.grid_resolution:.4f}"
        cache_hash = hashlib.sha1(key_str.encode("utf-8")).hexdigest()[:16]
        cache_file = WORLD_CACHE_DIR / f"{self.world_sdf_path.stem}_{cache_hash}.npz"

        if cache_file.exists():
            data = np.load(cache_file)
            self.boxes = data["boxes"]
            self.cylinders = data["cylinders"]
            self.segments = data["segments"]
            self.occ_grid = data["occ_grid"].astype(bool)
            self.sdf_grid = data["sdf_grid"].astype(np.float32)
            self.grad_x_grid = data["grad_x_grid"].astype(np.float32)
            self.grad_y_grid = data["grad_y_grid"].astype(np.float32)
            self.grid_origin = tuple(float(v) for v in data["grid_origin"])
        else:
            self.boxes, self.cylinders, self.segments = extract_sdf_world_primitives(self.world_sdf_path)
            if self.segments.shape[0] > 6000:
                xmin, xmax, ymin, ymax = self.bounds
                pad = 6.0
                keep = (
                    (np.maximum(self.segments[:, 0], self.segments[:, 2]) >= xmin - pad)
                    & (np.minimum(self.segments[:, 0], self.segments[:, 2]) <= xmax + pad)
                    & (np.maximum(self.segments[:, 1], self.segments[:, 3]) >= ymin - pad)
                    & (np.minimum(self.segments[:, 1], self.segments[:, 3]) <= ymax + pad)
                )
                self.segments = self.segments[keep]
            (
                self.occ_grid,
                self.sdf_grid,
                self.grad_x_grid,
                self.grad_y_grid,
                self.grid_origin,
            ) = self._build_raster_sdf()
            tmp_file = cache_file.with_name(f"{cache_file.stem}.tmp_{os.getpid()}.npz")
            np.savez_compressed(
                tmp_file,
                boxes=self.boxes,
                cylinders=self.cylinders,
                segments=self.segments,
                occ_grid=self.occ_grid,
                sdf_grid=self.sdf_grid,
                grad_x_grid=self.grad_x_grid,
                grad_y_grid=self.grad_y_grid,
                grid_origin=np.asarray(self.grid_origin, dtype=float),
            )
            os.replace(tmp_file, cache_file)

        self.occupancy = self.occ_grid
        self.map_resolution = self.grid_resolution
        self.map_origin = self.grid_origin
        self.signed_clearance = self.sdf_grid

    def _exact_primitive_clearance_and_gradient(self, pts: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        pts = np.atleast_2d(np.asarray(pts, dtype=float))
        m = pts.shape[0]
        has_prims = (self.boxes.shape[0] + self.cylinders.shape[0] + self.segments.shape[0]) > 0
        if not has_prims:
            xmin, xmax, ymin, ymax = self.bounds
            b_dists = np.stack([pts[:, 0] - xmin, xmax - pts[:, 0], pts[:, 1] - ymin, ymax - pts[:, 1]], axis=1)
            b_norms = np.array([[1.0, 0.0], [-1.0, 0.0], [0.0, 1.0], [0.0, -1.0]], dtype=float)
            idx = np.argmin(b_dists, axis=1)
            return b_dists[np.arange(m), idx], b_norms[idx]

        best_d = np.full(m, np.inf, dtype=float)
        best_g = np.tile(np.array([1.0, 0.0], dtype=float), (m, 1))
        rows = np.arange(m)

        if self.boxes.shape[0] > 0:
            wx, wy, hx, hy, cn, sn, cp, sp = [self.boxes[:, k] for k in range(8)]
            dx = pts[:, None, 0] - wx[None, :]
            dy = pts[:, None, 1] - wy[None, :]
            lx = dx * cn[None, :] - dy * sn[None, :]
            ly = dx * sn[None, :] + dy * cn[None, :]
            qx = np.abs(lx) - hx[None, :]
            qy = np.abs(ly) - hy[None, :]
            ox = np.maximum(qx, 0.0)
            oy = np.maximum(qy, 0.0)
            out_d = np.hypot(ox, oy)
            in_d = np.minimum(np.maximum(qx, qy), 0.0)
            dists = out_d + in_d
            idx = np.argmin(dists, axis=1)
            d_box = dists[rows, idx]
            lx_b, ly_b = lx[rows, idx], ly[rows, idx]
            ox_b, oy_b, od_b = ox[rows, idx], oy[rows, idx], out_d[rows, idx]
            qx_b, qy_b = qx[rows, idx], qy[rows, idx]
            glx = np.where(
                od_b > 1e-9,
                np.sign(lx_b) * ox_b / np.maximum(od_b, 1e-9),
                np.where(qx_b >= qy_b, np.sign(lx_b + 1e-12), 0.0),
            )
            gly = np.where(
                od_b > 1e-9,
                np.sign(ly_b) * oy_b / np.maximum(od_b, 1e-9),
                np.where(qx_b < qy_b, np.sign(ly_b + 1e-12), 0.0),
            )
            gx = cp[idx] * glx - sp[idx] * gly
            gy = sp[idx] * glx + cp[idx] * gly
            gn = np.maximum(np.hypot(gx, gy), 1e-9)
            best_d = d_box
            best_g = np.column_stack((gx / gn, gy / gn))

        if self.cylinders.shape[0] > 0:
            cx, cy, rad = self.cylinders[:, 0], self.cylinders[:, 1], self.cylinders[:, 2]
            dx = pts[:, None, 0] - cx[None, :]
            dy = pts[:, None, 1] - cy[None, :]
            cent_d = np.hypot(dx, dy)
            dists = cent_d - rad[None, :]
            idx = np.argmin(dists, axis=1)
            d_cyl = dists[rows, idx]
            upd = d_cyl < best_d
            if np.any(upd):
                cd = np.maximum(cent_d[rows, idx], 1e-9)
                g_cyl = np.column_stack((dx[rows, idx] / cd, dy[rows, idx] / cd))
                best_d[upd] = d_cyl[upd]
                best_g[upd] = g_cyl[upd]

        if self.segments.shape[0] > 0:
            ax_s, ay_s, bx_s, by_s = [self.segments[:, k] for k in range(4)]
            abx = bx_s - ax_s
            aby = by_s - ay_s
            ab2 = np.maximum(abx * abx + aby * aby, 1e-12)
            chunk = max(1, min(m, 512))
            for s0 in range(0, m, chunk):
                s1 = min(m, s0 + chunk)
                p_sub = pts[s0:s1]
                apx = p_sub[:, None, 0] - ax_s[None, :]
                apy = p_sub[:, None, 1] - ay_s[None, :]
                t = np.clip((apx * abx[None, :] + apy * aby[None, :]) / ab2[None, :], 0.0, 1.0)
                rx = apx - t * abx[None, :]
                ry = apy - t * aby[None, :]
                d2 = rx * rx + ry * ry
                idx = np.argmin(d2, axis=1)
                sub_rows = np.arange(s1 - s0)
                d_seg = np.sqrt(np.maximum(d2[sub_rows, idx], 0.0))
                upd = d_seg < best_d[s0:s1]
                if np.any(upd):
                    dn = np.maximum(d_seg, 1e-9)
                    g_seg = np.column_stack((rx[sub_rows, idx] / dn, ry[sub_rows, idx] / dn))
                    best_d[s0:s1][upd] = d_seg[upd]
                    best_g[s0:s1][upd] = g_seg[upd]

        return best_d, best_g

    def _build_raster_sdf(self) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, Tuple[float, float]]:
        xmin, xmax, ymin, ymax = self.bounds
        res = self.grid_resolution
        width = int(math.ceil((xmax - xmin) / res)) + 1
        height = int(math.ceil((ymax - ymin) / res)) + 1
        xs = xmin + np.arange(width, dtype=float) * res
        ys_top_down = ymin + np.arange(height - 1, -1, -1, dtype=float) * res

        occ = np.zeros((height, width), dtype=bool)
        gx, gy = np.meshgrid(xs, ys_top_down)

        if self.boxes.shape[0] > 0:
            pts = np.column_stack((gx.ravel(), gy.ravel()))
            wx, wy, hx, hy, cn, sn = [self.boxes[:, k] for k in range(6)]
            chunk = 8192
            occ_flat = np.zeros(pts.shape[0], dtype=bool)
            for s0 in range(0, pts.shape[0], chunk):
                s1 = min(pts.shape[0], s0 + chunk)
                dx = pts[s0:s1, None, 0] - wx[None, :]
                dy = pts[s0:s1, None, 1] - wy[None, :]
                lx = dx * cn[None, :] - dy * sn[None, :]
                ly = dx * sn[None, :] + dy * cn[None, :]
                occ_flat[s0:s1] = np.any(
                    (np.abs(lx) <= hx[None, :] + 0.35 * res) & (np.abs(ly) <= hy[None, :] + 0.35 * res),
                    axis=1,
                )
            occ |= occ_flat.reshape(height, width)

        if self.cylinders.shape[0] > 0:
            for cx, cy, rad in self.cylinders:
                occ |= np.hypot(gx - cx, gy - cy) <= (rad + 0.35 * res)

        if self.segments.shape[0] > 0:
            for x0, y0, x1, y1 in self.segments:
                seg_len = math.hypot(x1 - x0, y1 - y0)
                n_s = max(2, int(math.ceil(seg_len / (0.4 * res))) + 1)
                ts = np.linspace(0.0, 1.0, n_s)
                px = x0 + ts * (x1 - x0)
                py = y0 + ts * (y1 - y0)
                cols = np.clip(np.round((px - xmin) / res).astype(int), 0, width - 1)
                rows = np.clip(np.round((height - 1) - (py - ymin) / res).astype(int), 0, height - 1)
                occ[rows, cols] = True

        if not np.any(occ):
            occ[0, :] = occ[-1, :] = occ[:, 0] = occ[:, -1] = True

        free_d = distance_transform_edt(~occ) * res
        occ_d = distance_transform_edt(occ) * res
        sdf = (free_d - 0.5 * res).astype(np.float32)
        sdf[occ] = (-occ_d[occ] + 0.5 * res).astype(np.float32)

        d_drow, d_dcol = np.gradient(sdf, res)
        grad_x = d_dcol
        grad_y = -d_drow
        gn = np.maximum(np.hypot(grad_x, grad_y), 1e-8)
        grad_x = (grad_x / gn).astype(np.float32)
        grad_y = (grad_y / gn).astype(np.float32)
        return occ, sdf, grad_x, grad_y, (xmin, ymin)

    def query_clearance_and_gradient(self, pts: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        pts = np.atleast_2d(np.asarray(pts, dtype=float))
        m = pts.shape[0]
        if m <= 24 and (self.boxes.shape[0] + self.cylinders.shape[0] + self.segments.shape[0] > 0):
            return self._exact_primitive_clearance_and_gradient(pts)

        h, w = self.sdf_grid.shape
        res = self.grid_resolution
        ox, oy = self.grid_origin
        fc = np.clip((pts[:, 0] - ox) / res, 0.0, w - 1.001)
        fr = np.clip((h - 1.0) - (pts[:, 1] - oy) / res, 0.0, h - 1.001)
        c0 = fc.astype(int)
        r0 = fr.astype(int)
        dc = fc - c0
        dr = fr - r0
        c1 = np.minimum(c0 + 1, w - 1)
        r1 = np.minimum(r0 + 1, h - 1)

        w00 = (1.0 - dr) * (1.0 - dc)
        w01 = (1.0 - dr) * dc
        w10 = dr * (1.0 - dc)
        w11 = dr * dc

        d_val = (
            w00 * self.sdf_grid[r0, c0]
            + w01 * self.sdf_grid[r0, c1]
            + w10 * self.sdf_grid[r1, c0]
            + w11 * self.sdf_grid[r1, c1]
        ).astype(float)
        gx = (
            w00 * self.grad_x_grid[r0, c0]
            + w01 * self.grad_x_grid[r0, c1]
            + w10 * self.grad_x_grid[r1, c0]
            + w11 * self.grad_x_grid[r1, c1]
        ).astype(float)
        gy = (
            w00 * self.grad_y_grid[r0, c0]
            + w01 * self.grad_y_grid[r0, c1]
            + w10 * self.grad_y_grid[r1, c0]
            + w11 * self.grad_y_grid[r1, c1]
        ).astype(float)
        gn = np.maximum(np.hypot(gx, gy), 1e-9)
        return d_val, np.column_stack((gx / gn, gy / gn))


def _build_medial_room_scene(
    scene_name: str,
    gz_world: UnifiedGazeboWorldScene,
    patrol_anchors: Sequence[Tuple[float, float]],
    return_anchors: Sequence[Tuple[float, float]],
    follower_starts: Sequence[Tuple[float, float]],
    safe_corridor_clearance: float = 0.28,
    min_start_clearance: float = 0.34,
) -> Scene:
    """Construct a Scene with medial-axis A* leader patrol/return polylines on UnifiedGazeboWorldScene."""
    sdf = gz_world.sdf_grid
    occ = gz_world.occ_grid
    res = gz_world.grid_resolution
    origin = gz_world.grid_origin
    height, width = sdf.shape

    safe_mask = sdf >= safe_corridor_clearance
    safe_rows, safe_cols = np.nonzero(safe_mask)
    if safe_rows.size == 0:
        raise RuntimeError(f"No safe cells >= {safe_corridor_clearance} m in {scene_name}")

    def world_to_rc(pt: Tuple[float, float]) -> Tuple[float, float]:
        col = (pt[0] - origin[0]) / res
        row = (height - 1.0) - (pt[1] - origin[1]) / res
        return row, col

    def rc_to_world(r: int, c: int) -> np.ndarray:
        return np.array([
            origin[0] + c * res,
            origin[1] + (height - 1 - r) * res,
        ], dtype=float)

    r0_q, c0_q = world_to_rc(patrol_anchors[0])
    idx0 = int(np.argmin((safe_rows - r0_q) ** 2 + (safe_cols - c0_q) ** 2))
    seed_cell = (int(safe_rows[idx0]), int(safe_cols[idx0]))

    comp_mask = np.zeros_like(safe_mask, dtype=bool)
    comp_mask[seed_cell] = True
    bfs_q = [seed_cell]
    dirs8 = [
        (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
        (-1, -1, math.sqrt(2.0)), (-1, 1, math.sqrt(2.0)),
        (1, -1, math.sqrt(2.0)), (1, 1, math.sqrt(2.0)),
    ]
    head = 0
    while head < len(bfs_q):
        cr, cc = bfs_q[head]
        head += 1
        for dr, dc, _ in dirs8:
            nr, nc = cr + dr, cc + dc
            if 0 <= nr < height and 0 <= nc < width and safe_mask[nr, nc] and not comp_mask[nr, nc]:
                comp_mask[nr, nc] = True
                bfs_q.append((nr, nc))

    comp_rows, comp_cols = np.nonzero(comp_mask)

    def snap_to_comp(pt: Tuple[float, float], min_clr: float = safe_corridor_clearance) -> Tuple[int, int]:
        rq, cq = world_to_rc(pt)
        cand_mask = comp_mask & (sdf >= min_clr)
        cr_arr, cc_arr = np.nonzero(cand_mask)
        if cr_arr.size == 0:
            cr_arr, cc_arr = comp_rows, comp_cols
        idx = int(np.argmin((cr_arr - rq) ** 2 + (cc_arr - cq) ** 2))
        return int(cr_arr[idx]), int(cc_arr[idx])

    def astar_medial(start: Tuple[int, int], goal: Tuple[int, int]) -> List[Tuple[int, int]]:
        if start == goal:
            return [start]
        pq = [(0.0, start)]
        g_cost = {start: 0.0}
        pred: Dict[Tuple[int, int], Tuple[int, int]] = {}
        while pq:
            _, cur = heapq.heappop(pq)
            if cur == goal:
                break
            cr, cc = cur
            for dr, dc, step_len in dirs8:
                nr, nc = cr + dr, cc + dc
                if not (0 <= nr < height and 0 <= nc < width and comp_mask[nr, nc]):
                    continue
                nxt = (nr, nc)
                c_val = float(sdf[nr, nc])
                w_step = step_len * (1.0 + 0.65 / ((c_val + 0.06) ** 2))
                nc_val = g_cost[cur] + w_step
                if nc_val < g_cost.get(nxt, np.inf):
                    g_cost[nxt] = nc_val
                    pred[nxt] = cur
                    h_val = math.hypot(nr - goal[0], nc - goal[1])
                    heapq.heappush(pq, (nc_val + h_val, nxt))
        if goal not in pred:
            raise RuntimeError(f"[{scene_name}] Disconnected anchor {goal} from {start}")
        path = [goal]
        while path[-1] != start:
            path.append(pred[path[-1]])
        return path[::-1]

    def world_clr(pt: np.ndarray) -> float:
        rq, cq = world_to_rc((float(pt[0]), float(pt[1])))
        rr = int(np.clip(round(rq), 0, height - 1))
        cc = int(np.clip(round(cq), 0, width - 1))
        return float(sdf[rr, cc])

    def smooth_cells(cells: List[Tuple[int, int]]) -> np.ndarray:
        pts = np.asarray([rc_to_world(*c) for c in cells[::2]] + [rc_to_world(*cells[-1])], dtype=float)
        if len(pts) < 4:
            return pts
        for _ in range(8):
            upd = pts.copy()
            for k in range(1, len(pts) - 1):
                cand = 0.25 * pts[k - 1] + 0.50 * pts[k] + 0.25 * pts[k + 1]
                if world_clr(cand) >= min(0.45, world_clr(pts[k]) - 0.015):
                    upd[k] = cand
            pts = upd
        kept = [pts[0]]
        for pt in pts[1:-1]:
            if float(np.linalg.norm(pt - kept[-1])) >= 0.22:
                kept.append(pt)
        kept.append(pts[-1])
        return np.asarray(kept, dtype=float)

    def build_route(anchors: Sequence[Tuple[float, float]]) -> np.ndarray:
        cells = [snap_to_comp(a) for a in anchors]
        segs: List[np.ndarray] = []
        for s_c, g_c in zip(cells[:-1], cells[1:]):
            if s_c == g_c:
                continue
            sp = smooth_cells(astar_medial(s_c, g_c))
            segs.append(sp if not segs else sp[1:])
        return np.vstack(segs)

    coverage = build_route(patrol_anchors)
    return_route = build_route(return_anchors)

    snapped_followers = [rc_to_world(*snap_to_comp(fs, min_clr=min_start_clearance)) for fs in follower_starts]
    starts = np.vstack([coverage[0][None, :], np.asarray(snapped_followers, dtype=float)])

    return Scene(
        scene_name,
        gz_world.bounds,
        np.zeros((0, 4), dtype=float),
        coverage,
        starts,
        return_waypoints=return_route,
        occupancy=occ,
        map_resolution=res,
        map_origin=origin,
        signed_clearance=sdf.astype(float),
    )


def _apply_gazebo_rigid_body_a3_buffers(cfg: Config, controller_mode: str, is_room: bool = True) -> None:
    if controller_mode == "refined":
        base_dr = 0.145 if float(cfg.sensing_range) >= 2.95 else (0.100 if is_room else 0.065)
        cfg.distance_buffer = max(float(cfg.distance_buffer), base_dr)
        cfg.clearance_buffer = max(float(cfg.clearance_buffer), 0.025 if is_room else 0.022)
        cfg.obstacle_buffer = max(float(cfg.obstacle_buffer), 0.052 if is_room else 0.044)
        cfg.collision_buffer = max(float(cfg.collision_buffer), 0.060)


def _adjust_scene_robot_count(
    scene: Scene,
    gz_world: UnifiedGazeboWorldScene,
    cfg: Config,
    num_robots: int,
) -> Scene:
    """Deterministically adjust total team size (1 Leader + (num_robots - 1) Followers).

    - num_robots <= 0 or num_robots == len(scene.starts): keep exact preset starts.
    - 1 <= num_robots < len(scene.starts): keep Leader 0 and select (num_robots - 1)
      followers evenly spaced along patrol discovery order.
    - num_robots > len(scene.starts): keep all preset starts and deterministically
      place additional collision-free, LOS-discoverable followers along the patrol route.
    """
    n_target = int(num_robots)
    n_default = int(scene.starts.shape[0])
    if n_target <= 0 or n_target == n_default:
        return scene

    if n_target == 1:
        new_starts = scene.starts[:1].copy()
    elif n_target < n_default:
        n_f = n_target - 1
        followers = scene.starts[1:].copy()
        path_cov = polyline_sample(scene.waypoints, spacing=0.08)
        disc_r = max(0.60, float(cfg.sensing_range - cfg.distance_buffer - cfg.lookahead))

        def _first_contact_idx(pt: np.ndarray) -> int:
            dists = np.hypot(path_cov[:, 0] - pt[0], path_cov[:, 1] - pt[1])
            within = np.flatnonzero(dists <= disc_r)
            return int(within[0]) if within.size > 0 else int(np.argmin(dists))

        order = sorted(range(followers.shape[0]), key=lambda idx: _first_contact_idx(followers[idx]))
        picked_pos = np.round(np.linspace(0, len(order) - 1, n_f)).astype(int)
        chosen_indices = [order[int(k)] for k in picked_pos]
        new_starts = np.vstack([scene.starts[0:1].copy(), followers[chosen_indices]])
    else:
        extra_needed = n_target - n_default
        placed: List[np.ndarray] = [scene.starts[k].copy() for k in range(n_default)]
        path_cov = polyline_sample(scene.waypoints, spacing=0.10)
        n_path = len(path_cov)
        disc_max = max(0.55, float(cfg.sensing_range - cfg.distance_buffer - cfg.lookahead - 0.16))
        radii = [r for r in (0.45, 0.70, 0.95, 1.25, 1.55, 1.85) if r <= disc_max]
        if not radii:
            radii = [0.50 * disc_max]
        angles = np.linspace(0.0, 2.0 * math.pi, 16, endpoint=False)
        min_wall = max(0.34, float(cfg.body_radius + cfg.obstacle_buffer + 0.16))
        min_los = float(cfg.los_margin + cfg.clearance_buffer + cfg.lookahead + 0.05)
        xmin, xmax, ymin, ymax = map(float, scene.bounds)

        for min_sep in (0.72, 0.52, 0.38):
            if len(placed) >= n_target:
                break
            anchor_indices = np.linspace(
                max(2, int(0.08 * n_path)),
                max(3, int(0.92 * n_path)),
                max(extra_needed * 6, 24),
            ).astype(int)
            for a_idx in anchor_indices:
                if len(placed) >= n_target:
                    break
                anchor = path_cov[int(np.clip(a_idx, 0, n_path - 1))]
                found_here = False
                for rad in radii:
                    if found_here:
                        break
                    for ang in angles:
                        cand = anchor + rad * np.array([math.cos(float(ang)), math.sin(float(ang))], dtype=float)
                        if not (xmin + min_wall <= cand[0] <= xmax - min_wall and ymin + min_wall <= cand[1] <= ymax - min_wall):
                            continue
                        if any(float(np.linalg.norm(cand - prev)) < min_sep for prev in placed):
                            continue
                        c_wall = float(gz_world.query_clearance_and_gradient(cand[None, :])[0][0])
                        if c_wall < min_wall:
                            continue
                        seg_pts = anchor[None, :] + np.linspace(0.0, 1.0, 11)[:, None] * (cand - anchor)[None, :]
                        seg_clear = float(np.min(gz_world.query_clearance_and_gradient(seg_pts)[0]))
                        if seg_clear < min_los:
                            continue
                        placed.append(cand)
                        found_here = True
                        break

        # Fallback near leader/existing starts if workspace is extremely tight
        fallback_idx = 0
        while len(placed) < n_target:
            base_pt = placed[fallback_idx % len(placed)]
            ang = 0.785398 * (fallback_idx + 1)
            cand = base_pt + 0.42 * np.array([math.cos(ang), math.sin(ang)], dtype=float)
            placed.append(cand)
            fallback_idx += 1

        new_starts = np.asarray(placed[:n_target], dtype=float)

    return Scene(
        scene.name,
        scene.bounds,
        scene.obstacles.copy() if scene.obstacles is not None else np.zeros((0, 4), dtype=float),
        scene.waypoints.copy(),
        new_starts,
        return_waypoints=scene.return_waypoints.copy() if scene.return_waypoints is not None else None,
        occupancy=scene.occupancy,
        map_resolution=scene.map_resolution,
        map_origin=scene.map_origin,
        signed_clearance=scene.signed_clearance,
    )


def build_benchmark_scene_and_config(
    scene_name: str,
    control_dt: float = 0.05,
    controller_mode: str = "refined",
    fast_world: bool = False,
    num_robots: int = 0,
) -> Tuple[Scene, UnifiedGazeboWorldScene, Config, Path]:
    """Return (leader_offline_scene, gazebo_groundtruth_scene, cfg, world_sdf_path)."""
    scene, gz_world, cfg, world_path = _build_benchmark_scene_and_config_raw(
        scene_name=scene_name,
        control_dt=control_dt,
        controller_mode=controller_mode,
        fast_world=fast_world,
    )
    if int(num_robots) > 0:
        scene = _adjust_scene_robot_count(scene, gz_world, cfg, int(num_robots))
    return scene, gz_world, cfg, world_path


def _build_benchmark_scene_and_config_raw(
    scene_name: str,
    control_dt: float = 0.05,
    controller_mode: str = "refined",
    fast_world: bool = False,
) -> Tuple[Scene, UnifiedGazeboWorldScene, Config, Path]:
    """Return (leader_offline_scene, gazebo_groundtruth_scene, cfg, world_sdf_path)."""
    world_map = ensure_public_room_world_files()
    if scene_name not in world_map:
        raise ValueError(
            f"Unknown scene '{scene_name}'. Supported room scenes: {list(world_map.keys())}"
        )

    normal_w, fast_w = world_map[scene_name]
    world_path = fast_w if (fast_world and fast_w.exists()) else normal_w
    cfg: Config = RefinedConfig() if controller_mode == "refined" else Config()
    cfg.dt = float(control_dt)

    if scene_name == "office":
        hunter_dir = Path("/home/c216/hunter_ws/src/CURE1/cure_planner/worlds")
        scene = office_retrieval_scene(hunter_dir) if (hunter_dir / "office.yaml").exists() else office_retrieval_scene()
        gz_world = UnifiedGazeboWorldScene(normal_w, scene.bounds, grid_resolution=0.05)
        cfg.sensing_range = 2.80
        cfg.switch_range = 1.55
        cfg.max_speed = 0.84
        cfg.leader_speed = 0.54
        cfg.path_lookahead_points = 14
        cfg.path_progress_search_points = 28
        cfg.coverage_horizon = 250.0
        cfg.total_horizon = 380.0 if controller_mode == "refined" else 430.0
        cfg.clearance_buffer = 0.024
        cfg.obstacle_buffer = 0.046
        cfg.collision_buffer = 0.042
        _apply_gazebo_rigid_body_a3_buffers(cfg, controller_mode, is_room=True)
        return scene, gz_world, cfg, world_path

    if scene_name == "obstacles":
        scene = obstacle_retrieval_scene()
        gz_world = UnifiedGazeboWorldScene(normal_w, scene.bounds, grid_resolution=0.03)
        cfg.coverage_horizon = 46.0
        cfg.total_horizon = 105.0
        _apply_gazebo_rigid_body_a3_buffers(cfg, controller_mode, is_room=False)
        return scene, gz_world, cfg, world_path

    if scene_name == "open":
        scene = open_retrieval_scene()
        gz_world = UnifiedGazeboWorldScene(normal_w, scene.bounds, grid_resolution=0.04)
        cfg.coverage_horizon = 45.0
        cfg.total_horizon = 95.0
        _apply_gazebo_rigid_body_a3_buffers(cfg, controller_mode, is_room=False)
        return scene, gz_world, cfg, world_path

    if scene_name == "willowgarage_west":
        bounds = (-21.0, 39.8, -21.6, 25.6)
        gz_world = UnifiedGazeboWorldScene(normal_w, bounds, grid_resolution=0.05)
        follower_starts = [
            (-16.6, -3.4),
            (-16.6, 0.3),
            (-16.6, 4.6),
            (-16.3, 8.9),
            (-16.5, 16.5),
            (-6.5, 11.0),
            (-6.0, -1.5),
        ]
        patrol_anchors = [
            (-10.2, -16.5),
            (-13.1, -6.5),
            (-15.5, -3.2),
            (-13.1, -2.0),
            (-11.8, 0.2),
            (-7.2, -1.2),
            (-11.8, 0.2),
            (-15.5, 0.4),
            (-13.1, 2.0),
            (-15.5, 5.2),
            (-13.1, 6.5),
            (-15.5, 8.6),
            (-13.1, 13.5),
            (-15.5, 15.6),
            (-13.1, 18.0),
            (-8.0, 18.2),
            (-7.5, 11.5),
            (-12.8, 8.2),
            (-13.1, -6.5),
        ]
        return_anchors = [
            (-13.1, -5.2),
            (-11.0, -7.2),
            (-10.2, -16.5),
        ]
        scene = _build_medial_room_scene(
            scene_name, gz_world, patrol_anchors, return_anchors, follower_starts,
            safe_corridor_clearance=0.30, min_start_clearance=0.38,
        )
        cfg.sensing_range = 3.00
        cfg.switch_range = 1.65
        cfg.max_speed = 0.86
        cfg.leader_speed = 0.55
        cfg.path_lookahead_points = 14
        cfg.path_progress_search_points = 28
        cfg.coverage_horizon = 280.0
        cfg.total_horizon = 360.0
        cfg.clearance_buffer = 0.024
        cfg.obstacle_buffer = 0.045
        cfg.collision_buffer = 0.042
        _apply_gazebo_rigid_body_a3_buffers(cfg, controller_mode, is_room=True)
        return scene, gz_world, cfg, world_path

    if scene_name == "willowgarage_east":
        bounds = (-21.0, 39.8, -21.6, 25.6)
        gz_world = UnifiedGazeboWorldScene(normal_w, bounds, grid_resolution=0.05)
        follower_starts = [
            (7.5, 14.5),
            (9.2, 22.4),
            (15.8, 22.4),
            (22.6, 22.4),
            (23.5, 14.0),
            (21.5, 1.5),
            (10.0, -9.5),
        ]
        patrol_anchors = [
            (8.5, -14.5),
            (9.5, -8.5),
            (15.0, -10.5),
            (21.0, 1.5),
            (18.5, 8.2),
            (13.2, 8.4),
            (13.2, 19.6),
            (8.8, 16.0),
            (9.2, 19.6),
            (8.8, 21.4),
            (15.8, 20.8),
            (22.8, 21.4),
            (13.2, 19.6),
            (13.2, 15.0),
            (22.2, 14.2),
            (14.5, 15.0),
            (13.2, 8.4),
            (18.5, 8.2),
            (21.0, 1.5),
            (15.0, -10.5),
        ]
        return_anchors = [
            (15.0, -10.5),
            (8.5, -14.5),
        ]
        scene = _build_medial_room_scene(
            scene_name, gz_world, patrol_anchors, return_anchors, follower_starts,
            safe_corridor_clearance=0.30, min_start_clearance=0.38,
        )
        cfg.sensing_range = 3.00
        cfg.switch_range = 1.65
        cfg.max_speed = 0.86
        cfg.leader_speed = 0.55
        cfg.path_lookahead_points = 14
        cfg.path_progress_search_points = 28
        cfg.coverage_horizon = 320.0
        cfg.total_horizon = 400.0
        cfg.clearance_buffer = 0.024
        cfg.obstacle_buffer = 0.045
        cfg.collision_buffer = 0.042
        _apply_gazebo_rigid_body_a3_buffers(cfg, controller_mode, is_room=True)
        return scene, gz_world, cfg, world_path

    if scene_name == "ward_clinic":
        bounds = (-3.5, 46.5, -16.8, 15.8)
        gz_world = UnifiedGazeboWorldScene(normal_w, bounds, grid_resolution=0.05)
        follower_starts = [
            (9.2, 7.2),
            (8.0, -9.2),
            (19.5, 7.8),
            (19.0, -8.5),
            (30.0, 11.2),
            (41.5, -2.5),
            (33.5, -10.5),
        ]
        patrol_anchors = [
            (1.8, 1.8),
            (10.5, 2.5),
            (10.5, 6.2),
            (11.0, 1.5),
            (12.5, -2.5),
            (9.2, -7.2),
            (13.5, 0.5),
            (20.8, 2.5),
            (20.8, 6.5),
            (20.0, 1.0),
            (19.0, -6.5),
            (20.0, 1.5),
            (30.8, 4.5),
            (30.8, 9.5),
            (32.5, 1.5),
            (39.8, -2.0),
            (34.5, -2.0),
            (33.0, -10.2),
            (33.0, 1.5),
            (20.5, 1.8),
        ]
        return_anchors = [
            (20.5, 1.8),
            (10.5, 1.8),
            (1.8, 1.8),
        ]
        scene = _build_medial_room_scene(
            scene_name, gz_world, patrol_anchors, return_anchors, follower_starts,
            safe_corridor_clearance=0.35, min_start_clearance=0.45,
        )
        cfg.sensing_range = 3.00
        cfg.switch_range = 1.65
        cfg.max_speed = 0.88
        cfg.leader_speed = 0.56
        cfg.path_lookahead_points = 14
        cfg.path_progress_search_points = 28
        cfg.coverage_horizon = 340.0
        cfg.total_horizon = 415.0
        cfg.clearance_buffer = 0.024
        cfg.obstacle_buffer = 0.045
        cfg.collision_buffer = 0.042
        _apply_gazebo_rigid_body_a3_buffers(cfg, controller_mode, is_room=True)
        return scene, gz_world, cfg, world_path

    if scene_name == "turtlebot3_house":
        # Exact coordinates in unmodified indoor2.world (<state> turtlebot3_house pose = +2.22046, -3.76250, 0)
        dx_s, dy_s = 2.22046, -3.76250
        bounds = (-7.8 + dx_s, 7.8 + dx_s, -5.6 + dy_s, 5.6 + dy_s)
        gz_world = UnifiedGazeboWorldScene(normal_w, bounds, grid_resolution=0.04)
        follower_starts = [
            (-6.3 + dx_s, 2.6 + dy_s),
            (-6.3 + dx_s, -2.6 + dy_s),
            (1.1 + dx_s, 2.6 + dy_s),
            (6.2 + dx_s, 2.5 + dy_s),
            (4.75 + dx_s, -2.5 + dy_s),
        ]
        patrol_anchors = [
            (-3.2 + dx_s, 1.0 + dy_s),
            (-4.5 + dx_s, 3.3 + dy_s),
            (-6.2 + dx_s, 2.8 + dy_s),
            (-6.2 + dx_s, 0.9 + dy_s),
            (-6.2 + dx_s, -2.0 + dy_s),
            (-6.2 + dx_s, 0.9 + dy_s),
            (-5.8 + dx_s, 3.3 + dy_s),
            (-2.0 + dx_s, 3.6 + dy_s),
            (1.1 + dx_s, 4.5 + dy_s),
            (1.1 + dx_s, 2.9 + dy_s),
            (1.1 + dx_s, 4.5 + dy_s),
            (3.3 + dx_s, 3.5 + dy_s),
            (3.4 + dx_s, 1.5 + dy_s),
            (5.8 + dx_s, 1.6 + dy_s),
            (5.3 + dx_s, -0.2 + dy_s),
            (4.95 + dx_s, -1.75 + dy_s),
            (5.5 + dx_s, 1.5 + dy_s),
            (3.4 + dx_s, 1.5 + dy_s),
            (3.3 + dx_s, 3.5 + dy_s),
        ]
        return_anchors = [
            (3.3 + dx_s, 3.5 + dy_s),
            (2.6 + dx_s, 0.5 + dy_s),
            (1.2 + dx_s, 0.35 + dy_s),
            (-3.2 + dx_s, 1.0 + dy_s),
        ]
        scene = _build_medial_room_scene(
            scene_name, gz_world, patrol_anchors, return_anchors, follower_starts,
            safe_corridor_clearance=0.25, min_start_clearance=0.32,
        )
        cfg.sensing_range = 2.70
        cfg.switch_range = 1.48
        cfg.max_speed = 0.76
        cfg.leader_speed = 0.48
        cfg.path_lookahead_points = 14
        cfg.path_progress_search_points = 28
        cfg.coverage_horizon = 175.0
        cfg.total_horizon = 245.0
        cfg.clearance_buffer = 0.022
        cfg.obstacle_buffer = 0.040
        cfg.collision_buffer = 0.038
        _apply_gazebo_rigid_body_a3_buffers(cfg, controller_mode, is_room=True)
        return scene, gz_world, cfg, world_path

    if scene_name == "aws_hospital":
        # Official AWS RoboMaker Multi-Room Hospital (25 x 56 m, 8 robots across Central Lobby & 7 Patient Wards)
        bounds = (-13.2, 13.2, -35.5, 21.5)
        gz_world = UnifiedGazeboWorldScene(normal_w, bounds, grid_resolution=0.05)
        follower_starts = [
            (-8.5, 14.5),    # North-West Patient Ward 1
            (8.5, 14.5),     # North-East Patient Ward 2
            (-8.8, 6.0),     # Mid-West Examination Room 3
            (8.8, 6.0),      # Mid-East Examination Room 4
            (-8.8, -7.5),    # South-West Patient Ward 5
            (8.8, -7.5),     # South-East Patient Ward 6
            (0.0, -17.5),    # South Central ICU / Corridor Hall 7
        ]
        patrol_anchors = [
            (0.0, 9.5),      # North Reception Lobby Base (in front of Nurses Station)
            (-5.8, 11.2),
            (-7.8, 14.2),    # Visit NW Ward 1
            (-5.8, 11.2),
            (-5.8, 6.0),
            (-8.0, 6.0),     # Visit Mid-West Room 3
            (-5.8, 6.0),
            (-5.8, -7.5),
            (-8.0, -7.5),    # Visit SW Ward 5
            (-5.8, -15.5),
            (0.0, -17.0),    # Visit South ICU Hall 7
            (5.8, -15.5),
            (5.8, -7.5),
            (8.0, -7.5),     # Visit SE Ward 6
            (5.8, -7.5),
            (5.8, 6.0),
            (8.0, 6.0),      # Visit Mid-East Room 4
            (5.8, 11.2),
            (7.8, 14.2),     # Visit NE Ward 2
            (5.8, 11.2),
        ]
        return_anchors = [
            (5.8, 11.2),
            (0.0, 9.5),
        ]
        scene = _build_medial_room_scene(
            scene_name, gz_world, patrol_anchors, return_anchors, follower_starts,
            safe_corridor_clearance=0.28, min_start_clearance=0.38,
        )
        cfg.sensing_range = 3.00
        cfg.switch_range = 1.65
        cfg.max_speed = 0.86
        cfg.leader_speed = 0.55
        cfg.path_lookahead_points = 14
        cfg.path_progress_search_points = 28
        cfg.coverage_horizon = 300.0
        cfg.total_horizon = 380.0
        cfg.clearance_buffer = 0.024
        cfg.obstacle_buffer = 0.045
        cfg.collision_buffer = 0.042
        _apply_gazebo_rigid_body_a3_buffers(cfg, controller_mode, is_room=True)
        return scene, gz_world, cfg, world_path

    if scene_name == "robocup_indoor":
        bounds = (-0.3, 10.5, -4.3, 4.4)
        gz_world = UnifiedGazeboWorldScene(normal_w, bounds, grid_resolution=0.035)
        follower_starts = [
            (1.3, 2.8),
            (6.8, 3.0),
            (9.35, 1.1),
            (9.35, -1.4),
            (7.0, -2.8),
        ]
        patrol_anchors = [
            (1.4, -2.8),
            (1.8, 2.4),
            (6.4, 2.0),
            (7.2, 3.1),
            (9.4, 3.1),
            (9.35, 1.2),
            (9.35, -1.2),
            (9.35, 1.5),
            (9.4, 3.1),
            (7.2, 2.2),
            (7.1, -2.5),
            (4.2, -2.2),
        ]
        return_anchors = [
            (4.2, -2.2),
            (1.4, -2.8),
        ]
        scene = _build_medial_room_scene(
            scene_name, gz_world, patrol_anchors, return_anchors, follower_starts,
            safe_corridor_clearance=0.20, min_start_clearance=0.25,
        )
        cfg.sensing_range = 2.30
        cfg.switch_range = 1.25
        cfg.max_speed = 0.68
        cfg.leader_speed = 0.44
        cfg.path_lookahead_points = 14
        cfg.path_progress_search_points = 28
        cfg.coverage_horizon = 95.0
        cfg.total_horizon = 145.0
        cfg.clearance_buffer = 0.020
        cfg.obstacle_buffer = 0.038
        cfg.collision_buffer = 0.036
        _apply_gazebo_rigid_body_a3_buffers(cfg, controller_mode, is_room=True)
        return scene, gz_world, cfg, world_path

    if scene_name in ("forest", "forest_thin"):
        # Authentic CMU 342-tree 3-D oak + pine woodland (active mixed-tree glade x in [-8, 62], y in [-40, 32])
        # Uses zero-winding retracing return route so 8-robot zero-comm chain never ties a closed k>=4 cycle around interior trunks.
        bounds = (-8.0, 62.0, -40.0, 32.0)
        gz_world = UnifiedGazeboWorldScene(normal_w, bounds, grid_resolution=0.07)
        follower_starts = [
            (21.0, -18.5),
            (34.5, -22.5),
            (42.2, -16.0),
            (45.5, -1.5),
            (36.0, 9.5),
            (23.5, 14.5),
            (16.5, -1.5),
        ]
        patrol_anchors = [
            (12.5, -10.5),
            (19.5, -16.5),
            (33.0, -20.5),
            (43.0, -14.5),
            (44.0, -2.0),
            (36.5, 8.0),
            (24.5, 13.0),
            (17.5, 0.8),
            (15.8, -1.2),
        ]
        return_anchors = list(reversed(patrol_anchors))
        scene = _build_medial_room_scene(
            scene_name, gz_world, patrol_anchors, return_anchors, follower_starts,
            safe_corridor_clearance=0.45, min_start_clearance=0.55,
        )
        cfg.sensing_range = 3.20
        cfg.switch_range = 1.75
        cfg.max_speed = 0.88
        cfg.leader_speed = 0.58
        cfg.path_lookahead_points = 14
        cfg.path_progress_search_points = 28
        cfg.coverage_horizon = 210.0
        cfg.total_horizon = 380.0
        cfg.clearance_buffer = 0.024
        cfg.obstacle_buffer = 0.048
        cfg.collision_buffer = 0.045
        _apply_gazebo_rigid_body_a3_buffers(cfg, controller_mode, is_room=True)
        return scene, gz_world, cfg, world_path

    if scene_name == "barn_mid":
        # UT Austin ICRA BARN 245-cylinder dense obstacle field (4.5 x 9.6 m, 7 robots)
        # Tree-homotopy (zero winding number around interior cylinder clusters) prevents non-contractible C_4 lasso snags.
        bounds = (-4.8, 0.3, -0.5, 10.2)
        gz_world = UnifiedGazeboWorldScene(normal_w, bounds, grid_resolution=0.025)
        follower_starts = [
            (-3.55, 5.20),
            (-1.05, 5.10),
            (-3.35, 6.85),
            (-2.00, 7.05),
            (-3.25, 8.85),
            (-0.95, 8.65),
        ]
        patrol_anchors = [
            (-2.25, 2.20),
            (-3.35, 5.00),
            (-3.25, 6.80),
            (-3.20, 8.70),
            (-3.25, 6.80),
            (-3.35, 4.90),
            (-2.10, 4.70),
            (-1.85, 6.85),
            (-1.10, 8.50),
            (-1.15, 5.00),
        ]
        return_anchors = [
            (-1.15, 5.00),
            (-2.25, 2.20),
        ]
        scene = _build_medial_room_scene(
            scene_name, gz_world, patrol_anchors, return_anchors, follower_starts,
            safe_corridor_clearance=0.22, min_start_clearance=0.25,
        )
        cfg.sensing_range = 2.25
        cfg.switch_range = 1.22
        cfg.max_speed = 0.68
        cfg.leader_speed = 0.44
        cfg.path_lookahead_points = 14
        cfg.path_progress_search_points = 28
        cfg.coverage_horizon = 95.0
        cfg.total_horizon = 145.0
        cfg.clearance_buffer = 0.020
        cfg.obstacle_buffer = 0.036
        cfg.collision_buffer = 0.035
        _apply_gazebo_rigid_body_a3_buffers(cfg, controller_mode, is_room=False)
        return scene, gz_world, cfg, world_path

    if scene_name == "ego_swarm_8":
        # ZJU FAST-Lab EGO-Swarm cylindrical pillar forest (20 x 20 m, 8 robots)
        # Zero-winding retracing return route avoids encircling the 12 interior cylindrical pillars in a closed loop.
        bounds = (-10.3, 10.3, -10.3, 10.3)
        gz_world = UnifiedGazeboWorldScene(normal_w, bounds, grid_resolution=0.04)
        follower_starts = [
            (-3.1, 6.5),
            (1.5, 8.2),
            (7.9, 7.2),
            (8.1, 0.2),
            (7.9, -7.2),
            (1.2, -8.2),
            (-3.0, -5.2),
        ]
        patrol_anchors = [
            (-3.4, 0.5),
            (-2.9, 5.8),
            (1.4, 7.4),
            (7.3, 6.6),
            (5.0, 3.5),
            (7.5, 0.2),
            (7.3, -6.6),
            (1.2, -7.4),
            (-2.8, -4.6),
        ]
        return_anchors = list(reversed(patrol_anchors))
        scene = _build_medial_room_scene(
            scene_name, gz_world, patrol_anchors, return_anchors, follower_starts,
            safe_corridor_clearance=0.35, min_start_clearance=0.45,
        )
        cfg.sensing_range = 2.85
        cfg.switch_range = 1.58
        cfg.max_speed = 0.85
        cfg.leader_speed = 0.56
        cfg.path_lookahead_points = 14
        cfg.path_progress_search_points = 28
        cfg.coverage_horizon = 155.0
        cfg.total_horizon = 290.0
        cfg.clearance_buffer = 0.022
        cfg.obstacle_buffer = 0.042
        cfg.collision_buffer = 0.040
        _apply_gazebo_rigid_body_a3_buffers(cfg, controller_mode, is_room=True)
        return scene, gz_world, cfg, world_path

    raise ValueError(f"Unhandled scene_name: {scene_name}")
