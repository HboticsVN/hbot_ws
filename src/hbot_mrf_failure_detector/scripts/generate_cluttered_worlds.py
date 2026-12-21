#!/usr/bin/env python3
"""Generate cluttered Gazebo SDF worlds from hbot_house.world without modifying the submodule.

Places unmapped static obstacles (boxes & cylinders) inside rooms while asserting a hard
collision-free clearance (>= 0.38 m from obstacle bounding circle to every patrol segment).
"""

import json
import math
import os
import xml.etree.ElementTree as ET
from typing import Dict, List, Tuple

import numpy as np


# Exact patrol route from house_patrol_driver.py (including spawn (-1.0, -4.5))
SPAWN_XY = (-1.00, -4.50)
WAYPOINTS = [
    (-1.00, -6.50),
    (-1.50, -4.50),
    (-1.50, -2.00),
    ( 1.80, -2.00),
    ( 1.80, -4.50),
    ( 4.50, -4.80),
    ( 6.55, -4.80),
    ( 6.55, -2.20),
    ( 4.20, -2.20),
    ( 6.55, -2.20),
    ( 6.55, -6.50),
    ( 4.50, -6.50),
    ( 4.50, -5.20),
    ( 1.50, -5.20),
    ( 1.50, -6.50),
    ( 1.50, -4.50),
    (-1.00, -4.50),
]

MIN_CLEARANCE_M = 0.38  # Robot circumscribed radius ~0.15 m -> >= 0.23 m extra margin


def point_to_segment_dist(px: float, py: float, ax: float, ay: float, bx: float, by: float) -> float:
    vx, vy = bx - ax, by - ay
    wx, wy = px - ax, py - ay
    c1 = vx * wx + vy * wy
    if c1 <= 0.0:
        return math.hypot(px - ax, py - ay)
    c2 = vx * vx + vy * vy
    if c2 <= c1:
        return math.hypot(px - bx, py - by)
    t = c1 / c2
    return math.hypot(px - (ax + t * vx), py - (ay + t * vy))


def min_dist_to_patrol(cx: float, cy: float) -> float:
    pts = [SPAWN_XY] + WAYPOINTS
    best = float("inf")
    for i in range(len(pts) - 1):
        d = point_to_segment_dist(cx, cy, pts[i][0], pts[i][1], pts[i + 1][0], pts[i + 1][1])
        if d < best:
            best = d
    return best


def obs_bounding_radius(obs: Dict) -> float:
    if obs["type"] == "box":
        return 0.5 * math.hypot(obs["sx"], obs["sy"])
    return obs["r"]


def make_sdf_model(obs: Dict) -> ET.Element:
    model = ET.Element("model", {"name": obs["name"]})
    static = ET.SubElement(model, "static")
    static.text = "1"
    pose = ET.SubElement(model, "pose")
    z = 0.5 * obs["h"]
    yaw = obs.get("yaw", 0.0)
    pose.text = f"{obs['x']:.3f} {obs['y']:.3f} {z:.3f} 0 0 {yaw:.3f}"

    link = ET.SubElement(model, "link", {"name": "link"})
    for tag in ("collision", "visual"):
        elem = ET.SubElement(link, tag, {"name": tag})
        geom = ET.SubElement(elem, "geometry")
        if obs["type"] == "box":
            box = ET.SubElement(geom, "box")
            sz = ET.SubElement(box, "size")
            sz.text = f"{obs['sx']:.3f} {obs['sy']:.3f} {obs['h']:.3f}"
        else:
            cyl = ET.SubElement(geom, "cylinder")
            r = ET.SubElement(cyl, "radius")
            r.text = f"{obs['r']:.3f}"
            ln = ET.SubElement(cyl, "length")
            ln.text = f"{obs['h']:.3f}"
        if tag == "visual":
            mat = ET.SubElement(elem, "material")
            amb = ET.SubElement(mat, "ambient")
            diff = ET.SubElement(mat, "diffuse")
            if obs["type"] == "box":
                amb.text = "0.65 0.35 0.15 1"
                diff.text = "0.75 0.42 0.18 1"
            else:
                amb.text = "0.18 0.45 0.72 1"
                diff.text = "0.22 0.55 0.85 1"
    return model


# Hand-crafted room-distributed unmapped obstacles verified by hard clearance assertions
# Walls: X in [-2.74, 7.11], Y in [-7.90, -0.71]
# Wall_6: x=2.925, y in [-4.10, -0.60]; Wall_7: y=-4.027, x in [2.85, 6.10]; Wall_9: x=0.504, y in [-7.91, -4.91]
# Existing unit_cylinder: (2.879, -6.447), r=0.50
MODERATE_OBSTACLES: List[Dict] = [
    # West room (around spawn & SW corner)
    {"name": "clutter_box_w1", "type": "box", "x": -0.25, "y": -5.65, "sx": 0.45, "sy": 0.55, "h": 1.2, "yaw": 0.1},
    {"name": "clutter_cyl_w2", "type": "cylinder", "x": -2.15, "y": -3.15, "r": 0.22, "h": 1.4},
    {"name": "clutter_box_w3", "type": "box", "x": -0.35, "y": -7.30, "sx": 0.55, "sy": 0.38, "h": 1.0, "yaw": 0.0},
    # North-West / Central hall
    {"name": "clutter_box_nw1", "type": "box", "x": 0.25, "y": -3.20, "sx": 0.55, "sy": 0.45, "h": 1.1, "yaw": 0.2},
    {"name": "clutter_cyl_nw2", "type": "cylinder", "x": 2.20, "y": -1.25, "r": 0.22, "h": 1.4},
    {"name": "clutter_box_nw3", "type": "box", "x": 0.15, "y": -1.20, "sx": 0.50, "sy": 0.35, "h": 1.0, "yaw": 0.0},
    # North-East room (inside Wall_6/Wall_7)
    {"name": "clutter_box_ne1", "type": "box", "x": 3.65, "y": -3.25, "sx": 0.50, "sy": 0.50, "h": 1.2, "yaw": 0.3},
    {"name": "clutter_cyl_ne2", "type": "cylinder", "x": 5.35, "y": -1.40, "r": 0.24, "h": 1.4},
    # South-East / South-Central room
    {"name": "clutter_box_se1", "type": "box", "x": 5.55, "y": -5.65, "sx": 0.50, "sy": 0.40, "h": 1.1, "yaw": 0.0},
    {"name": "clutter_cyl_se2", "type": "cylinder", "x": 5.50, "y": -7.35, "r": 0.23, "h": 1.4},
    {"name": "clutter_box_sc1", "type": "box", "x": 2.85, "y": -7.38, "sx": 0.55, "sy": 0.32, "h": 1.0, "yaw": 0.0},
]

# Heavy clutter adds 12 more obstacles closer to viewlines (still >= 0.38 m clearance from patrol)
HEAVY_EXTRA_OBSTACLES: List[Dict] = [
    # West room
    {"name": "clutter_cyl_w4", "type": "cylinder", "x": -0.25, "y": -6.55, "r": 0.20, "h": 1.3},
    {"name": "clutter_box_w5", "type": "box", "x": -2.15, "y": -6.95, "sx": 0.45, "sy": 0.55, "h": 1.2, "yaw": 0.0},
    {"name": "clutter_cyl_w6", "type": "cylinder", "x": -2.15, "y": -5.20, "r": 0.20, "h": 1.4},
    # NW / Central hall
    {"name": "clutter_cyl_nw4", "type": "cylinder", "x": -0.75, "y": -3.15, "r": 0.22, "h": 1.4},
    {"name": "clutter_box_nw5", "type": "box", "x": 0.90, "y": -3.20, "sx": 0.42, "sy": 0.42, "h": 1.3, "yaw": 0.15},
    {"name": "clutter_cyl_nw6", "type": "cylinder", "x": 1.15, "y": -1.25, "r": 0.20, "h": 1.4},
    # NE room
    {"name": "clutter_box_ne3", "type": "box", "x": 3.65, "y": -1.40, "sx": 0.55, "sy": 0.40, "h": 1.1, "yaw": 0.0},
    {"name": "clutter_cyl_ne4", "type": "cylinder", "x": 5.35, "y": -3.20, "r": 0.24, "h": 1.3},
    {"name": "clutter_box_ne5", "type": "box", "x": 4.45, "y": -3.15, "sx": 0.42, "sy": 0.42, "h": 1.2, "yaw": 0.4},
    # SE / SC room
    {"name": "clutter_cyl_se3", "type": "cylinder", "x": 3.70, "y": -5.85, "r": 0.20, "h": 1.4},
    {"name": "clutter_box_se4", "type": "box", "x": 2.05, "y": -7.30, "sx": 0.40, "sy": 0.40, "h": 1.2, "yaw": 0.0},
    {"name": "clutter_cyl_se5", "type": "cylinder", "x": -1.60, "y": -1.28, "r": 0.20, "h": 1.3},
    {"name": "clutter_box_se6", "type": "box", "x": 4.10, "y": -7.35, "sx": 0.48, "sy": 0.32, "h": 1.1, "yaw": 0.0},
    {"name": "clutter_cyl_se7", "type": "cylinder", "x": 2.25, "y": -5.85, "r": 0.18, "h": 1.3},
    {"name": "clutter_box_w7", "type": "box", "x": -0.20, "y": -3.65, "sx": 0.40, "sy": 0.40, "h": 1.2, "yaw": 0.2},
    # South wall near doorway / west corner
    {"name": "clutter_box_w8", "type": "box", "x": -1.80, "y": -7.35, "sx": 0.46, "sy": 0.32, "h": 1.1, "yaw": 0.0},
]


def validate_obstacles(label: str, obstacles: List[Dict]) -> None:
    print(f"=== Validating {label} ({len(obstacles)} obstacles) ===")
    min_clr = float("inf")
    errs = []
    for obs in obstacles:
        rb = obs_bounding_radius(obs)
        if not (-2.60 <= obs["x"] - rb and obs["x"] + rb <= 7.00 and
                -7.75 <= obs["y"] - rb and obs["y"] + rb <= -0.82):
            errs.append(f"WALL {obs['name']} ({obs['x']}, {obs['y']}) r={rb:.3f}")
        d_patrol = min_dist_to_patrol(obs["x"], obs["y"])
        clr = d_patrol - rb
        min_clr = min(min_clr, clr)
        if clr < MIN_CLEARANCE_M:
            errs.append(f"CLR  {obs['name']} ({obs['x']:.2f}, {obs['y']:.2f}) clr={clr:.3f}m (d={d_patrol:.3f}, r={rb:.3f})")
        d_cyl = math.hypot(obs["x"] - 2.879, obs["y"] + 6.447) - (rb + 0.50)
        if d_cyl < 0.05:
            errs.append(f"CYL  {obs['name']} gap={d_cyl:.3f}m")
    if errs:
        raise RuntimeError("\n  " + "\n  ".join(errs))
    print(f"  OK! All {len(obstacles)} obstacles clear (min patrol clearance = {min_clr:.3f} m)")


def write_cluttered_world(base_world: str, out_path: str, obstacles: List[Dict]) -> None:
    tree = ET.parse(base_world)
    root = tree.getroot()
    world = root.find("world")
    if world is None:
        raise RuntimeError(f"No <world> in {base_world}")
    for obs in obstacles:
        world.append(make_sdf_model(obs))
    ET.indent(tree, space="  ")
    tree.write(out_path, encoding="utf-8", xml_declaration=False)
    print(f"  Wrote {out_path}")


def main() -> None:
    base_world = "src/hbot_simulation/worlds/hbot_house.world"
    out_dir = "src/hbot_mrf_failure_detector/worlds"
    os.makedirs(out_dir, exist_ok=True)

    moderate = MODERATE_OBSTACLES
    heavy = MODERATE_OBSTACLES + HEAVY_EXTRA_OBSTACLES

    # Adjust any obstacle that fails strict clearance before writing
    validate_obstacles("moderate", moderate)
    validate_obstacles("heavy", heavy)

    write_cluttered_world(base_world, os.path.join(out_dir, "hbot_house_clutter_moderate.world"), moderate)
    write_cluttered_world(base_world, os.path.join(out_dir, "hbot_house_clutter_heavy.world"), heavy)

    meta_path = os.path.join(out_dir, "clutter_obstacles.json")
    with open(meta_path, "w", encoding="utf-8") as f:
        json.dump({"moderate": moderate, "heavy": heavy}, f, indent=2)
    print(f"  Wrote {meta_path}")


if __name__ == "__main__":
    main()
