#!/usr/bin/env python3
"""Rasterize Gazebo SDF hbot_house.world into an exact ground-truth occupancy grid.

Produces a 0.05 m/px PGM (P5) map aligned identically to the Gazebo `world` frame
(T_map<-world = I), intersecting collisions at the HBOT LiDAR scan plane (z = 0.1368 m).
"""

import argparse
import math
import os
import xml.etree.ElementTree as ET
from typing import List, Tuple

import numpy as np


def parse_pose(text: str) -> Tuple[float, float, float, float, float, float]:
    vals = [float(v) for v in text.strip().split()]
    vals.extend([0.0] * (6 - len(vals)))
    return tuple(vals[:6])


def rot_z(yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)


def pose_to_matrix(pose: Tuple[float, float, float, float, float, float]) -> np.ndarray:
    x, y, z, roll, pitch, yaw = pose
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)

    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]], dtype=np.float64)
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]], dtype=np.float64)
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]], dtype=np.float64)

    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = rz @ ry @ rx
    T[:3, 3] = [x, y, z]
    return T


def get_pose(elem: ET.Element) -> Tuple[float, float, float, float, float, float]:
    p = elem.find("pose")
    if p is None or p.text is None or not p.text.strip():
        return (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    return parse_pose(p.text)


def write_pgm(path: str, img: np.ndarray) -> None:
    h, w = img.shape
    with open(path, "wb") as f:
        header = f"P5\n{w} {h}\n255\n".encode("ascii")
        f.write(header)
        f.write(img.astype(np.uint8).tobytes())


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate exact GT map from hbot_house.world")
    parser.add_argument(
        "--world",
        default="src/hbot_simulation/worlds/hbot_house.world",
        help="Path to Gazebo SDF world file",
    )
    parser.add_argument(
        "--out-dir",
        default="src/hbot_mrf_failure_detector/maps",
        help="Output directory for PGM and YAML map files",
    )
    parser.add_argument("--resolution", type=float, default=0.05, help="Map resolution (m/px)")
    parser.add_argument("--scan-z", type=float, default=0.1368, help="LiDAR scan plane Z (m)")
    parser.add_argument("--xmin", type=float, default=-3.5)
    parser.add_argument("--xmax", type=float, default=7.8)
    parser.add_argument("--ymin", type=float, default=-8.5)
    parser.add_argument("--ymax", type=float, default=0.0)
    args = parser.parse_args()

    tree = ET.parse(args.world)
    root = tree.getroot()
    world = root.find("world")
    if world is None:
        raise RuntimeError(f"No <world> element found in {args.world}")

    res = args.resolution
    width = int(round((args.xmax - args.xmin) / res))
    height = int(round((args.ymax - args.ymin) / res))

    # Grid coordinates (gy=0 -> ymin, gx=0 -> xmin)
    xs = args.xmin + (np.arange(width) + 0.5) * res
    ys = args.ymin + (np.arange(height) + 0.5) * res
    gx, gy = np.meshgrid(xs, ys)
    occ = np.zeros((height, width), dtype=bool)

    boxes_used: List[str] = []
    boxes_skipped: List[str] = []
    cyls_used: List[str] = []

    for model in world.findall("model"):
        mname = model.attrib.get("name", "")
        if mname == "ground_plane":
            continue
        T_model = pose_to_matrix(get_pose(model))
        for link in model.findall("link"):
            lname = link.attrib.get("name", "")
            T_link = T_model @ pose_to_matrix(get_pose(link))
            for col in link.findall("collision"):
                cname = col.attrib.get("name", "")
                T_col = T_link @ pose_to_matrix(get_pose(col))
                geom = col.find("geometry")
                if geom is None:
                    continue

                box = geom.find("box")
                if box is not None:
                    size_el = box.find("size")
                    if size_el is None or size_el.text is None:
                        continue
                    sx, sy, sz = [float(v) for v in size_el.text.strip().split()]
                    zc = T_col[2, 3]
                    z_min = zc - 0.5 * sz
                    z_max = zc + 0.5 * sz
                    if not (z_min <= args.scan_z <= z_max):
                        boxes_skipped.append(f"{mname}/{lname}/{cname} z=[{z_min:.2f},{z_max:.2f}]")
                        continue
                    # World-to-local inverse transform for 2D planar box check
                    T_inv = np.linalg.inv(T_col)
                    lx = T_inv[0, 0] * gx + T_inv[0, 1] * gy + T_inv[0, 2] * args.scan_z + T_inv[0, 3]
                    ly = T_inv[1, 0] * gx + T_inv[1, 1] * gy + T_inv[1, 2] * args.scan_z + T_inv[1, 3]
                    mask = (np.abs(lx) <= 0.5 * sx) & (np.abs(ly) <= 0.5 * sy)
                    # Also handle ultra-thin boxes or edge grazing with a slight boundary mark
                    occ |= mask
                    boxes_used.append(
                        f"{mname}/{lname}/{cname} center=({T_col[0,3]:.3f},{T_col[1,3]:.3f},{zc:.3f}) "
                        f"size=({sx:.3f},{sy:.3f},{sz:.3f}) px={int(mask.sum())}"
                    )

                cyl = geom.find("cylinder")
                if cyl is not None:
                    rad_el = cyl.find("radius")
                    len_el = cyl.find("length")
                    if rad_el is None or len_el is None:
                        continue
                    rad = float(rad_el.text.strip())
                    length = float(len_el.text.strip())
                    zc = T_col[2, 3]
                    z_min = zc - 0.5 * length
                    z_max = zc + 0.5 * length
                    if not (z_min <= args.scan_z <= z_max):
                        continue
                    cx, cy = T_col[0, 3], T_col[1, 3]
                    mask = ((gx - cx) ** 2 + (gy - cy) ** 2) <= rad ** 2
                    occ |= mask
                    cyls_used.append(
                        f"{mname}/{lname}/{cname} center=({cx:.3f},{cy:.3f},{zc:.3f}) r={rad:.3f} px={int(mask.sum())}"
                    )

    # Convert to PGM convention: row 0 = ymax, row height-1 = ymin
    # 0 = occupied (black), 254 = free (white)
    grid = np.where(occ, 0, 254).astype(np.uint8)
    pgm = np.flipud(grid)

    os.makedirs(args.out_dir, exist_ok=True)
    pgm_path = os.path.join(args.out_dir, "hbot_house_gt_map.pgm")
    yaml_path = os.path.join(args.out_dir, "hbot_house_gt_map.yaml")

    write_pgm(pgm_path, pgm)
    with open(yaml_path, "w", encoding="utf-8") as f:
        f.write(
            "image: hbot_house_gt_map.pgm\n"
            "mode: trinary\n"
            f"resolution: {res}\n"
            f"origin: [{args.xmin}, {args.ymin}, 0.0]\n"
            "negate: 0\n"
            "occupied_thresh: 0.65\n"
            "free_thresh: 0.25\n"
        )

    oy, ox = np.where(occ)
    wx = args.xmin + (ox + 0.5) * res
    wy = args.ymin + (oy + 0.5) * res
    print(f"Saved {pgm_path} ({width}x{height}, res={res} m/px)")
    print(f"Saved {yaml_path}")
    print(f"Occupied pixels: {int(occ.sum())}")
    print(f"Occupied X range: [{wx.min():.3f}, {wx.max():.3f}]")
    print(f"Occupied Y range: [{wy.min():.3f}, {wy.max():.3f}]")
    print(f"Boxes rasterized ({len(boxes_used)}):")
    for b in boxes_used:
        print(f"  + {b}")
    print(f"Boxes skipped ({len(boxes_skipped)}):")
    for b in boxes_skipped:
        print(f"  - {b}")
    print(f"Cylinders rasterized ({len(cyls_used)}):")
    for c in cyls_used:
        print(f"  + {c}")


if __name__ == "__main__":
    main()
