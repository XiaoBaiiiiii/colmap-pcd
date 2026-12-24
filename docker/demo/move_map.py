#!/usr/bin/env python3
"""Same data in another map frame: the result must move with the map.

make  <in.ply> <out.ply> <x> <y> <z> <yaw>       rigidly moved copy of the map (metres, degrees, map axes)
check <model> <reference model> <x> <y> <z> <yaw>  poses of <model> moved back, against <reference model>

Start the mapper on the moved map with --Mapper.init_image_x <x> ... --Mapper.init_image_yaw <yaw>.
"""
import pathlib
import sys

import numpy as np
from scipy.spatial.transform import Rotation

import evaluate


def make(source, target, rot, trans):
    data = pathlib.Path(source).read_bytes()
    start = data.index(b"end_header\n") + 11
    raw = np.frombuffer(data, "<f4", offset=start).reshape(-1, 6).astype(float)
    moved = np.hstack([raw[:, :3] @ rot.T + trans, raw[:, 3:] @ rot.T]).astype("<f4")
    pathlib.Path(target).write_bytes(data[:start] + moved.tobytes())
    print(f"{len(moved)} points moved")


def check(model, reference, rot, trans):
    axes = evaluate.MAP_FROM_CAM
    rot, trans = axes.T @ rot @ axes, axes.T @ trans
    ref = evaluate.read_images(pathlib.Path(reference) / "images.bin")
    back = {name: (rot.T @ r_wc, rot.T @ (centre - trans))
            for name, (r_wc, centre) in evaluate.read_images(pathlib.Path(model) / "images.bin").items()}
    diff = np.array([evaluate.pose_difference(back[name], ref[name]) for name in sorted(set(back) & set(ref))])
    print(f"{len(back)} of {len(ref)} images; position median {np.median(diff[:, 0]):.4f} m, max "
          f"{diff[:, 0].max():.4f} m; rotation median {np.median(diff[:, 1]):.3f} deg, max {diff[:, 1].max():.3f} deg")


if __name__ == "__main__":
    x, y, z, yaw = map(float, sys.argv[4:8])
    turn = Rotation.from_euler("z", yaw, degrees=True).as_matrix()
    {"make": make, "check": check}[sys.argv[1]](sys.argv[2], sys.argv[3], turn, np.array([x, y, z]))
