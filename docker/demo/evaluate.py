#!/usr/bin/env python3
"""Compare a Colmap-PCD model with Table I of the paper, with the LiDAR map and with plain COLMAP.

The result line depends on the pipeline checks (registered images, distance to the map, scale). The pose of the initial
image is printed next to Table I; with --table1-limit it also counts, as in the criterion of docker/REPLICATION_LOG.md.
"""
import argparse
import pathlib
import sqlite3
import struct
import sys

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

# Table I, "Outdoor Dataset1" (Smith Hall): x, y, z [m], roll, pitch, yaw [rad]; x-front, y-left, z-up.
TABLE_I = np.array([-0.0401451, 0.00475659, -0.0773615, 0.0208329, -0.0515374, 0.0264514])
# Map axes (x-front, y-left, z-up) from the tool's internal axes (x-right, y-down, z-front).
MAP_FROM_CAM = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])


def first_id(database):
    """Database id of the alphabetically first image."""
    with sqlite3.connect(f"file:{database}?mode=ro", uri=True) as con:
        rows = con.execute("SELECT name, image_id FROM images").fetchall()
    return min(rows)[1]


def read_images(path):
    """images.bin -> {name: (R_wc, camera centre)} in the tool's axes."""
    data = pathlib.Path(path).read_bytes()
    (count,), pos, out = struct.unpack_from("<Q", data), 8, {}
    for _ in range(count):
        values = struct.unpack_from("<I7dI", data, pos)
        pos += 64
        end = data.index(b"\0", pos)
        name = data[pos:end].decode()
        (n_points,) = struct.unpack_from("<Q", data, end + 1)
        pos = end + 9 + 24 * n_points
        qw, qx, qy, qz = values[1:5]
        r_wc = Rotation.from_quat([qx, qy, qz, qw]).as_matrix().T
        out[name] = (r_wc, -r_wc @ np.array(values[5:8]))
    return out


def read_points(path):
    """points3D.bin -> xyz, mean reprojection error, track length."""
    data = pathlib.Path(path).read_bytes()
    (count,), pos = struct.unpack_from("<Q", data), 8
    out = np.empty((count, 5))
    for i in range(count):
        values = struct.unpack_from("<Q3d3BdQ", data, pos)
        pos += 51 + 8 * values[8]
        out[i] = (*values[1:4], values[7], values[8])
    return out[:, :3], out[:, 3], out[:, 4]


def read_cloud(path):
    """Binary little-endian PLY of six floats -> points and unit normals in the tool's axes."""
    data = pathlib.Path(path).read_bytes()
    start = data.index(b"end_header\n") + 11
    lines = data[:start].decode("latin1").splitlines()
    names = [line.split()[2] for line in lines if line.startswith("property float")]
    if names != ["x", "y", "z", "nx", "ny", "nz"] or "binary_little_endian" not in lines[1]:
        raise ValueError(f"unexpected PLY layout {names}")
    raw = np.frombuffer(data, "<f4", offset=start).reshape(-1, 6).astype(float)
    raw = raw[np.isfinite(raw).all(axis=1) & (np.linalg.norm(raw[:, 3:], axis=1) > 1e-6)]
    points, normals = raw[:, :3] @ MAP_FROM_CAM, raw[:, 3:] @ MAP_FROM_CAM
    return points, normals / np.linalg.norm(normals, axis=1, keepdims=True)


def to_table(pose):
    """Pose in the format of the tool's pose.ply (MainWindow, src/ui/main_window.cc)."""
    r_wc, centre = pose
    ey, ex, ez = Rotation.from_matrix(r_wc).as_euler("YXZ")
    return np.array([centre[2], -centre[0], -centre[1], ez, -ex, -ey])


def from_table(row):
    r_wc = Rotation.from_euler("YXZ", [-row[5], -row[4], row[3]]).as_matrix()
    return r_wc, np.array([-row[1], -row[2], row[0]])


def pose_difference(a, b):
    """Distance [m] and rotation angle [deg] between two poses."""
    angle = Rotation.from_matrix(a[0].T @ b[0]).magnitude()
    return np.linalg.norm(a[1] - b[1]), np.degrees(angle)


def similarity(src, dst):
    """Umeyama: scale, R, t with dst = s R src + t."""
    ms, md = src.mean(axis=0), dst.mean(axis=0)
    u, d, vt = np.linalg.svd((dst - md).T @ (src - ms) / len(src))
    sign = np.diag([1.0, 1.0, np.sign(np.linalg.det(u @ vt))])
    rot = u @ sign @ vt
    scale = np.trace(np.diag(d) @ sign) / ((src - ms) ** 2).sum(axis=1).mean()
    return scale, rot, md - scale * rot @ ms


def plane_distance(points, tree, cloud, normals, reach):
    """Point-to-plane distance to the nearest LiDAR point, for points with one within reach."""
    dist, idx = tree.query(points, distance_upper_bound=reach)
    ok = np.isfinite(dist)
    idx = idx[ok]
    return np.abs(((points[ok] - cloud[idx]) * normals[idx]).sum(axis=1)), ok


def icp_scale(points, start, tree, cloud, normals):
    """Point-to-plane ICP with free scale (7 parameters), Cauchy weights, shrinking reach."""
    scale, rot, trans = start
    for reach in [1.0] * 15 + [0.5] * 15 + [0.25] * 30:
        moved = scale * points @ rot.T + trans
        dist, idx = tree.query(moved, distance_upper_bound=reach)
        ok = np.isfinite(dist)
        p, n = moved[ok], normals[idx[ok]]
        res = ((p - cloud[idx[ok]]) * n).sum(axis=1)
        centre = p.mean(axis=0)
        jac = np.column_stack([np.cross(p - centre, n), n, ((p - centre) * n).sum(axis=1)])
        weight = 1.0 / (1.0 + (res / (0.1 * reach)) ** 2)
        step = np.linalg.solve(jac.T @ (jac * weight[:, None]), -jac.T @ (weight * res))
        turn, grow = Rotation.from_rotvec(step[:3]).as_matrix(), np.exp(step[6])
        trans = grow * turn @ (trans - centre) + centre + step[3:6]
        scale, rot = grow * scale, turn @ rot
    return (scale, rot, trans), np.abs(res), ok.mean()


def write_pose_ply(path, images):
    names = sorted(images)
    head = ["ply", "format ascii 1.0", f"element vertex {len(names)}"]
    head += [f"property float {k}" for k in ("x", "y", "z", "roll", "pitch", "yaw")] + ["end_header"]
    rows = [" ".join(f"{v:.6g}" for v in to_table(images[name])) for name in names]
    pathlib.Path(path).write_text("\n".join(head + rows) + "\n", encoding="ascii")


def report_log(path):
    text = pathlib.Path(path).read_text(encoding="utf-8", errors="replace")
    failed = text.count("Residual and Jacobian evaluation failed")
    print(f"[eval] bundle adjustments {text.count('Termination :')}, "
          f"ended with Failure {text.count('Termination : Failure')}, failed residual evaluations (NaN) {failed}")


def evaluate(args):
    model = pathlib.Path(args.model)
    if not (model / "images.bin").exists():
        print("[eval] no model was written\n[demo] PIPELINE: FAIL")
        return 1
    images = read_images(model / "images.bin")
    xyz, error, track = read_points(model / "points3D.bin")
    write_pose_ply(args.pose_ply, images)
    checks = {}
    print(f"[eval] registered images {len(images)}, 3D points {len(xyz)}, "
          f"mean reprojection error {np.average(error, weights=track):.3f} px")
    report_log(args.log)
    checks[f"registered >= {args.min_images}"] = len(images) >= args.min_images

    first = min(images)
    pose, paper = images[first], from_table(TABLE_I)
    start = (np.eye(3), np.zeros(3))
    dist, angle = pose_difference(pose, paper)
    print(f"[eval] initial image {first}")
    print("[eval]            x[m]     y[m]     z[m]   roll    pitch   yaw [rad]")
    for label, row in (("Table I", TABLE_I), ("ours", to_table(pose))):
        print(f"[eval] {label:8s}" + "".join(f"{v:9.4f}" for v in row))
    print(f"[eval] ours - Table I: {dist:.4f} m, {angle:.3f} deg (start pose 0 - Table I: "
          "{:.4f} m, {:.3f} deg)".format(*pose_difference(start, paper)))
    close = dist <= 0.05 and angle <= 1.0
    if args.table1_limit:
        checks["initial image within 0.05 m and 1.0 deg of Table I"] = close

    cloud, normals = read_cloud(args.cloud)
    tree = cKDTree(cloud)
    res, ok = plane_distance(xyz, tree, cloud, normals, 1.5)
    if not ok.any():
        print("[eval] no 3D point near the LiDAR map\n[demo] PIPELINE: FAIL")
        return 0
    print(f"[eval] points with a LiDAR point within 1.5 m: {ok.mean():.1%}; distance to its plane: "
          f"median {np.median(res):.4f} m, mean {res.mean():.4f} m, 90 % {np.quantile(res, 0.9):.4f} m")
    checks["median point-to-plane distance <= 0.05 m"] = np.median(res) <= 0.05

    if args.plain and (pathlib.Path(args.plain) / "images.bin").exists():
        plain = read_images(pathlib.Path(args.plain) / "images.bin")
        pts, err, length = read_points(pathlib.Path(args.plain) / "points3D.bin")
        common = sorted(set(plain) & set(images))
        a = np.array([plain[k][1] for k in common])
        b = np.array([images[k][1] for k in common])
        cam = similarity(a, b)
        gap = np.linalg.norm(cam[0] * a @ cam[1].T + cam[2] - b, axis=1)
        print(f"[eval] plain COLMAP: {len(plain)} images, {len(pts)} points, reprojection error "
              f"{np.average(err, weights=length):.3f} px; 1 unit = {cam[0]:.4f} m (scale is free without LiDAR)")
        print(f"[eval] camera centres, plain aligned to Colmap-PCD: RMSE {np.sqrt((gap**2).mean()):.4f} m, "
              f"max {gap.max():.4f} m over {np.linalg.norm(np.ptp(b, axis=0)):.1f} m")
        good = (length >= 3) & (err <= 2.0)
        fit, left, used = icp_scale(pts[good], cam, tree, cloud, normals)
        ratio = cam[0] / fit[0] - 1
        gap = np.linalg.norm(fit[0] * a @ fit[1].T + fit[2] - b, axis=1)
        print(f"[eval] plain COLMAP to LiDAR (ICP, free scale, {good.sum()} points, {used:.0%} used, median residual "
              f"{np.median(left):.4f} m): scale {fit[0]:.4f}; Colmap-PCD scale error {ratio:+.3%}")
        print(f"[eval] camera centres, Colmap-PCD against that independent alignment: "
              f"RMSE {np.sqrt((gap**2).mean()):.4f} m, max {gap.max():.4f} m")
        if first in plain:
            r_wc, centre = plain[first]
            alone = (fit[1] @ r_wc, fit[0] * fit[1] @ centre + fit[2])
            print("[eval] initial image by that alignment" + "".join(f"{v:9.4f}" for v in to_table(alone))
                  + "; to Table I {:.4f} m, {:.3f} deg".format(*pose_difference(alone, paper)))
        checks["scale error <= 1 %"] = abs(ratio) <= 0.01
    elif args.plain:
        checks["plain COLMAP model exists"] = False

    for name, good in checks.items():
        print(f"[eval] {'ok  ' if good else 'FAIL'} {name}")
    if not args.table1_limit:
        print(f"[eval] comparison only: initial image {dist:.3f} m and {angle:.2f} deg from Table I "
              f"(limit fixed before our runs, 0.05 m and 1.0 deg: {'met' if close else 'NOT met'})")
    print(f"[demo] PIPELINE: {'OK' if all(checks.values()) else 'FAIL'}")
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="command", required=True)
    ids = sub.add_parser("first-id")
    ids.add_argument("database")
    ev = sub.add_parser("evaluate")
    for name in ("--model", "--log", "--cloud", "--pose-ply"):
        ev.add_argument(name, required=True)
    ev.add_argument("--plain")
    ev.add_argument("--min-images", type=int, default=25)
    ev.add_argument("--table1-limit", action="store_true", help="the distance to Table I also decides the result")
    args = parser.parse_args()
    if args.command == "first-id":
        print(first_id(args.database))
        return 0
    return evaluate(args)


if __name__ == "__main__":
    sys.exit(main())
