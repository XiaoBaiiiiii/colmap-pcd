#!/usr/bin/env python3
"""Choose image pairs for a large set on the CPU.

reduce <db> <small db> [n]        copy of the features with the n largest SIFT features per image
pairs  <small db> <list> [best]   after matching the small db: pairs with verified matches, the best partners per image
"""
import collections
import pathlib
import shutil
import sqlite3
import sys

import numpy as np

MAX_IMAGES = 2147483647  # COLMAP: pair_id = id1 * MAX_IMAGES + id2


def reduce_features(source, target, keep):
    shutil.copyfile(source, target)
    with sqlite3.connect(target) as con:
        ids = [row[0] for row in con.execute("SELECT image_id FROM images")]
        for image_id in ids:
            rows, cols, blob = con.execute(
                "SELECT rows, cols, data FROM keypoints WHERE image_id = ?", (image_id,)).fetchone()
            keys = np.frombuffer(blob, np.float32).reshape(rows, cols)
            scale = np.abs(keys[:, 2] * keys[:, 5] - keys[:, 3] * keys[:, 4])
            best = np.sort(np.argsort(-scale, kind="stable")[:keep])
            blob = con.execute("SELECT data FROM descriptors WHERE image_id = ?", (image_id,)).fetchone()[0]
            desc = np.frombuffer(blob, np.uint8).reshape(rows, 128)[best]
            con.execute("UPDATE keypoints SET rows = ?, data = ? WHERE image_id = ?",
                        (len(best), keys[best].tobytes(), image_id))
            con.execute("UPDATE descriptors SET rows = ?, data = ? WHERE image_id = ?",
                        (len(best), desc.tobytes(), image_id))
    print(f"{len(ids)} images reduced to at most {keep} features")


def write_pairs(database, target, best):
    with sqlite3.connect(f"file:{database}?mode=ro", uri=True) as con:
        names = dict(con.execute("SELECT image_id, name FROM images"))
        found = con.execute("SELECT pair_id, rows FROM two_view_geometries WHERE rows > 0").fetchall()
    partners = collections.defaultdict(list)
    for pair_id, count in found:
        two = pair_id % MAX_IMAGES
        one = (pair_id - two) // MAX_IMAGES
        partners[one].append((count, two))
        partners[two].append((count, one))
    chosen = {tuple(sorted((names[a], names[b])))
              for a, others in partners.items() for _, b in sorted(others, reverse=True)[:best]}
    # Neighbours in the order of capture are always kept.
    order = sorted(names.values())
    for step in (1, 2, 3):
        chosen.update(zip(order, order[step:]))
    pathlib.Path(target).write_text("".join(f"{a} {b}\n" for a, b in sorted(chosen)), encoding="ascii")
    print(f"{len(found)} verified pairs of small sets, {len(chosen)} pairs chosen")


if __name__ == "__main__":
    if sys.argv[1] == "reduce":
        reduce_features(sys.argv[2], sys.argv[3], int(sys.argv[4]) if len(sys.argv) > 4 else 1000)
    else:
        write_pairs(sys.argv[2], sys.argv[3], int(sys.argv[4]) if len(sys.argv) > 4 else 25)
