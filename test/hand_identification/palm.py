"""Register the stable surface of the URDF palm link in RGB-D observations."""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import cv2
import numpy as np

from observe import camera_matrix, dump, json_rows

ROOT = Path(__file__).resolve().parents[2]
ROS_SRC = ROOT / "ros2_ws/src"
URDF = ROS_SRC / "hopejr_right_arm_description/urdf/hopejr_right_arm.urdf"


def load_mesh(urdf, packages, link, stl_unit_m):
    root = ET.parse(urdf).getroot()
    collision = root.find(f"./link[@name='{link}']/collision")
    mesh = collision.find("geometry/mesh")
    uri = mesh.attrib["filename"]
    path = packages / uri.removeprefix("package://") if uri.startswith("package://") else urdf.parent / uri
    # The checked-in HopeJR collision STL is binary. Its source coordinates are mm.
    face_type = np.dtype([("n", "<f4", (3,)), ("v", "<f4", (3, 3)), ("attr", "<u2")])
    with path.open("rb") as f:
        f.seek(80)
        count = int.from_bytes(f.read(4), "little")
        if path.stat().st_size != 84 + count * face_type.itemsize:
            raise ValueError(f"expected binary STL: {path}")
        faces = np.fromfile(f, dtype=face_type, count=count)
    verts = faces["v"].astype(float) * stl_unit_m
    verts *= np.fromstring(mesh.get("scale", "1 1 1"), sep=" ")
    origin = collision.find("origin")
    if origin is not None:
        roll, pitch, yaw = np.fromstring(origin.attrib["rpy"], sep=" ")
        rx, ry, rz = (cv2.Rodrigues(a)[0] for a in
                      (np.array([roll, 0., 0.]), np.array([0., pitch, 0.]), np.array([0., 0., yaw])))
        verts = verts @ (rz @ ry @ rx).T + np.fromstring(origin.attrib["xyz"], sep=" ")
    return verts


def sample_patch(faces, bounds, count):
    rng = np.random.default_rng(42)
    lower, upper = np.asarray(bounds)
    intersects = np.all((faces.max(axis=1) >= lower) & (faces.min(axis=1) <= upper), axis=1)
    faces = faces[intersects]
    area = np.linalg.norm(np.cross(faces[:, 1] - faces[:, 0], faces[:, 2] - faces[:, 0]), axis=1)
    if not area.sum():
        raise ValueError("model_bounds_m contains no palm mesh")
    drawn = faces[rng.choice(len(faces), count * 8, p=area / area.sum())]
    uv = rng.random((len(drawn), 2))
    uv[uv.sum(axis=1) > 1] = 1 - uv[uv.sum(axis=1) > 1]
    points = drawn[:, 0] + (uv[:, 0, None] * (drawn[:, 1] - drawn[:, 0])
                            + uv[:, 1, None] * (drawn[:, 2] - drawn[:, 0]))
    return points[np.all((points >= lower) & (points <= upper), axis=1)][:count]


def visible_patch(points, rotation, translation, matrix, distortion):
    camera = points @ rotation.T + translation
    positive = camera[:, 2] > 0
    points, camera = points[positive], camera[positive]
    px, _ = cv2.projectPoints(camera, np.zeros(3), np.zeros(3), matrix, distortion)
    order = np.argsort(camera[:, 2])
    # Retain the front layer in a 3-pixel grid, to avoid matching hidden mesh surfaces.
    _, first = np.unique(np.floor(px[order, 0] / 3).astype(int), axis=0, return_index=True)
    return points[order[first]]


def perturb(depth, noise, rng, tube):
    z = depth.copy()
    valid = z > 0
    sigma = noise.get("sigma_mm", 0) / 1000
    if sigma:
        z[valid] += rng.normal(0, sigma, size=int(valid.sum()))
    patch = int(noise.get("patch_px", 8))
    h, w = z.shape
    coarse = rng.random(((h + patch - 1) // patch, (w + patch - 1) // patch))
    cells = coarse.repeat(patch, axis=0).repeat(patch, axis=1)[:h, :w]
    dropout = noise.get("dropout", 0)
    outlier = (cells >= dropout) & (cells < dropout + noise.get("outlier", 0)) & valid
    z[outlier] += noise.get("outlier_offset_mm", 0) / 1000
    z[(cells < dropout) | ~valid | (z <= 0)] = 0
    if tube is not None:
        # Model see-through returns and clustered holes along the known tube footprint.
        affected = tube & (z > 0)
        z[affected] += noise.get("tube_offset_mm", 0) / 1000
        z[affected & (cells < noise.get("tube_dropout", 0))] = 0
        z[z < 0] = 0
    return z


def nearest(query, candidates):
    indices, distances = [], []
    for batch in np.array_split(query, max(1, (len(query) + 255) // 256)):
        squared = np.sum((batch[:, None] - candidates[None]) ** 2, axis=2)
        idx = np.argmin(squared, axis=1)
        indices.extend(idx)
        distances.extend(np.sqrt(squared[np.arange(len(idx)), idx]))
    return np.array(indices), np.array(distances)


def align_patch(model, observed, seed_r, seed_t, gate, min_inliers, min_fraction):
    if len(observed) < min_inliers:
        return None
    rotation, translation = seed_r.copy(), seed_t.copy()
    for _ in range(12):
        moved = model @ rotation.T + translation
        index, distance = nearest(moved, observed)
        keep = distance <= gate
        if keep.sum() < min_inliers or keep.mean() < min_fraction:
            return None
        limit = max(gate * 0.25, np.quantile(distance[keep], 0.8))
        keep &= distance <= limit
        if keep.sum() < min_inliers:
            return None
        x, y = model[keep], observed[index[keep]]
        x0, y0 = x.mean(axis=0), y.mean(axis=0)
        u, _, vh = np.linalg.svd((x - x0).T @ (y - y0))
        rotation = vh.T @ np.diag([1, 1, np.linalg.det(vh.T @ u.T)]) @ u.T
        translation = y0 - rotation @ x0
    _, distance = nearest(model @ rotation.T + translation, observed)
    used = distance <= gate
    shift = np.linalg.norm(translation - seed_t)
    turn = np.linalg.norm(cv2.Rodrigues(rotation @ seed_r.T)[0])
    if shift > 0.04 or turn > np.radians(25) or used.sum() < min_inliers or used.mean() < min_fraction:
        return None
    return rotation, translation, float(used.mean()), float(np.sqrt(np.mean(distance[used] ** 2)))


def polygon(shape, coordinates):
    mask = np.zeros(shape, np.uint8)
    cv2.fillPoly(mask, [np.array(coordinates, np.int32)], 1)
    return mask.astype(bool)


def match(args, faces):
    config = json.loads(args.config.read_text())
    meta = json.loads((args.clip / "metadata.json").read_text())
    matrix, distortion = camera_matrix(meta)
    if "seed_rvec" in config:
        seed_r = cv2.Rodrigues(np.array(config["seed_rvec"], float))[0]
        seed_t = np.array(config["seed_translation_m"], float)
    else:
        ok, r, t = cv2.solvePnP(np.array(config["seed_3d_m"], float),
                                np.array(config["seed_2d_px"], float), matrix, distortion)
        if not ok:
            raise ValueError("could not initialize pose from setup landmarks")
        seed_r, seed_t = cv2.Rodrigues(r)[0], t[:, 0]
    model = visible_patch(sample_patch(faces, config["model_bounds_m"], 1400),
                          seed_r, seed_t, matrix, distortion)
    if len(model) < 30:
        raise ValueError("selected CAD surface yields fewer than 30 visible samples")
    noise = json.loads(args.noise.read_text()) if args.noise else {}
    if (noise.get("dropout", 0) < 0 or noise.get("outlier", 0) < 0
            or noise.get("dropout", 0) + noise.get("outlier", 0) > 1
            or noise.get("patch_px", 8) < 1 or noise.get("sigma_mm", 0) < 0
            or not 0 <= noise.get("tube_dropout", 0) <= 1):
        raise ValueError("invalid perturbation settings")
    rng = np.random.default_rng(args.seed)
    rows = []
    reference_cloud = model @ seed_r.T + seed_t
    frames = json_rows(args.clip / "frames.jsonl")[::args.stride]
    if not frames:
        raise ValueError("clip has no frames")
    for frame in frames:
        depth = np.load(args.clip / (frame["stem"] + ".npy")) * meta["depth_scale"]
        if not rows:
            workspace = polygon(depth.shape, config["workspace_px"])
            if not workspace.any():
                raise ValueError("workspace_px is outside the image")
            py, px = np.where(workspace)
            uv = np.column_stack((px, py)).astype(float)
            rays = cv2.undistortPoints(uv, matrix, distortion).reshape(-1, 2)
            positive = polygon(depth.shape, config["eval_palm_px"]) if "eval_palm_px" in config else None
            negative = polygon(depth.shape, config["eval_distractor_px"]) if "eval_distractor_px" in config else None
            tube = polygon(depth.shape, config["tube_px"]) if "tube_px" in config else None
        if noise:
            depth = perturb(depth, noise, rng, tube)
        z = depth[py, px]
        eligible = ((z > reference_cloud[:, 2].min() - 0.05)
                    & (z < reference_cloud[:, 2].max() + 0.05) & (z > 0))
        points = np.column_stack((rays * z[:, None], z))[eligible]
        stride = max(1, int(np.ceil(len(points) / 2400)))
        result = align_patch(model, points[::stride], seed_r, seed_t, args.gate_mm / 1000, 30, 0.35)
        row = {"frame": frame["stem"], "detected": result is not None}
        if result is not None:
            rotation, translation, inliers, rmse = result
            row.update({"rvec": cv2.Rodrigues(rotation)[0][:, 0].tolist(),
                        "translation_m": translation.tolist(), "inlier_fraction": inliers,
                        "inlier_rmse_mm": rmse * 1000})
        if positive is not None or negative is not None:
            mask = np.zeros_like(workspace)
            if result is not None:
                _, distances = nearest(points, model @ rotation.T + translation)
                mask[py[eligible], px[eligible]] = distances < args.gate_mm / 1000
            if positive is not None and positive.any():
                row["palm_pixel_recall"] = float(mask[positive].mean())
            if negative is not None and negative.any():
                row["distractor_false_positive_rate"] = float(mask[negative].mean())
        rows.append(row)
    metrics = {}
    for key in ("palm_pixel_recall", "distractor_false_positive_rate", "inlier_rmse_mm"):
        values = [row[key] for row in rows if key in row]
        metrics[key] = float(np.median(values)) if values else None
    detected = [r["translation_m"] for r in rows if r["detected"]]
    center = np.median(detected, axis=0) if detected else None
    report = {"view": meta["view"], "case": meta["case"], "repeat": meta["repeat"],
              "link": args.link, "noise": noise, "seed": args.seed,
              "detection_fraction": len(detected) / len(rows),
              "translation_median_abs_deviation_mm": (
                  np.median(np.abs(detected - center), axis=0).tolist() if detected else None),
              **metrics, "frames": rows}
    if center is not None:
        report["translation_median_abs_deviation_mm"] = [
            value * 1000 for value in report["translation_median_abs_deviation_mm"]]
    args.out.parent.mkdir(parents=True, exist_ok=True)
    dump(args.out, report)
    print(json.dumps({key: value for key, value in report.items() if key != "frames"}, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--urdf", type=Path, default=URDF)
    parser.add_argument("--packages", type=Path, default=ROS_SRC)
    parser.add_argument("--link", default="hand_hand")
    parser.add_argument("--stl-unit-m", type=float, default=0.001)
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("mesh-info")
    run = sub.add_parser("match")
    run.add_argument("clip", type=Path)
    run.add_argument("config", type=Path)
    run.add_argument("--noise", type=Path)
    run.add_argument("--seed", type=int, default=42)
    run.add_argument("--gate-mm", type=float, default=7)
    run.add_argument("--stride", type=int, default=3, help="analyze every Nth frame")
    run.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    if args.stl_unit_m <= 0:
        parser.error("STL unit must be positive")
    mesh = load_mesh(args.urdf, args.packages, args.link, args.stl_unit_m)
    if args.command == "mesh-info":
        bounds = np.stack((mesh.min(axis=(0, 1)), mesh.max(axis=(0, 1))))
        print(json.dumps({"link": args.link, "bounds_m": bounds.tolist()}, indent=2))
    else:
        if args.stride < 1 or args.gate_mm <= 0:
            parser.error("stride and gate must be positive")
        match(args, mesh)


if __name__ == "__main__":
    main()
