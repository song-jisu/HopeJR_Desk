"""Estimate offline arm gravity from a completed seven-joint recording.

Run with NumPy and SciPy: python test/estimate_arm_gravity.py TRIAL_DIRECTORY
Writes mass and gravity estimates inside the recording directory.
"""

from __future__ import annotations

import argparse
from collections import defaultdict
import csv
from dataclasses import dataclass
import json
from pathlib import Path
import sys
import warnings
import xml.etree.ElementTree as ET

import numpy as np
from scipy.optimize import Bounds, LinearConstraint, minimize

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from backend.app import kinematics as k  # noqa: E402
from backend.identification.fit_links import regressor_row  # noqa: E402

AXES = tuple(k.ARM_MOTORS)
RIDGE_GRID = (0.003, 0.001, 0.0003, 0.0001, 0.00003)
STL_TRIANGLE = np.dtype([("normal", "<f4", (3,)), ("vertex", "<f4", (3, 3)), ("attr", "<u2")])


@dataclass
class RigidBodyPrior:
    root: str
    members: tuple[str, ...]
    mass: float
    center: np.ndarray
    lower: np.ndarray
    upper: np.ndarray


@dataclass
class PairedPose:
    mode: str
    background: str
    joint: str
    angle_bin: float
    pose_down: np.ndarray
    pose_up: np.ndarray
    load_down: float
    load_up: float

    @property
    def mean_load(self) -> float:
        return (self.load_down + self.load_up) / 2


def read_csv(path: Path) -> list[dict]:
    with path.open(newline="") as stream:
        return list(csv.DictReader(stream))


def stl_vertices(assembly: Path, collision: ET.Element, mesh: ET.Element) -> np.ndarray:
    uri = mesh.attrib["filename"]
    path = (assembly.parents[2] / uri.removeprefix("package://")
            if uri.startswith("package://") else assembly.parent / uri)
    with path.open("rb") as stream:
        stream.seek(80)
        count = int.from_bytes(stream.read(4), "little")
        if path.stat().st_size != 84 + count * STL_TRIANGLE.itemsize:
            raise ValueError(f"Expected binary collision STL at {path}")
        points = np.fromfile(stream, dtype=STL_TRIANGLE, count=count)["vertex"].reshape(-1, 3)
    # These collision STL coordinates are in millimetres before the URDF mesh scale.
    scale = np.fromstring(mesh.get("scale", "1 1 1"), sep=" ") * 0.001
    origin = collision.find("origin")
    if origin is None:
        return points * scale
    rotation = k._rpy_to_R(np.fromstring(origin.get("rpy", "0 0 0"), sep=" "))
    position = np.fromstring(origin.get("xyz", "0 0 0"), sep=" ")
    return (points * scale) @ rotation.T + position


def body_priors(kin: k.ArmKinematics, roots: list[str]) -> list[RigidBodyPrior]:
    assembly = Path(k._URDF)
    links = {el.attrib["name"]: el for el in ET.parse(assembly).getroot().findall("link")}
    frames, _ = kin._fk({})
    priors = []
    for index, root in enumerate(roots):
        members = set(kin._descendant_links(root))
        if index + 1 < len(roots):
            members.difference_update(kin._descendant_links(roots[index + 1]))
        to_root = np.linalg.inv(frames[root])
        mass = 0.
        first_moment = np.zeros(3)
        vertices = []
        for name in sorted(members):
            to_body = to_root @ frames[name]
            link = links[name]
            inertial = link.find("inertial")
            if inertial is not None and inertial.find("mass") is not None:
                component_mass = float(inertial.find("mass").attrib["value"])
                origin = inertial.find("origin")
                center = (np.fromstring(origin.get("xyz", "0 0 0"), sep=" ")
                          if origin is not None else np.zeros(3))
                mass += component_mass
                first_moment += component_mass * (to_body[:3, :3] @ center + to_body[:3, 3])
            for collision in link.findall("collision"):
                mesh = collision.find("geometry/mesh")
                if mesh is not None:
                    points = stl_vertices(assembly, collision, mesh)
                    vertices.append(points @ to_body[:3, :3].T + to_body[:3, 3])
        if not vertices or mass <= 0:
            raise ValueError(f"Missing collision geometry or nominal mass for {root}")
        vertices = np.concatenate(vertices)
        priors.append(RigidBodyPrior(root, tuple(sorted(members)), mass, first_moment / mass,
                                     vertices.min(axis=0), vertices.max(axis=0)))
    return priors


def static_pairs(directory: Path, static: list[dict]) -> list[PairedPose]:
    windows = defaultdict(list)
    for row in static:
        windows[(row["background"], row["swept_joint"], float(row["target"]),
                 int(row["direction"]), row["hold"])].append(row)
    candidates = defaultdict(dict)
    for (background, joint, target, direction, _), rows in windows.items():
        pose = np.median([[float(r[f"{j}:position"]) for j in AXES] for r in rows], axis=0)
        load = np.median([float(r[f"{joint}:current_signed"]) for r in rows]) * k.torque_scale(joint)
        group = candidates[(background, joint, target)]
        if direction in group:
            raise ValueError(f"{directory}: duplicate steady window at {background}/{joint}/{target}")
        group[direction] = (pose, float(load))
    return [PairedPose("steady", *key, data[-1][0], data[1][0], data[-1][1], data[1][1])
            for key, data in candidates.items() if set(data) == {-1, 1}]


def moving_pairs(static: list[dict], motion: list[dict]) -> list[PairedPose]:
    samples = {}
    for row in (*static, *motion):
        if len({row[f"{j}:position_sample_ts"] for j in AXES}) != 1:
            raise ValueError("Expected one synchronous encoder read per arm pose")
        time = float(row[f"{AXES[0]}:position_sample_ts"])
        samples[time] = [float(row[f"{j}:position"]) for j in AXES]
    times = np.array(sorted(samples))
    positions = np.array([samples[t] for t in times])
    candidates = defaultdict(lambda: {-1: [], 1: []})
    for row in motion:
        stamp = float(row[f"{AXES[0]}:load_sample_ts"])
        index = np.searchsorted(times, stamp)
        if index < len(times) and abs(times[index] - stamp) < 1e-6:
            pose = positions[index]
        elif (0 < index < len(times) and times[index] - times[index - 1] <= .16
              and max(stamp - times[index - 1], times[index] - stamp) <= .11):
            fraction = (stamp - times[index - 1]) / (times[index] - times[index - 1])
            pose = positions[index - 1] + fraction * (positions[index] - positions[index - 1])
        else:
            continue
        joint = row["swept_joint"]
        direction = int(row["direction"])
        position = pose[AXES.index(joint)]
        if float(row[f"{joint}:velocity"]) * direction < 1 or abs(float(row[f"{joint}:goal"]) - position) > 2.5:
            continue
        key = (row["background"], joint, round(position / 2.5) * 2.5)
        load = float(row[f"{joint}:current_signed"]) * k.torque_scale(joint)
        candidates[key][direction].append((pose, load))
    pairs = []
    for key, entries in sorted(candidates.items()):
        if min(len(rows) for rows in entries.values()) < 2:
            continue
        down, up = entries[-1], entries[1]
        pose_down = np.median([record[0] for record in down], axis=0)
        pose_up = np.median([record[0] for record in up], axis=0)
        joint_idx = AXES.index(key[1])
        if abs(pose_down[joint_idx] - pose_up[joint_idx]) > 1.1:
            continue
        pairs.append(PairedPose("moving", *key, pose_down, pose_up,
                               float(np.median([record[1] for record in down])),
                               float(np.median([record[1] for record in up]))))
    return pairs


def design(kin: k.ArmKinematics, roots: list[str], carried: list[list[int]],
           pairs: list[PairedPose]) -> np.ndarray:
    rows = []
    for entry in pairs:
        joint = entry.joint
        relevant = carried[AXES.index(joint)]
        down, up = [
            regressor_row(kin, joint, {kin._joint_for(j): kin.motor_to_angle(j, q)
                                      for j, q in zip(AXES, pose)}, roots, relevant)
            for pose in (entry.pose_down, entry.pose_up)
        ]
        rows.append((down + up) / 2)
    return np.stack(rows)


@dataclass
class EstimationBounds:
    prior: np.ndarray
    parameter_scale: np.ndarray
    bounds: Bounds
    center_constraints: LinearConstraint


def calibration_constraints(priors: list[RigidBodyPrior], mass_factor: float,
                            margin: float) -> EstimationBounds:
    mass = np.array([p.mass for p in priors]) * mass_factor
    lower = np.stack([p.lower for p in priors]) - margin
    upper = np.stack([p.upper for p in priors]) + margin
    center = np.clip(np.stack([p.center for p in priors]), lower, upper)
    distance = np.maximum(.035, (upper - lower) / 2)
    prior = np.column_stack((mass, mass[:, None] * center)).ravel()
    scale = np.column_stack((mass, mass[:, None] * distance)).ravel()
    constraint = np.zeros((6 * len(priors), len(prior)))
    for body in range(len(priors)):
        for coordinate in range(3):
            row = body * 6 + coordinate * 2
            columns = [body * 4, body * 4 + 1 + coordinate]
            constraint[row, columns] = [-lower[body, coordinate], 1]
            constraint[row + 1, columns] = [upper[body, coordinate], -1]
    minimum = np.full(len(prior), -np.inf)
    minimum[::4] = .005
    return EstimationBounds(prior, scale, Bounds(minimum / scale, np.inf),
                            LinearConstraint(constraint * scale, 0, np.inf))


class GravityFit:
    def __init__(self, design_matrix: np.ndarray, loads: np.ndarray, pairs: list[PairedPose],
                 geometry: EstimationBounds):
        self.matrix = design_matrix
        self.loads = loads
        self.blocks = np.array([f"{row.background}/{row.joint}" for row in pairs])
        self.mode_blocks = np.array([f"{row.mode}/{block}" for row, block in zip(pairs, self.blocks)])
        self.geometry = geometry
        scaled = design_matrix * geometry.parameter_scale
        self.terms = {}
        for block in np.unique(self.blocks):
            items = []
            for label in np.unique(self.mode_blocks[self.blocks == block]):
                selected = self.mode_blocks == label
                x = scaled[selected]
                y = self.loads[selected]
                items.append((x.T @ x / len(y), x.T @ y / len(y)))
            self.terms[block] = items
        self.parameters = {}

    def solve(self, labels: tuple[str, ...], ridge: float) -> np.ndarray:
        key = (labels, ridge)
        if key in self.parameters:
            return self.parameters[key]
        equal_weight_terms = [item for label in labels for item in self.terms[label]]
        H = np.mean([item[0] for item in equal_weight_terms], axis=0)
        h = np.mean([item[1] for item in equal_weight_terms], axis=0)
        prior_scaled = self.geometry.prior / self.geometry.parameter_scale
        H += ridge * np.eye(len(h))
        h += ridge * prior_scaled
        with warnings.catch_warnings():
            warnings.filterwarnings("ignore", message="Values in x were outside bounds during a minimize step")
            fit = minimize(lambda x: .5 * x @ H @ x - x @ h, prior_scaled, jac=lambda x: H @ x - h,
                           bounds=self.geometry.bounds, constraints=self.geometry.center_constraints,
                           method="SLSQP", options={"ftol": 1e-11, "maxiter": 500})
        values = fit.x
        if (not fit.success or np.any(values < self.geometry.bounds.lb - 1e-7)
                or np.any(self.geometry.center_constraints.A @ values < -1e-7)):
            raise RuntimeError(f"Constrained gravity fit failed: {fit.message}")
        self.parameters[key] = values * self.geometry.parameter_scale
        return self.parameters[key]

    def choose_ridge(self, labels: tuple[str, ...]) -> float:
        errors = []
        for ridge in RIDGE_GRID:
            block_errors = []
            for holdout in labels:
                training = tuple(block for block in labels if block != holdout)
                sel = self.blocks == holdout
                error = self.matrix[sel] @ self.solve(training, ridge) - self.loads[sel]
                modes = self.mode_blocks[sel]
                block_errors.extend(np.mean(error[modes == m] ** 2) for m in np.unique(modes))
            errors.append(np.mean(block_errors))
        return RIDGE_GRID[int(np.argmin(errors))]

    def cross_validate(self, folds: list[tuple[str, ...]]) -> tuple[np.ndarray, dict]:
        universe = set(self.terms)
        prediction = np.empty_like(self.loads)
        selected = {}
        for fold in folds:
            train = tuple(sorted(universe.difference(fold)))
            ridge = self.choose_ridge(train)
            test = np.isin(self.blocks, fold)
            prediction[test] = self.matrix[test] @ self.solve(train, ridge)
            selected["|".join(fold)] = ridge
        return prediction, selected


def rms(errors: np.ndarray) -> float:
    return float(np.sqrt(np.mean(errors ** 2)))


def describe(parameters: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    blocks = parameters.reshape(-1, 4)
    return blocks[:, 0], blocks[:, 1:] / blocks[:, :1]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trial", type=Path)
    folder = parser.parse_args().trial
    protocol = json.loads((folder / "protocol.json").read_text())
    if protocol["status"] != "complete" or set(protocol["axes"]) != set(AXES):
        parser.error("Use a completed seven-joint recording")
    kin = k.get_kinematics()
    kin.set_calibration(protocol["calibration"])
    roots, carried = k._bodies(kin)
    priors = body_priors(kin, roots)
    holds = read_csv(folder / "holds.csv")
    moving = moving_pairs(holds, read_csv(folder / "motion.csv"))
    pairs = static_pairs(folder, holds) + moving
    physical = design(kin, roots, carried, pairs)
    loads = np.array([p.mean_load for p in pairs])

    # In a matched moving pair the friction effort increases in the direction of
    # travel. The difference gives the drive-load polarity in Desk coordinates.
    median_delta = {j: float(np.median([p.load_up - p.load_down for p in moving if p.joint == j]))
                    for j in AXES}
    if any(not np.isfinite(d) or abs(d) < 1e-6 for d in median_delta.values()):
        parser.error("The direction of signed motor load is ambiguous")
    direction = {j: int(-np.sign(median_delta[j]) *
                        np.sign(kin.motor_to_angle(j, 1.) - kin.motor_to_angle(j, -1.))) for j in AXES}
    for background in protocol["backgrounds"]:
        for joint in AXES:
            deltas = [p.load_up - p.load_down for p in moving
                      if p.background == background and p.joint == joint]
            if not deltas or np.sign(np.median(deltas)) != np.sign(median_delta[joint]):
                parser.error(f"{joint}: load polarity needs confirmation at reference pose {background}")
    load_design = physical * np.array([direction[row.joint] for row in pairs])[:, None]

    old_links = k.get_link_fit()["links"]
    old_parameters = np.array([[old_links[root]["mass"], *old_links[root]["first_moment"]]
                               for root in roots]).ravel()
    old_prediction = physical @ old_parameters
    geometry = calibration_constraints(priors, 1., .02)
    model = GravityFit(load_design, loads, pairs, geometry)
    blocks = sorted(model.terms)
    prediction, ridge_by_block = model.cross_validate([(b,) for b in blocks])
    background_folds = [tuple(b for b in blocks if b.startswith(f"{pose}/"))
                        for pose in sorted(protocol["backgrounds"])]
    transfer, ridge_by_background = model.cross_validate(background_folds)
    ridge = model.choose_ridge(tuple(blocks))
    coefficients = model.solve(tuple(blocks), ridge)
    mass, center = describe(coefficients)

    # Keep the regularization weight fixed here so only the geometric prior changes.
    scenarios = []
    for factor in (.5, 1., 2.):
        for margin in (.01, .02, .035):
            geom = calibration_constraints(priors, factor, margin)
            variant = GravityFit(load_design, loads, pairs, geom)
            parameters = variant.solve(tuple(blocks), ridge)
            alternative_mass, alternative_center = describe(parameters)
            scenarios.append({
                "urdf_mass_factor": factor,
                "mesh_margin_m": margin,
                "mass_kg": alternative_mass.tolist(),
                "center_m": alternative_center.tolist(),
                "paired_fit_rmse_N_m": rms(load_design @ parameters - loads),
                "delta_from_main_prediction_rmse_N_m": rms(load_design @ (parameters - coefficients)),
            })
    span = np.array([s["mass_kg"] for s in scenarios])
    summary = {}
    for mode in ("steady", "moving"):
        by_mode = np.array([r.mode == mode for r in pairs])
        summary[mode] = {}
        for joint in ("all", *AXES):
            subset = by_mode & np.array([joint == "all" or row.joint == joint for row in pairs])
            summary[mode][joint] = {
                "pairs": int(subset.sum()),
                "old_rmse_N_m": rms((old_prediction - loads)[subset]),
                "held_out_sweep_rmse_N_m": rms((prediction - loads)[subset]),
                "held_out_reference_pose_rmse_N_m": rms((transfer - loads)[subset]),
                "fit_rmse_N_m": rms((load_design @ coefficients - loads)[subset]),
            }

    result = {
        "trial": folder.name,
        "coefficient_frame": "URDF gravity torque about each URDF joint axis",
        "load_conversion": {j: {"multiply_URDF_torque_by": direction[j],
                                "load_proxy_N_m_per_count": k.torque_scale(j),
                                "median_moving_load_up_minus_down_N_m": median_delta[j]}
                            for j in AXES},
        "assumptions": {"main_prior": "URDF inertial mass and center for each mesh group",
                        "mesh_aabb_margin_m": .02, "minimum_body_mass_kg": .005,
                        "polarity_check": "Each reference pose independently returned the same moving load polarity.",
                        "held_out_sweep": "One swept joint at one reference pose.",
                        "held_out_reference_pose": "All joints at the held-out reference pose.",
                        "sensitivity": "Range across assumed priors, not a statistical confidence interval."},
        "ridge": ridge,
        "ridge_by_held_out_sweep": ridge_by_block,
        "ridge_by_held_out_reference_pose": ridge_by_background,
        "total_moving_arm_mass_kg": float(mass.sum()),
        "bodies": {p.root: {"joint": AXES[i], "members": list(p.members),
                           "mass_kg": float(mass[i]), "urdf_nominal_mass_kg": p.mass,
                           "mass_sensitivity_range_kg": [float(span[:, i].min()), float(span[:, i].max())],
                           "center_m": center[i].tolist(),
                           "first_moment_kg_m": coefficients[4 * i + 1:4 * i + 4].tolist(),
                           "mesh_aabb_m": [p.lower.tolist(), p.upper.tolist()]}
                   for i, p in enumerate(priors)},
        "validation": summary,
        "sensitivity_cases": scenarios,
    }
    (folder / "constrained_gravity_estimate.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    with (folder / "gravity_estimate_predictions.csv").open("w", newline="") as stream:
        table = csv.writer(stream)
        table.writerow(["mode", "background", "joint", "target_or_bin_norm", "paired_load_proxy_N_m",
                        "existing_prediction_N_m", "fit_prediction_in_load_coordinates_N_m",
                        "held_out_sweep_prediction_N_m", "held_out_reference_pose_prediction_N_m"] +
                       [f"{j}:mean_encoder_position" for j in AXES])
        for row, old, value, pred, new_pose in zip(pairs, old_prediction, load_design @ coefficients,
                                                 prediction, transfer):
            table.writerow([row.mode, row.background, row.joint, row.angle_bin, row.mean_load,
                            old, value, pred, new_pose, *((row.pose_down + row.pose_up) / 2)])
    print(json.dumps({"mass_kg": result["total_moving_arm_mass_kg"], "ridge": ridge,
                      "bodies": {name: row["mass_kg"] for name, row in result["bodies"].items()},
                      "validation": {mode: entry["all"] for mode, entry in summary.items()}}, indent=2))


if __name__ == "__main__":
    main()
