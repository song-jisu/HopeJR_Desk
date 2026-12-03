"""Stationary, hands-off servo load observations for admittance."""
from __future__ import annotations

from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
from statistics import median, quantiles
from tempfile import NamedTemporaryFile

from pydantic import BaseModel, Field, FiniteFloat

from .kinematics import COUNTS_PER_REV

ARM_RAD_PER_COUNT = math.tau / COUNTS_PER_REV
CAPTURE_SECONDS = 1.5
CAPTURE_TIMEOUT = 7.0
CAPTURE_MIN_SAMPLES = 8
MAX_SAMPLE_GAP = 0.30
SUPPORT_RADIUS_RAD = 0.25
CORE_RADIUS_RAD = 0.08


class UnloadedJoint(BaseModel):
    center: float = Field(allow_inf_nan=False)
    width: float = Field(gt=0, allow_inf_nan=False)


class UnloadedPose(BaseModel):
    stamp: FiniteFloat
    calibration: dict[str, dict]
    angles_rad: dict[str, FiniteFloat]
    joints: dict[str, UnloadedJoint]
    samples: int = Field(ge=CAPTURE_MIN_SAMPLES)


@dataclass(frozen=True)
class BaselineEstimate:
    center: float
    width: float
    weight: float


@dataclass(frozen=True)
class PoseSample:
    stamp: float
    positions: dict[str, float]
    goals: dict[str, float]
    residuals: dict[str, float]


def make_pose(samples: list[PoseSample], calibration: dict, scales: dict[str, float],
              load_resolution: dict[str, float]) -> tuple[UnloadedPose | None, str]:
    if len(samples) < CAPTURE_MIN_SAMPLES or samples[-1].stamp - samples[0].stamp < CAPTURE_SECONDS:
        return None, "Collecting fresh load samples"
    split = len(samples) // 2
    angles, stats = {}, {}
    for name, scale in scales.items():
        positions = [s.positions[name] for s in samples]
        goals = [s.goals[name] for s in samples]
        step = ARM_RAD_PER_COUNT / abs(scale)
        if (max(positions) - min(positions) > max(0.30, 4.1 * step)
                or abs(median(positions[:split]) - median(positions[split:])) > max(0.12, 2.1 * step)):
            return None, f"{name}: joint still moving"
        if max(goals) - min(goals) > max(0.2, 2 * step):
            return None, f"{name}: servo target changing"
        angles[name] = scale * median(positions)
    for name, resolution in load_resolution.items():
        torques = [s.residuals[name] for s in samples]
        center = median(torques)
        if abs(median(torques[:split]) - median(torques[split:])) > resolution:
            return None, f"{name}: servo load still settling"
        spread = quantiles([abs(t - center) for t in torques], n=20, method="inclusive")[-1]
        stats[name] = UnloadedJoint(center=center, width=spread + resolution)
    return UnloadedPose(stamp=samples[-1].stamp, calibration=calibration,
                        angles_rad=angles, joints=stats, samples=len(samples)), ""


class UnloadedBaselines:
    def __init__(self, path: Path | None = None):
        self.path = path or Path(os.environ.get(
            "HOPEJR_ADMITTANCE_BASELINE_FILE",
            Path(__file__).resolve().parents[1] / "identification" / "admittance_unloaded.json",
        ))
        try:
            raw = json.loads(self.path.read_text())
            self.poses = [UnloadedPose.model_validate(item) for item in raw["poses"]] if raw["version"] == 1 else []
        except (OSError, ValueError, KeyError, TypeError):
            self.poses = []

    def append(self, pose: UnloadedPose):
        poses = [*self.poses, pose]
        self.path.parent.mkdir(parents=True, exist_ok=True)
        path = None
        try:
            with NamedTemporaryFile(mode="w", dir=self.path.parent, delete=False) as file:
                path = Path(file.name)
                json.dump({"version": 1, "poses": [p.model_dump() for p in poses]}, file, allow_nan=False)
            path.replace(self.path)
        finally:
            if path is not None:
                path.unlink(missing_ok=True)
        self.poses = poses

    def estimate(self, positions: dict[str, float], calibration: dict,
                 scales: dict[str, float]) -> dict[str, BaselineEstimate]:
        if not scales or not scales.keys() <= positions.keys():
            return {}
        angles = {name: scale * positions[name] for name, scale in scales.items()}
        neighbors = {}
        for pose in self.poses:
            if pose.calibration != calibration or pose.angles_rad.keys() != angles.keys():
                continue
            distance = math.dist([pose.angles_rad[name] for name in angles], list(angles.values()))
            if not math.isfinite(distance) or distance >= SUPPORT_RADIUS_RAD:
                continue
            kernel = ((1 - distance / SUPPORT_RADIUS_RAD) / max(distance, 0.025)) ** 2
            for name, joint in pose.joints.items():
                neighbors.setdefault(name, []).append((distance, kernel, joint))
        estimates = {}
        for name, records in neighbors.items():
            weight_sum = sum(kernel for _, kernel, _ in records)
            center = sum(kernel * joint.center for _, kernel, joint in records) / weight_sum
            # Different approach directions at the same pose can leave different
            # levels of stiction. Keep that disagreement inside the uncertainty.
            width = sum(kernel * (joint.width + abs(joint.center - center))
                        for _, kernel, joint in records) / weight_sum
            nearest = min(distance for distance, _, _ in records)
            weight = min(1., (SUPPORT_RADIUS_RAD - nearest) / (SUPPORT_RADIUS_RAD - CORE_RADIUS_RAD))
            estimates[name] = BaselineEstimate(center, width, weight)
        return estimates
