from __future__ import annotations

import json
from dataclasses import asdict, dataclass
from pathlib import Path

from sim.physics import Control, RocketState
from sim.scenarios import Scenario


@dataclass
class EpisodeMetrics:
    success: bool
    reason: str
    duration: float
    distance_travelled: float
    control_effort: float
    min_clearance: float
    replans: int
    path_waypoints: int


def compute_distance_travelled(trail: list[tuple[float, float]]) -> float:
    distance = 0.0
    for idx in range(1, len(trail)):
        x0, y0 = trail[idx - 1]
        x1, y1 = trail[idx]
        dx = x1 - x0
        dy = y1 - y0
        distance += (dx * dx + dy * dy) ** 0.5
    return distance


def compute_control_effort(controls: list[Control], dt: float) -> float:
    effort = 0.0
    for control in controls:
        effort += (abs(control.main_throttle) + abs(control.left_booster) + abs(control.right_booster)) * dt
    return effort


def build_metrics(
    *,
    success: bool,
    reason: str,
    duration: float,
    trail: list[tuple[float, float]],
    controls: list[Control],
    min_clearance: float,
    replans: int,
    path_waypoints: int,
    dt: float,
) -> EpisodeMetrics:
    return EpisodeMetrics(
        success=success,
        reason=reason,
        duration=duration,
        distance_travelled=compute_distance_travelled(trail),
        control_effort=compute_control_effort(controls, dt),
        min_clearance=min_clearance,
        replans=replans,
        path_waypoints=path_waypoints,
    )


def save_summary(
    report_dir: Path,
    *,
    scenario: Scenario,
    metrics: EpisodeMetrics,
    waypoints: list[tuple[float, float]],
    trail: list[tuple[float, float]],
    states: list[dict[str, float]] | None = None,
    controls: list[dict[str, float]] | None = None,
    snapshot_time: float | None = None,
) -> Path:
    report_dir.mkdir(parents=True, exist_ok=True)
    payload = {
        "scenario": {
            "name": scenario.name,
            "description": scenario.description,
            "difficulty": scenario.difficulty,
            "seed": scenario.seed,
        },
        "metrics": asdict(metrics),
        "waypoints": [{"x": x, "y": y} for x, y in waypoints],
        "trail": [{"x": x, "y": y} for x, y in trail],
        "states": states or [],
        "controls": controls or [],
        "snapshot_time": snapshot_time,
    }
    output_path = report_dir / "summary.json"
    output_path.write_text(json.dumps(payload, indent=2))
    return output_path


def save_snapshot_problem(report_dir: Path, scenario: Scenario, snapshot_time: float, obstacle_data: list[dict[str, float]]) -> Path:
    report_dir.mkdir(parents=True, exist_ok=True)
    payload = {
        "scenario": scenario.name,
        "snapshot_time": snapshot_time,
        "start": {"x": scenario.start[0], "y": scenario.start[1]},
        "goal": {"x": scenario.goal[0], "y": scenario.goal[1]},
        "rocket_radius": scenario.rocket_radius,
        "obstacles": obstacle_data,
    }
    output_path = report_dir / "snapshot_problem.json"
    output_path.write_text(json.dumps(payload, indent=2))
    return output_path
