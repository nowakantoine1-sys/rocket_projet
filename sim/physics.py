from __future__ import annotations

import math
from dataclasses import dataclass

from sim.scenarios import Obstacle, Scenario


@dataclass
class RocketState:
    x: float
    y: float
    vx: float
    vy: float
    theta: float
    omega: float
    mass: float = 1.0


@dataclass
class Control:
    main_throttle: float
    left_booster: float
    right_booster: float


class World:
    def __init__(self, scenario: Scenario) -> None:
        self.width = scenario.width
        self.height = scenario.height
        self.goal = scenario.goal
        self.rocket_radius = scenario.rocket_radius
        self.time = 0.0
        self.obstacles = [Obstacle(**vars(obstacle)) for obstacle in scenario.obstacles]
        for obstacle in self.obstacles:
            if obstacle.anchor_x is None:
                obstacle.anchor_x = obstacle.x
            if obstacle.anchor_y is None:
                obstacle.anchor_y = obstacle.y

    def advance_to(self, target_time: float) -> None:
        dt = max(0.0, target_time - self.time)
        self.update_obstacles(dt)

    def update_obstacles(self, dt: float) -> None:
        self.time += dt
        for obstacle in self.obstacles:
            self._update_obstacle(obstacle, dt, self.time)

    def _update_obstacle(self, obstacle: Obstacle, dt: float, now: float) -> None:
        if not obstacle.moving or obstacle.behavior == "static":
            return

        if obstacle.behavior == "patrol_vertical":
            phase = 2.0 * math.pi * now / max(obstacle.period, 1e-6) + obstacle.phase
            obstacle.x = obstacle.anchor_x or obstacle.x
            obstacle.y = (obstacle.anchor_y or obstacle.y) + obstacle.amplitude_y * math.sin(phase)
            return

        if obstacle.behavior == "patrol_horizontal":
            phase = 2.0 * math.pi * now / max(obstacle.period, 1e-6) + obstacle.phase
            obstacle.x = (obstacle.anchor_x or obstacle.x) + obstacle.amplitude_x * math.sin(phase)
            obstacle.y = obstacle.anchor_y or obstacle.y
            return

        if obstacle.behavior == "patrol_diagonal":
            phase = 2.0 * math.pi * now / max(obstacle.period, 1e-6) + obstacle.phase
            obstacle.x = (obstacle.anchor_x or obstacle.x) + obstacle.amplitude_x * math.sin(phase)
            obstacle.y = (obstacle.anchor_y or obstacle.y) + obstacle.amplitude_y * math.sin(phase)
            return

        if obstacle.behavior == "orbit":
            phase = 2.0 * math.pi * now / max(obstacle.period, 1e-6) + obstacle.phase
            obstacle.x = (obstacle.anchor_x or obstacle.x) + obstacle.amplitude_x * math.cos(phase)
            obstacle.y = (obstacle.anchor_y or obstacle.y) + obstacle.amplitude_y * math.sin(phase)
            return

        if obstacle.behavior == "drift_bounce":
            obstacle.x += obstacle.vx * dt
            obstacle.y += obstacle.vy * dt

            if obstacle.x - obstacle.radius < 80 or obstacle.x + obstacle.radius > self.width - 80:
                obstacle.vx *= -1.0
            if obstacle.y - obstacle.radius < 80 or obstacle.y + obstacle.radius > self.height - 80:
                obstacle.vy *= -1.0

    def predict_obstacle_positions(self, horizon: float = 4.0, steps: int = 12) -> list[list[tuple[float, float]]]:
        predictions: list[list[tuple[float, float]]] = []
        for obstacle in self.obstacles:
            if not obstacle.moving:
                predictions.append([])
                continue
            positions: list[tuple[float, float]] = []
            for idx in range(1, steps + 1):
                t = self.time + horizon * idx / steps
                positions.append(self._predict_obstacle(obstacle, t))
            predictions.append(positions)
        return predictions

    def _predict_obstacle(self, obstacle: Obstacle, t: float) -> tuple[float, float]:
        if obstacle.behavior == "patrol_vertical":
            phase = 2.0 * math.pi * t / max(obstacle.period, 1e-6) + obstacle.phase
            return obstacle.anchor_x or obstacle.x, (obstacle.anchor_y or obstacle.y) + obstacle.amplitude_y * math.sin(phase)
        if obstacle.behavior == "patrol_horizontal":
            phase = 2.0 * math.pi * t / max(obstacle.period, 1e-6) + obstacle.phase
            return (obstacle.anchor_x or obstacle.x) + obstacle.amplitude_x * math.sin(phase), obstacle.anchor_y or obstacle.y
        if obstacle.behavior == "patrol_diagonal":
            phase = 2.0 * math.pi * t / max(obstacle.period, 1e-6) + obstacle.phase
            return (
                (obstacle.anchor_x or obstacle.x) + obstacle.amplitude_x * math.sin(phase),
                (obstacle.anchor_y or obstacle.y) + obstacle.amplitude_y * math.sin(phase),
            )
        if obstacle.behavior == "orbit":
            phase = 2.0 * math.pi * t / max(obstacle.period, 1e-6) + obstacle.phase
            return (
                (obstacle.anchor_x or obstacle.x) + obstacle.amplitude_x * math.cos(phase),
                (obstacle.anchor_y or obstacle.y) + obstacle.amplitude_y * math.sin(phase),
            )
        if obstacle.behavior == "drift_bounce":
            dt = t - self.time
            return obstacle.x + obstacle.vx * dt, obstacle.y + obstacle.vy * dt
        return obstacle.x, obstacle.y


def step_rocket(state: RocketState, control: Control, dt: float) -> RocketState:
    main_force = 240.0 * max(0.0, min(1.0, control.main_throttle))
    left_force = 240.0 * max(0.0, min(1.0, control.left_booster))
    right_force = 240.0 * max(0.0, min(1.0, control.right_booster))

    total_force = main_force + left_force + right_force
    forward_x = math.sin(state.theta)
    forward_y = -math.cos(state.theta)

    ax = forward_x * total_force * 0.9
    ay = forward_y * total_force * 0.9

    ax += -0.11 * state.vx
    ay += -0.11 * state.vy

    torque = (left_force - right_force) * 0.135
    angular_damping = -0.72 * state.omega
    omega = state.omega + (torque + angular_damping) * dt
    theta = state.theta + omega * dt

    vx = state.vx + ax * dt
    vy = state.vy + ay * dt
    x = state.x + vx * dt
    y = state.y + vy * dt

    return RocketState(x=x, y=y, vx=vx, vy=vy, theta=theta, omega=omega, mass=state.mass)


def distance_to_nearest_obstacle(state: RocketState, world: World) -> float:
    clearances = []
    for obstacle in world.obstacles:
        clearances.append(math.hypot(state.x - obstacle.x, state.y - obstacle.y) - obstacle.radius - world.rocket_radius)
    return min(clearances) if clearances else float("inf")


def _distance_point_to_segment(px: float, py: float, ax: float, ay: float, bx: float, by: float) -> float:
    abx = bx - ax
    aby = by - ay
    apx = px - ax
    apy = py - ay
    denom = abx * abx + aby * aby
    t = 0.0

    if denom > 1e-9:
        t = (apx * abx + apy * aby) / denom
    t = max(0.0, min(1.0, t))

    cx = ax + t * abx
    cy = ay + t * aby
    return math.hypot(px - cx, py - cy)


def check_collision(state: RocketState, world: World) -> bool:
    if state.x < 0 or state.x > world.width or state.y < 0 or state.y > world.height:
        return True
    return distance_to_nearest_obstacle(state, world) <= 0.0


def check_collision_transition(previous: RocketState, current: RocketState, world: World) -> bool:
    if check_collision(current, world):
        return True

    if previous.x < 0 or previous.x > world.width or previous.y < 0 or previous.y > world.height:
        return True

    for obstacle in world.obstacles:
        clearance = _distance_point_to_segment(
            obstacle.x,
            obstacle.y,
            previous.x,
            previous.y,
            current.x,
            current.y,
        ) - obstacle.radius - world.rocket_radius
        if clearance <= 0.0:
            return True

    return False


def check_goal(state: RocketState, world: World) -> bool:
    dx = state.x - world.goal[0]
    dy = state.y - world.goal[1]
    return math.hypot(dx, dy) < 40.0
