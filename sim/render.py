from __future__ import annotations

import math
from dataclasses import dataclass, field

import pygame

from sim.physics import Control, RocketState, World
from sim.scenarios import Scenario


BACKGROUND = (8, 13, 26)
STAR = (225, 231, 242)
ROCKET = (225, 229, 235)
BOOSTER = (141, 153, 174)
PATH = (84, 214, 255)
OLD_PATH = (83, 102, 131)
HISTORY_PATHS = [(59, 86, 114), (73, 95, 122), (87, 108, 130)]
GOAL = (106, 255, 160)
OBSTACLE = (134, 92, 74)
MOVING_OBSTACLE = (214, 120, 86)
SAFETY = (74, 102, 143)
TRAIL = (255, 220, 128)
TARGET = (255, 120, 120)
PREDICTION = (255, 191, 105)
TREE_EDGE = (118, 96, 178)
TREE_EDGE_OLD = (70, 61, 96)
TREE_NODE = (198, 183, 242)
TEXT = (235, 239, 245)
ROCKET_SCALE = 0.6


@dataclass
class OverlayState:
    show_safety: bool = True
    show_prediction: bool = True
    show_trail: bool = True
    show_target: bool = True
    show_tree: bool = True
    trail: list[tuple[float, float]] = field(default_factory=list)
    target_waypoint: tuple[float, float] | None = None
    previous_waypoints: list[tuple[float, float]] = field(default_factory=list)
    older_waypoint_sets: list[list[tuple[float, float]]] = field(default_factory=list)
    predicted_obstacles: list[list[tuple[float, float]]] = field(default_factory=list)
    tree_nodes: list[tuple[float, float]] = field(default_factory=list)
    tree_edges: list[tuple[int, int]] = field(default_factory=list)
    previous_tree_nodes: list[tuple[float, float]] = field(default_factory=list)
    previous_tree_edges: list[tuple[int, int]] = field(default_factory=list)
    status_lines: list[str] = field(default_factory=list)


def draw_scene(
    screen: pygame.Surface,
    scenario: Scenario,
    world: World,
    state: RocketState | None,
    waypoints: list[tuple[float, float]],
    control: Control | None,
    title: str,
    overlay: OverlayState | None = None,
) -> None:
    overlay = overlay or OverlayState()
    screen.fill(BACKGROUND)
    draw_stars(screen, scenario.width, scenario.height)
    draw_goal(screen, scenario.goal)
    draw_obstacles(screen, world, overlay)
    if overlay.show_tree:
        draw_tree(screen, overlay.previous_tree_nodes, overlay.previous_tree_edges, TREE_EDGE_OLD)
        draw_tree(screen, overlay.tree_nodes, overlay.tree_edges, TREE_EDGE)
    draw_waypoints(screen, waypoints, overlay.previous_waypoints, overlay.older_waypoint_sets)
    if overlay.show_trail:
        draw_trail(screen, overlay.trail)
    if overlay.show_target and overlay.target_waypoint is not None:
        draw_target_waypoint(screen, overlay.target_waypoint)
    if state is not None:
        draw_rocket(screen, state, control)
    draw_hud(screen, title, overlay.status_lines)


def draw_stars(screen: pygame.Surface, width: int, height: int) -> None:
    for x in range(40, width, 170):
        for y in range(30, height, 140):
            pygame.draw.circle(screen, STAR, (x + (y % 17), y + (x % 11)), 1)


def draw_goal(screen: pygame.Surface, goal: tuple[float, float]) -> None:
    pygame.draw.circle(screen, GOAL, (int(goal[0]), int(goal[1])), 24, width=3)
    pygame.draw.circle(screen, GOAL, (int(goal[0]), int(goal[1])), 6)


def draw_obstacles(screen: pygame.Surface, world: World, overlay: OverlayState) -> None:
    for index, obstacle in enumerate(world.obstacles):
        color = MOVING_OBSTACLE if obstacle.moving else OBSTACLE
        if obstacle.shape == "polygon":
            points = asteroid_polygon_points(
                obstacle.x,
                obstacle.y,
                obstacle.radius,
                obstacle.sides,
                obstacle.rotation,
                obstacle.irregularity,
            )
            pygame.draw.polygon(screen, color, points)
            pygame.draw.polygon(screen, (45, 29, 24), points, width=3)
        else:
            pygame.draw.circle(screen, color, (int(obstacle.x), int(obstacle.y)), int(obstacle.radius))
            pygame.draw.circle(screen, (45, 29, 24), (int(obstacle.x), int(obstacle.y)), int(obstacle.radius), width=3)
        if overlay.show_safety:
            pygame.draw.circle(
                screen,
                SAFETY,
                (int(obstacle.x), int(obstacle.y)),
                int(obstacle.radius + world.rocket_radius + 20),
                width=1,
            )
        if overlay.show_prediction and index < len(overlay.predicted_obstacles):
            for px, py in overlay.predicted_obstacles[index]:
                pygame.draw.circle(screen, PREDICTION, (int(px), int(py)), 4)


def asteroid_polygon_points(
    cx: float,
    cy: float,
    radius: float,
    sides: int,
    rotation: float,
    irregularity: float,
) -> list[tuple[int, int]]:
    points: list[tuple[int, int]] = []
    safe_sides = max(5, sides)
    for index in range(safe_sides):
        angle = rotation + 2.0 * math.pi * index / safe_sides
        radial_scale = 1.0 + irregularity * math.sin(3.0 * angle + 0.7) + 0.5 * irregularity * math.cos(5.0 * angle - 0.2)
        r = radius * max(0.72, radial_scale)
        points.append((int(cx + r * math.cos(angle)), int(cy + r * math.sin(angle))))
    return points


def draw_tree(
    screen: pygame.Surface,
    nodes: list[tuple[float, float]],
    edges: list[tuple[int, int]],
    color: tuple[int, int, int],
) -> None:
    for start_idx, end_idx in edges:
        if start_idx < len(nodes) and end_idx < len(nodes):
            pygame.draw.line(screen, color, (int(nodes[start_idx][0]), int(nodes[start_idx][1])), (int(nodes[end_idx][0]), int(nodes[end_idx][1])), width=1)
    for x, y in nodes:
        pygame.draw.circle(screen, TREE_NODE, (int(x), int(y)), 2)


def draw_waypoints(
    screen: pygame.Surface,
    waypoints: list[tuple[float, float]],
    previous_waypoints: list[tuple[float, float]],
    older_waypoint_sets: list[list[tuple[float, float]]],
) -> None:
    for index, old_path in enumerate(older_waypoint_sets[: len(HISTORY_PATHS)]):
        if len(old_path) >= 2:
            pygame.draw.lines(screen, HISTORY_PATHS[index], False, [(int(x), int(y)) for x, y in old_path], width=1)
    if len(previous_waypoints) >= 2:
        pygame.draw.lines(screen, OLD_PATH, False, [(int(x), int(y)) for x, y in previous_waypoints], width=2)
    if len(waypoints) >= 2:
        pygame.draw.lines(screen, PATH, False, [(int(x), int(y)) for x, y in waypoints], width=3)
    for x, y in waypoints:
        pygame.draw.circle(screen, PATH, (int(x), int(y)), 5)


def draw_trail(screen: pygame.Surface, trail: list[tuple[float, float]]) -> None:
    if len(trail) >= 2:
        pygame.draw.lines(screen, TRAIL, False, [(int(x), int(y)) for x, y in trail], width=2)


def draw_target_waypoint(screen: pygame.Surface, target_waypoint: tuple[float, float]) -> None:
    pygame.draw.circle(screen, TARGET, (int(target_waypoint[0]), int(target_waypoint[1])), 10, width=2)


def rotate(point: tuple[float, float], theta: float) -> tuple[float, float]:
    px, py = point
    c = math.cos(theta)
    s = math.sin(theta)
    return (px * c - py * s, px * s + py * c)


def transform_points(
    state: RocketState,
    points: list[tuple[float, float]],
    angle_offset: float = 0.0,
) -> list[tuple[int, int]]:
    out = []
    for point in points:
        rx, ry = rotate(point, state.theta + angle_offset)
        out.append((int(state.x + rx), int(state.y + ry)))
    return out


def capsule_outline(cx: float, top: float, width: float, height: float, arc_steps: int = 12) -> list[tuple[float, float]]:
    radius = width / 2.0
    stem_bottom = top + height
    points: list[tuple[float, float]] = []

    points.append((cx - radius, stem_bottom))
    points.append((cx + radius, stem_bottom))

    for step in range(arc_steps + 1):
        angle = math.pi * step / arc_steps
        x = cx + radius * math.cos(angle)
        y = top + radius - radius * math.sin(angle)
        points.append((x, y))

    return points


def scaled_capsule(cx: float, top: float, width: float, height: float, arc_steps: int = 12) -> list[tuple[float, float]]:
    return capsule_outline(
        cx * ROCKET_SCALE,
        top * ROCKET_SCALE,
        width * ROCKET_SCALE,
        height * ROCKET_SCALE,
        arc_steps=arc_steps,
    )


def draw_rocket(screen: pygame.Surface, state: RocketState, control: Control | None) -> None:
    body = scaled_capsule(0.0, -34.0, 24.0, 52.0)
    left_booster = scaled_capsule(-18.0, -18.0, 12.0, 34.0)
    right_booster = scaled_capsule(18.0, -18.0, 12.0, 34.0)
    window = scaled_capsule(0.0, -20.0, 10.0, 14.0, arc_steps=8)

    pygame.draw.polygon(screen, BOOSTER, transform_points(state, left_booster))
    pygame.draw.polygon(screen, BOOSTER, transform_points(state, right_booster))
    pygame.draw.polygon(screen, ROCKET, transform_points(state, body))
    pygame.draw.polygon(screen, (148, 215, 255), transform_points(state, window))

    if control is not None:
        draw_flame(screen, state, (0.0, 20.0 * ROCKET_SCALE), control.main_throttle, 0.0)
        draw_flame(screen, state, (-18.0 * ROCKET_SCALE, 18.0 * ROCKET_SCALE), control.left_booster, -0.06)
        draw_flame(screen, state, (18.0 * ROCKET_SCALE, 18.0 * ROCKET_SCALE), control.right_booster, 0.06)


def draw_flame(
    screen: pygame.Surface,
    state: RocketState,
    anchor: tuple[float, float],
    throttle: float,
    angle_offset: float,
) -> None:
    if throttle < 0.05:
        return
    length = (18 + 30 * throttle) * ROCKET_SCALE
    color = (255, 170, 64) if throttle < 0.6 else (255, 110, 48)
    local_points = [(-4 * ROCKET_SCALE, 0), (4 * ROCKET_SCALE, 0), (0, length)]
    transformed = transform_points(
        state,
        [(anchor[0] + px, anchor[1] + py) for px, py in local_points],
        angle_offset=angle_offset,
    )
    pygame.draw.polygon(screen, color, transformed)


def draw_hud(screen: pygame.Surface, title: str, status_lines: list[str]) -> None:
    title_font = pygame.font.SysFont("dejavusansmono", 20)
    body_font = pygame.font.SysFont("dejavusansmono", 16)
    surface = title_font.render(title, True, TEXT)
    screen.blit(surface, (20, 18))
    for index, line in enumerate(status_lines):
        line_surface = body_font.render(line, True, TEXT)
        screen.blit(line_surface, (20, 50 + 20 * index))
