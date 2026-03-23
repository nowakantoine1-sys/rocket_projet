from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

if __package__ is None or __package__ == "":
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import pygame

from sim.api import (
    MAX_GRAPH_EDGES,
    MAX_GRAPH_NODES,
    MAX_OBSTACLES,
    MAX_WAYPOINTS,
    ControlInput,
    PlanningProblem,
    RocketState as ApiRocketState,
    Vec2,
    StudentLibrary,
)
from sim.physics import (
    Control,
    RocketState,
    World,
    check_collision_transition,
    check_goal,
    distance_to_nearest_obstacle,
    step_rocket,
)
from sim.render import OverlayState, draw_scene
from sim.reporting import EpisodeMetrics, build_metrics, save_snapshot_problem, save_summary
from sim.scenarios import get_scenario, list_scenarios


def build_problem(
    world: World,
    scenario_name: str,
    seed: int | None,
    start_override: tuple[float, float] | None = None,
    state_override: RocketState | None = None,
) -> PlanningProblem:
    scenario = get_scenario(scenario_name, seed)
    problem = PlanningProblem()
    planning_margin = scenario.rocket_radius + 12.0
    start_position = start_override if start_override is not None else scenario.start
    current_state = state_override or RocketState(
        x=start_position[0],
        y=start_position[1],
        vx=0.0,
        vy=0.0,
        theta=0.0,
        omega=0.0,
    )

    problem.width = scenario.width
    problem.height = scenario.height
    problem.start = Vec2(
        min(max(start_position[0], planning_margin), scenario.width - planning_margin),
        min(max(start_position[1], planning_margin), scenario.height - planning_margin),
    )
    problem.goal = Vec2(*scenario.goal)
    problem.state = ApiRocketState(
        x=current_state.x,
        y=current_state.y,
        vx=current_state.vx,
        vy=current_state.vy,
        theta=current_state.theta,
        omega=current_state.omega,
        mass=current_state.mass,
    )
    problem.start_heading = current_state.theta
    problem.start_speed = math.hypot(current_state.vx, current_state.vy)
    problem.cruise_speed = 46.0 if scenario.difficulty == "dynamic" else 54.0
    problem.rocket_radius = scenario.rocket_radius
    problem.obstacle_count = min(len(world.obstacles), MAX_OBSTACLES)
    for i, obstacle in enumerate(world.obstacles[: MAX_OBSTACLES]):
        problem.obstacles[i].center = Vec2(obstacle.x, obstacle.y)
        problem.obstacles[i].velocity = Vec2(obstacle.vx, obstacle.vy)
        problem.obstacles[i].radius = obstacle.radius
        problem.obstacles[i].is_moving = int(obstacle.moving)
    return problem


def control_input_from_state(
    state: RocketState,
    waypoints: list[tuple[float, float]],
    waypoint_index: int,
    goal: tuple[float, float],
    world: World,
) -> ControlInput:
    control_input = ControlInput()
    control_input.state = ApiRocketState(
        x=state.x,
        y=state.y,
        vx=state.vx,
        vy=state.vy,
        theta=state.theta,
        omega=state.omega,
        mass=state.mass,
    )
    control_input.rocket_radius = world.rocket_radius
    control_input.goal = Vec2(*goal)
    target = waypoints[min(waypoint_index, len(waypoints) - 1)] if waypoints else goal
    control_input.target_waypoint = Vec2(*target)
    control_input.target_velocity = Vec2(0.0, 0.0)
    control_input.waypoint_index = waypoint_index
    control_input.waypoint_count = min(len(waypoints), MAX_WAYPOINTS)
    for i, (x, y) in enumerate(waypoints[: MAX_WAYPOINTS]):
        control_input.waypoints[i] = Vec2(x, y)
    control_input.obstacle_count = min(len(world.obstacles), MAX_OBSTACLES)
    for i, obstacle in enumerate(world.obstacles[: MAX_OBSTACLES]):
        control_input.obstacles[i].center = Vec2(obstacle.x, obstacle.y)
        control_input.obstacles[i].velocity = Vec2(obstacle.vx, obstacle.vy)
        control_input.obstacles[i].radius = obstacle.radius
        control_input.obstacles[i].is_moving = int(obstacle.moving)
    return control_input


def waypoint_list(trajectory) -> list[tuple[float, float]]:
    count = max(0, min(trajectory.waypoint_count, MAX_WAYPOINTS))
    return [(trajectory.waypoints[i].x, trajectory.waypoints[i].y) for i in range(count)]


def planner_graph(trajectory) -> tuple[list[tuple[float, float]], list[tuple[int, int]]]:
    node_count = max(0, min(trajectory.graph_node_count, MAX_GRAPH_NODES))
    edge_count = max(0, min(trajectory.graph_edge_count, MAX_GRAPH_EDGES))
    nodes = [(trajectory.graph_nodes[i].x, trajectory.graph_nodes[i].y) for i in range(node_count)]
    edges = [(trajectory.graph_edges[i][0], trajectory.graph_edges[i][1]) for i in range(edge_count)]
    return nodes, edges


def build_overlay(args: argparse.Namespace) -> OverlayState:
    return OverlayState(
        show_safety=args.show_safety,
        show_prediction=args.show_prediction,
        show_trail=True,
        show_target=True,
        show_tree=True,
    )


def advance_waypoint_index_along_path(
    state: RocketState,
    waypoints: list[tuple[float, float]],
    waypoint_index: int,
    reach_radius: float,
) -> int:
    current = waypoint_index

    while current < len(waypoints) - 1:
        cx, cy = waypoints[current]
        nx, ny = waypoints[current + 1]
        if math.hypot(state.x - cx, state.y - cy) < reach_radius:
            current += 1
            continue

        seg_x = nx - cx
        seg_y = ny - cy
        seg_norm_sq = seg_x * seg_x + seg_y * seg_y
        if seg_norm_sq <= 1e-9:
            break

        rel_x = state.x - cx
        rel_y = state.y - cy
        t = (rel_x * seg_x + rel_y * seg_y) / seg_norm_sq
        lateral_error = math.hypot(state.x - (cx + t * seg_x), state.y - (cy + t * seg_y))
        if t > 0.88 and lateral_error < 2.2 * reach_radius:
            current += 1
            continue

        break

    return current


def wait_loop(screen: pygame.Surface, scenario, world: World, title: str, overlay: OverlayState) -> None:
    clock = pygame.time.Clock()
    running = True
    while running:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            if event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE:
                running = False

        overlay.predicted_obstacles = world.predict_obstacle_positions()
        draw_scene(screen, scenario, world, None, [], None, title, overlay)
        pygame.display.flip()
        clock.tick(60)


def save_screen_if_requested(screen: pygame.Surface, report_dir: Path | None, filename: str) -> None:
    if report_dir is None:
        return
    report_dir.mkdir(parents=True, exist_ok=True)
    pygame.image.save(screen, str(report_dir / filename))


def run_plan_mode(screen: pygame.Surface, student: StudentLibrary, args: argparse.Namespace) -> int:
    scenario = get_scenario(args.map, args.seed)
    world = World(scenario)
    state = RocketState(x=scenario.start[0], y=scenario.start[1], vx=0.0, vy=0.0, theta=0.0, omega=0.0)
    waypoints: list[tuple[float, float]] = []
    tree_nodes: list[tuple[float, float]] = []
    tree_edges: list[tuple[int, int]] = []
    overlay = build_overlay(args)

    clock = pygame.time.Clock()
    running = True
    while running:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            if event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE:
                running = False

        world.update_obstacles(1.0 / 60.0)
        trajectory = student.generate_trajectory(
            build_problem(world, args.map, args.seed, start_override=(state.x, state.y), state_override=state)
        )
        waypoints = waypoint_list(trajectory)
        tree_nodes, tree_edges = planner_graph(trajectory)
        overlay.predicted_obstacles = world.predict_obstacle_positions()
        overlay.tree_nodes = tree_nodes
        overlay.tree_edges = tree_edges
        overlay.status_lines = [
            f"difficulty={scenario.difficulty}",
            f"seed={scenario.seed}",
            f"waypoints={len(waypoints)}",
            f"graph_nodes={len(tree_nodes)}",
            "ESC closes the viewer",
        ]
        draw_scene(screen, scenario, world, None, waypoints, None, f"Planning view | map={args.map}", overlay)
        pygame.display.flip()
        clock.tick(60)

    if args.report_dir:
        metrics = EpisodeMetrics(
            success=False,
            reason="planning_only",
            duration=0.0,
            distance_travelled=0.0,
            control_effort=0.0,
            min_clearance=0.0,
            replans=0,
            path_waypoints=len(waypoints),
        )
        save_summary(Path(args.report_dir), scenario=scenario, metrics=metrics, waypoints=waypoints, trail=[])
        save_screen_if_requested(screen, Path(args.report_dir), "planning_view.png")
    return 0


def run_snapshot_mode(screen: pygame.Surface, args: argparse.Namespace) -> int:
    scenario = get_scenario(args.map, args.seed)
    world = World(scenario)
    world.advance_to(args.snapshot_time)
    overlay = build_overlay(args)
    overlay.predicted_obstacles = world.predict_obstacle_positions()
    overlay.status_lines = [
        f"snapshot_time={args.snapshot_time:.1f}s",
        f"difficulty={scenario.difficulty}",
        f"seed={scenario.seed}",
        "Use this frozen state to debug planning offline.",
    ]

    draw_scene(screen, scenario, world, None, [], None, f"Snapshot view | map={args.map}", overlay)
    pygame.display.flip()

    if args.report_dir:
        obstacle_data = [
            {
                "x": obstacle.x,
                "y": obstacle.y,
                "radius": obstacle.radius,
                "moving": float(obstacle.moving),
            }
            for obstacle in world.obstacles
        ]
        save_snapshot_problem(Path(args.report_dir), scenario, args.snapshot_time, obstacle_data)
        save_screen_if_requested(screen, Path(args.report_dir), "snapshot_view.png")

    wait_loop(screen, scenario, world, f"Snapshot view | map={args.map}", overlay)
    return 0


def run_flight_mode(screen: pygame.Surface, student: StudentLibrary, args: argparse.Namespace) -> int:
    scenario = get_scenario(args.map, args.seed)
    world = World(scenario)
    state = RocketState(x=scenario.start[0], y=scenario.start[1], vx=0.0, vy=0.0, theta=0.0, omega=0.0)
    waypoints: list[tuple[float, float]] = []
    tree_nodes: list[tuple[float, float]] = []
    tree_edges: list[tuple[int, int]] = []
    waypoint_index = 1 if len(waypoints) > 1 else 0
    current_control = Control(main_throttle=0.0, left_booster=0.0, right_booster=0.0)
    overlay = build_overlay(args)

    trail = [scenario.start]
    controls = []
    state_trace = [
        {
            "t": 0.0,
            "x": state.x,
            "y": state.y,
            "vx": state.vx,
            "vy": state.vy,
            "theta": state.theta,
            "omega": state.omega,
        }
    ]
    control_trace = []
    min_clearance = float("inf")
    dt = 1.0 / 60.0
    total_time = 0.0
    clock = pygame.time.Clock()
    exit_code = 3
    reason = "time_limit"
    success = False

    while total_time < args.max_time:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                exit_code = 1
                reason = "user_exit"
                break
            if event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE:
                exit_code = 1
                reason = "user_exit"
                break
        if exit_code == 1:
            break

        world.update_obstacles(dt)
        trajectory = student.generate_trajectory(
            build_problem(world, args.map, args.seed, start_override=(state.x, state.y), state_override=state)
        )
        waypoints = waypoint_list(trajectory)
        tree_nodes, tree_edges = planner_graph(trajectory)
        waypoint_index = min(waypoint_index, len(waypoints) - 1) if waypoints else 0

        if waypoints:
            waypoint_index = advance_waypoint_index_along_path(
                state,
                waypoints,
                waypoint_index,
                reach_radius=max(24.0, 1.2 * world.rocket_radius),
            )

        control_input = control_input_from_state(state, waypoints, waypoint_index, scenario.goal, world)
        raw = student.controller_step(control_input)
        current_control = Control(
            main_throttle=raw.main_throttle,
            left_booster=raw.left_booster,
            right_booster=raw.right_booster,
        )
        controls.append(current_control)
        control_trace.append(
            {
                "t": total_time,
                "main": current_control.main_throttle,
                "left": current_control.left_booster,
                "right": current_control.right_booster,
            }
        )
        previous_state = state
        state = step_rocket(state, current_control, dt)
        total_time += dt
        trail.append((state.x, state.y))
        state_trace.append(
            {
                "t": total_time,
                "x": state.x,
                "y": state.y,
                "vx": state.vx,
                "vy": state.vy,
                "theta": state.theta,
                "omega": state.omega,
            }
        )
        min_clearance = min(min_clearance, distance_to_nearest_obstacle(state, world))

        overlay.predicted_obstacles = world.predict_obstacle_positions()
        overlay.trail = trail
        overlay.tree_nodes = tree_nodes
        overlay.tree_edges = tree_edges
        overlay.target_waypoint = waypoints[min(waypoint_index, len(waypoints) - 1)] if waypoints else scenario.goal
        overlay.status_lines = [
            f"time={total_time:.1f}s / {args.max_time:.0f}s",
            f"clearance={min_clearance:.1f}",
            f"waypoints={len(waypoints)}",
            f"graph_nodes={len(tree_nodes)}",
        ]

        if check_collision_transition(previous_state, state, world):
            exit_code = 2
            reason = "collision"
            draw_scene(screen, scenario, world, state, waypoints, current_control, f"Crashed at t={total_time:.1f}s", overlay)
            pygame.display.flip()
            pygame.time.wait(1200)
            break

        if check_goal(state, world):
            exit_code = 0
            reason = "goal_reached"
            success = True
            draw_scene(screen, scenario, world, state, waypoints, current_control, f"Success at t={total_time:.1f}s", overlay)
            pygame.display.flip()
            pygame.time.wait(1200)
            break

        draw_scene(screen, scenario, world, state, waypoints, current_control, f"Flight view | map={args.map}", overlay)
        pygame.display.flip()
        clock.tick(60)

    metrics = build_metrics(
        success=success,
        reason=reason,
        duration=total_time,
        trail=trail,
        controls=controls,
        min_clearance=min_clearance if min_clearance != float("inf") else 0.0,
        replans=0,
        path_waypoints=len(waypoints),
        dt=dt,
    )
    if args.report_dir:
        report_dir = Path(args.report_dir)
        save_summary(
            report_dir,
            scenario=scenario,
            metrics=metrics,
            waypoints=waypoints,
            trail=trail,
            states=state_trace,
            controls=control_trace,
        )
        save_screen_if_requested(screen, report_dir, "final_frame.png")
    return exit_code


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Rocket assignment simulator")
    parser.add_argument("--map", default="static_intro", choices=list_scenarios(), help="Scenario name")
    parser.add_argument("--seed", type=int, default=0, help="Seed used for seeded scenario families")
    parser.add_argument("--mode", choices=["plan", "flight", "snapshot"], default="flight")
    parser.add_argument("--student-lib", default="src/librocket.so")
    parser.add_argument("--snapshot-time", type=float, default=8.0, help="Time used in snapshot mode")
    parser.add_argument("--max-time", type=float, default=100.0, help="Maximum episode duration in seconds")
    parser.add_argument("--report-dir", help="If set, export a summary report and final view")
    parser.add_argument("--show-safety", action="store_true", help="Draw safety margins around obstacles")
    parser.add_argument("--show-prediction", action="store_true", help="Draw obstacle motion predictions")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    pygame.init()
    scenario = get_scenario(args.map, args.seed)
    screen = pygame.display.set_mode((scenario.width, scenario.height))
    pygame.display.set_caption("Rocket Control Assignment Simulator")

    try:
        if args.mode == "snapshot":
            return run_snapshot_mode(screen, args)

        student_lib = Path(args.student_lib)
        if not student_lib.exists():
            print(f"Student library not found: {student_lib}", file=sys.stderr)
            print("Build it with: make src", file=sys.stderr)
            return 1

        student = StudentLibrary(student_lib)
        if args.mode == "plan":
            return run_plan_mode(screen, student, args)
        return run_flight_mode(screen, student, args)
    finally:
        pygame.quit()


if __name__ == "__main__":
    raise SystemExit(main())
