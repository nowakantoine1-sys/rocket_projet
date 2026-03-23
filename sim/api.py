from __future__ import annotations

import ctypes
from pathlib import Path


MAX_OBSTACLES = 128
MAX_WAYPOINTS = 256
MAX_GRAPH_NODES = 320
MAX_GRAPH_EDGES = 2048


class Vec2(ctypes.Structure):
    _fields_ = [("x", ctypes.c_double), ("y", ctypes.c_double)]


class Obstacle(ctypes.Structure):
    _fields_ = [
        ("center", Vec2),
        ("velocity", Vec2),
        ("radius", ctypes.c_double),
        ("is_moving", ctypes.c_int),
    ]


class RocketState(ctypes.Structure):
    _fields_ = [
        ("x", ctypes.c_double),
        ("y", ctypes.c_double),
        ("vx", ctypes.c_double),
        ("vy", ctypes.c_double),
        ("theta", ctypes.c_double),
        ("omega", ctypes.c_double),
        ("mass", ctypes.c_double),
    ]


class PlanningProblem(ctypes.Structure):
    _fields_ = [
        ("width", ctypes.c_double),
        ("height", ctypes.c_double),
        ("start", Vec2),
        ("goal", Vec2),
        ("state", RocketState),
        ("start_heading", ctypes.c_double),
        ("start_speed", ctypes.c_double),
        ("cruise_speed", ctypes.c_double),
        ("rocket_radius", ctypes.c_double),
        ("obstacle_count", ctypes.c_int),
        ("obstacles", Obstacle * MAX_OBSTACLES),
    ]


class Trajectory(ctypes.Structure):
    _fields_ = [
        ("waypoint_count", ctypes.c_int),
        ("waypoints", Vec2 * MAX_WAYPOINTS),
        ("graph_node_count", ctypes.c_int),
        ("graph_nodes", Vec2 * MAX_GRAPH_NODES),
        ("graph_edge_count", ctypes.c_int),
        ("graph_edges", (ctypes.c_int * 2) * MAX_GRAPH_EDGES),
    ]


class ControlInput(ctypes.Structure):
    _fields_ = [
        ("state", RocketState),
        ("rocket_radius", ctypes.c_double),
        ("goal", Vec2),
        ("target_waypoint", Vec2),
        ("target_velocity", Vec2),
        ("waypoint_index", ctypes.c_int),
        ("waypoint_count", ctypes.c_int),
        ("waypoints", Vec2 * MAX_WAYPOINTS),
        ("obstacle_count", ctypes.c_int),
        ("obstacles", Obstacle * MAX_OBSTACLES),
    ]


class ControlOutput(ctypes.Structure):
    _fields_ = [
        ("main_throttle", ctypes.c_double),
        ("left_booster", ctypes.c_double),
        ("right_booster", ctypes.c_double),
    ]


class StudentLibrary:
    def __init__(self, path: str | Path) -> None:
        lib_path = Path(path)
        self.lib = ctypes.CDLL(str(lib_path))
        self.lib.generate_trajectory.argtypes = [
            ctypes.POINTER(PlanningProblem),
            ctypes.POINTER(Trajectory),
        ]
        self.lib.generate_trajectory.restype = None
        self.lib.controller_step.argtypes = [
            ctypes.POINTER(ControlInput),
            ctypes.POINTER(ControlOutput),
        ]
        self.lib.controller_step.restype = None

    def generate_trajectory(self, problem: PlanningProblem) -> Trajectory:
        trajectory = Trajectory()
        self.lib.generate_trajectory(ctypes.byref(problem), ctypes.byref(trajectory))
        return trajectory

    def controller_step(self, control_input: ControlInput) -> ControlOutput:
        output = ControlOutput()
        self.lib.controller_step(ctypes.byref(control_input), ctypes.byref(output))
        return output
