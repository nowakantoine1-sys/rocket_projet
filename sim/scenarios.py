from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass
class Obstacle:
    x: float
    y: float
    radius: float
    shape: str = "circle"
    sides: int = 8
    rotation: float = 0.0
    irregularity: float = 0.12
    vx: float = 0.0
    vy: float = 0.0
    moving: bool = False
    behavior: str = "static"
    anchor_x: float | None = None
    anchor_y: float | None = None
    amplitude_x: float = 0.0
    amplitude_y: float = 0.0
    period: float = 1.0
    phase: float = 0.0
    label: str = ""


@dataclass
class Scenario:
    name: str
    width: int
    height: int
    start: tuple[float, float]
    goal: tuple[float, float]
    rocket_radius: float
    obstacles: list[Obstacle]
    description: str
    difficulty: str
    seed: int = 0


def _base_scenario(
    name: str,
    *,
    start: tuple[float, float],
    goal: tuple[float, float],
    obstacles: list[Obstacle],
    description: str,
    difficulty: str,
    seed: int = 0,
) -> Scenario:
    return Scenario(
        name=name,
        width=1200,
        height=800,
        start=start,
        goal=goal,
        rocket_radius=18,
        obstacles=obstacles,
        description=description,
        difficulty=difficulty,
        seed=seed,
    )


def build_static_intro(seed: int = 0) -> Scenario:
    return _base_scenario(
        "static_intro",
        start=(110, 700),
        goal=(1080, 140),
        obstacles=[
            Obstacle(360, 610, 60, shape="polygon", sides=7, rotation=0.2),
            Obstacle(620, 450, 78, shape="polygon", sides=9, rotation=0.6, irregularity=0.18),
            Obstacle(900, 255, 68, shape="circle"),
        ],
        description="Introductory static map with three large asteroids.",
        difficulty="intro",
        seed=seed,
    )


def build_empty_debug(seed: int = 0) -> Scenario:
    return _base_scenario(
        "empty_debug",
        start=(140, 680),
        goal=(1060, 140),
        obstacles=[],
        description="Empty map for debugging controller alignment, thrust, and waypoint tracking.",
        difficulty="debug",
        seed=seed,
    )


def build_narrow_passage(seed: int = 0) -> Scenario:
    return _base_scenario(
        "narrow_passage",
        start=(110, 700),
        goal=(1060, 130),
        obstacles=[
            Obstacle(230, 620, 112, shape="polygon", sides=8, rotation=0.18),
            Obstacle(255, 260, 102, shape="polygon", sides=7, rotation=0.72, irregularity=0.2),
            Obstacle(980, 540, 108, shape="polygon", sides=9, rotation=0.28),
            Obstacle(965, 245, 102, shape="polygon", sides=10, rotation=0.92),
            Obstacle(640, 430, 54, shape="circle"),
        ],
        description="Side-loaded asteroids force a central passage with a few detours.",
        difficulty="intermediate",
        seed=seed,
    )


def build_moving_gate(seed: int = 0) -> Scenario:
    return _base_scenario(
        "moving_gate",
        start=(120, 680),
        goal=(1100, 120),
        obstacles=[
            Obstacle(330, 520, 70, shape="polygon", sides=8, rotation=0.1),
            Obstacle(
                620,
                320,
                55,
                shape="polygon",
                sides=6,
                rotation=0.4,
                moving=True,
                behavior="patrol_vertical",
                anchor_x=620,
                anchor_y=320,
                amplitude_y=230,
                period=15.0,
                label="gate_top",
            ),
            Obstacle(
                620,
                560,
                55,
                shape="polygon",
                sides=6,
                rotation=1.0,
                moving=True,
                behavior="patrol_vertical",
                anchor_x=620,
                anchor_y=560,
                amplitude_y=130,
                period=8.0,
                phase=math.pi,
                label="gate_bottom",
            ),
            Obstacle(920, 300, 85, shape="polygon", sides=9, rotation=0.35, irregularity=0.16),
        ],
        description="Dynamic gate that repeatedly opens and closes.",
        difficulty="dynamic",
        seed=seed,
    )


def build_patrol_crossing(seed: int = 0) -> Scenario:
    return _base_scenario(
        "patrol_crossing",
        start=(100, 690),
        goal=(1080, 140),
        obstacles=[
            Obstacle(320, 520, 60, shape="polygon", sides=7, rotation=0.5),
            Obstacle(
                540,
                410,
                46,
                shape="polygon",
                sides=5,
                rotation=0.8,
                moving=True,
                behavior="patrol_horizontal",
                anchor_x=640,
                anchor_y=410,
                amplitude_x=310,
                period=10.0,
                label="crossing_a",
            ),
            Obstacle(
                740,
                510,
                46,
                shape="polygon",
                sides=5,
                rotation=0.3,
                moving=True,
                behavior="patrol_diagonal",
                anchor_x=740,
                anchor_y=510,
                amplitude_x=430,
                amplitude_y=380,
                period=9.0,
                phase=math.pi / 2.0,
                label="crossing_b",
            ),
            Obstacle(
                890,
                250,
                52,
                shape="polygon",
                sides=8,
                rotation=0.1,
                moving=True,
                behavior="orbit",
                anchor_x=890,
                anchor_y=250,
                amplitude_x=210,
                amplitude_y=150,
                period=10.0,
                label="orbiting_guard",
            ),
        ],
        description="Crossing patrol patterns force online adaptation.",
        difficulty="dynamic",
        seed=seed,
    )


SCENARIO_BUILDERS = {
    "empty_debug": build_empty_debug,
    "static_intro": build_static_intro,
    "narrow_passage": build_narrow_passage,
    "moving_gate": build_moving_gate,
    "patrol_crossing": build_patrol_crossing,
}


def list_scenarios() -> list[str]:
    return list(SCENARIO_BUILDERS)


def get_scenario(name: str, seed: int | None = None) -> Scenario:
    if name not in SCENARIO_BUILDERS:
        available = ", ".join(list_scenarios())
        raise ValueError(f"Unknown map '{name}'. Available maps: {available}")
    builder = SCENARIO_BUILDERS[name]
    return builder(0 if seed is None else seed)
