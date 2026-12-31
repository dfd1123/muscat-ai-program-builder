"""Robot models recorded for the tests and evals. They live in testdata/models, outside py/, so the plugin does not ship them."""

import json
from functools import lru_cache
from pathlib import Path

import reach

MODELS = Path(__file__).resolve().parent.parent / "testdata" / "models"
# joint values and the TCP pose the RBY2 arm controllers reported for them (sim): what an arm's cartesian frame is read from
RBY2_READING = {"right": ([10, -30, 20, -70, 30, 40, -20], [345.46, -439.381, -625.324, -64.096, 4.923, 59.677]),
                "left": ([-15, 25, -10, -60, -20, 30, 15], [578.079, 430.465, -509.026, 66.564, -24.852, -50.453])}


@lru_cache
def _files(name: str):
    d = MODELS / name
    robot = json.loads((d / "robot.json").read_text())
    read = lambda f: json.loads((d / f).read_text()) if (d / f).exists() else None  # noqa: E731
    return (d / f"{robot['urdf']}.urdf").read_text(), robot, read("spheres.json"), read("points.json")


def robot(name: str) -> dict:
    return _files(name)[1]


def load(name: str, shapes: bool = True) -> reach.Model:
    """A fresh model (its own caches and frames)."""
    urdf, robot, spheres, points = _files(name)
    return reach.Model(urdf, robot, spheres if shapes else None, points if shapes else None)


_FOR: dict = {}


def model_for(robot: dict) -> reach.Model | None:
    """What models.kinematics gives on a robot, from the recorded files: the model of the robot this dict describes (None
    when its URDF was not recorded). RBY2's arm frames are read as on a robot that has answered once."""
    name = (robot or {}).get("urdf")
    if not name or not (MODELS / name).is_dir():
        return None
    key = json.dumps(robot, sort_keys=True)
    if key not in _FOR:
        urdf, _, spheres, points = _files(name)
        m = _FOR[key] = reach.Model(urdf, robot, spheres, points)
        for arm, (joints, pose) in RBY2_READING.items() if name == "rby2c" else ():
            assert m.observe(arm, joints, pose)
    return _FOR[key]


@lru_cache
def rby2() -> reach.Model:
    """RBY2 (AMR, lift / torso, two 7-axis arms) with its arm frames read, shared by the tests that only plan with it."""
    m = load("rby2c")
    for arm, (joints, pose) in RBY2_READING.items():
        assert m.observe(arm, joints, pose)
    return m


@lru_cache
def rb5() -> reach.Model:
    """A lone 7-axis arm (C500920, rb5_850e_7axis) with no collision shapes: URDF limits, no frame read."""
    return load("rb5_850e_7axis")
