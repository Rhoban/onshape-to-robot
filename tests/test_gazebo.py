"""
The SDF exports of all the recorded robots, loaded and simulated in Gazebo Sim.

These tests are skipped if Gazebo (gz) is not installed. The Gazebo job of the
workflow sets O2R_REQUIRE_GAZEBO, so that a broken Gazebo installation makes
them fail instead.
"""

from __future__ import annotations

import contextlib
import io
import os
import re
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from export_case import load_cases
from helpers import run_cli

CASES = load_cases()
EXPECTED_DIR = Path(__file__).parent / "expected"
BULLET_FEATHERSTONE = "gz-physics-bullet-featherstone-plugin"
# The default physics engine (DART) doesn't support mimic constraints (they are
# checked with Bullet Featherstone)
DART_LIMITATION = "does not support mimic constraints"


def require_gazebo():
    if shutil.which("gz") is None:
        if os.environ.get("O2R_REQUIRE_GAZEBO"):
            pytest.fail("Gazebo (gz) not found, but O2R_REQUIRE_GAZEBO is set")
        pytest.skip("Gazebo (gz) not installed")


def export_sdf(tmp_path: Path, case_name: str) -> Path:
    """Exports the case as the model "robot" in tmp_path/models"""
    if (EXPECTED_DIR / case_name / "robot.sdf.error").exists():
        pytest.skip("the SDF export of this case is expected to fail")
    models = tmp_path / "models"
    with contextlib.redirect_stdout(io.StringIO()):
        run_cli(
            case_name,
            models / "robot",
            {"output_format": "sdf", "robot_name": "robot"},
        )
    return models


def write_world(tmp_path: Path, engine: str | None = None, gravity: bool = True):
    physics = ""
    if engine:
        physics = (
            '<plugin filename="gz-sim-physics-system" '
            'name="gz::sim::systems::Physics">'
            f"<engine><filename>{engine}</filename></engine></plugin>"
        )
    world = tmp_path / "world.sdf"
    world.write_text(
        '<?xml version="1.0" ?><sdf version="1.7"><world name="test">'
        + physics
        + ("" if gravity else "<gravity>0 0 0</gravity>")
        + "<include><uri>model://robot</uri></include></world></sdf>"
    )
    return world


def gazebo_errors(tmp_path: Path, models: Path, options: list[str]) -> list[str]:
    """Runs 100 iterations of the simulation, returns the error lines"""
    world = write_world(tmp_path)
    result = subprocess.run(
        ["gz", "sim", "-s", "-r", "--iterations", "100", "-v", "3", *options]
        + [str(world)],
        capture_output=True,
        text=True,
        timeout=180,
        env={**os.environ, "GZ_SIM_RESOURCE_PATH": str(models)},
    )
    log = re.sub(r"\x1b\[[0-9;]*m", "", result.stdout + result.stderr)
    assert "Failed to load a world" not in log, log
    # Names used twice in a model are only warnings, but break the model
    return [
        line
        for line in log.splitlines()
        if "[Err]" in line or "Non-unique name" in line
    ]


def has_mimic(models: Path) -> bool:
    return "<mimic" in (models / "robot" / "robot.sdf").read_text()


def root_links(models: Path) -> list[str]:
    """Links that are not the child of a joint (other than to the world)"""
    model = ET.parse(models / "robot" / "robot.sdf").getroot().find("model")
    children = {
        joint.find("child").text
        for joint in model.findall("joint")
        if joint.find("parent").text != "world"
    }
    return [
        link.get("name")
        for link in model.findall("link")
        if link.get("name") not in children
    ]


@pytest.mark.parametrize("case", CASES, ids=[case["name"] for case in CASES])
def test_sdf_loads_and_simulates_in_gazebo(tmp_path, case):
    """Every model loads and simulates in Gazebo (default engine) without error"""
    require_gazebo()
    models = export_sdf(tmp_path, case["name"])
    errors = gazebo_errors(tmp_path, models, [])
    errors = [line for line in errors if DART_LIMITATION not in line]
    assert errors == []


@pytest.mark.parametrize("case", CASES, ids=[case["name"] for case in CASES])
def test_sdf_mimic_joints_in_gazebo(tmp_path, case):
    """Models with mimic joints load in Gazebo with an engine supporting them"""
    require_gazebo()
    models = export_sdf(tmp_path, case["name"])
    if not has_mimic(models):
        pytest.skip("no mimic joint")
    if len(root_links(models)) > 1:
        pytest.skip("Bullet Featherstone doesn't support several trees in a model")
    assert (
        gazebo_errors(tmp_path, models, ["--physics-engine", BULLET_FEATHERSTONE]) == []
    )


# Drives a joint with a velocity, prints the positions of the joints after the
# given number of steps (run with a Python that has the Gazebo bindings)
DRIVE_SCRIPT = """
import sys
from gz.sim8 import TestFixture, World, world_entity, Model, Joint
world, leader, steps = sys.argv[1], sys.argv[2], int(sys.argv[3])
names = sys.argv[4:]
fixture = TestFixture(world)
positions = {}
def joints(ecm):
    model = Model(World(world_entity(ecm)).model_by_name(ecm, "robot"))
    return {name: Joint(model.joint_by_name(ecm, name)) for name in names}
def pre_update(info, ecm):
    for joint in joints(ecm).values():
        joint.enable_position_check(ecm, True)
    joints(ecm)[leader].set_velocity(ecm, [0.5])
def post_update(info, ecm):
    for name, joint in joints(ecm).items():
        positions[name] = (joint.position(ecm) or [float("nan")])[0]
fixture.on_pre_update(pre_update)
fixture.on_post_update(post_update)
fixture.finalize()
fixture.server().run(True, steps, False)
print(" ".join(f"{name}={positions[name]}" for name in names))
"""


def gazebo_python() -> str:
    """A Python with the Gazebo bindings (gz.sim8)"""
    python = os.environ.get("O2R_GZ_PYTHON", sys.executable)
    result = subprocess.run([python, "-c", "import gz.sim8"], capture_output=True)
    if result.returncode != 0:
        if os.environ.get("O2R_REQUIRE_GAZEBO"):
            pytest.fail(f"The Gazebo Python bindings are not available in {python}")
        pytest.skip("the Gazebo Python bindings (gz.sim8) are not available")
    return python


def test_gear_relations_move_in_gazebo(tmp_path):
    """
    In features-mechanisms, gear_a2 follows gear_a1 (ratio -2) and gear_b2
    follows gear_b1 (ratio 3): driving the leaders in Gazebo moves the followers
    """
    require_gazebo()
    python = gazebo_python()
    models = export_sdf(tmp_path, "features-mechanisms")
    world = write_world(tmp_path, BULLET_FEATHERSTONE, gravity=False)
    script = tmp_path / "drive.py"
    script.write_text(DRIVE_SCRIPT)
    for leader, follower, ratio in [
        ("gear_a1", "gear_a2", -2),
        ("gear_b1", "gear_b2", 3),
    ]:
        result = subprocess.run(
            [python, str(script), str(world), leader, "500", leader, follower],
            capture_output=True,
            text=True,
            timeout=180,
            env={**os.environ, "GZ_SIM_RESOURCE_PATH": str(models)},
        )
        positions = dict(
            item.split("=") for item in result.stdout.strip().splitlines()[-1].split()
        )
        assert float(positions[leader]) == pytest.approx(0.25, abs=0.01)
        assert float(positions[follower]) == pytest.approx(
            ratio * float(positions[leader]), rel=0.01
        )
