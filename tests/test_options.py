"""
Tests of the config.json entries and of the command line options, on recorded
robots (see cases.json): each test checks the documented effect of an option.
"""

from __future__ import annotations

import re
import shutil
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest

from helpers import load_mujoco, make_config, part, run_cli, two_links, write_stl

from onshape_to_robot.robot import Joint, Link, Robot


def export(tmp_path: Path, case: str, output_format: str, **entries) -> Path:
    """Exports a recorded case with additional config.json entries"""
    directory = tmp_path / case
    run_cli(case, directory, {"output_format": output_format, **entries})
    return (
        directory
        / f"robot.{ {'urdf': 'urdf', 'sdf': 'sdf', 'mujoco': 'xml'}[output_format] }"
    )


def urdf(path: Path) -> ET.Element:
    return ET.parse(path).getroot()


def part_names(path: Path) -> list:
    return re.findall(r"<!-- Part (\S+) -->", path.read_text(encoding="utf-8"))


def link_masses(root: ET.Element) -> dict:
    return {
        link.get("name"): float(link.find("inertial/mass").get("value"))
        for link in root.findall("link")
        if link.find("inertial/mass") is not None
    }


# ------------------------------------------------------------------- parts
def test_ignore(tmp_path):
    reference = urdf(export(tmp_path / "ref", "quadruped", "urdf"))
    root = urdf(export(tmp_path, "quadruped", "urdf", ignore={"horn*": "all"}))
    text = ET.tostring(root, encoding="unicode")
    assert "horn" in ET.tostring(reference, encoding="unicode")
    assert "horn" not in text


def test_ignore_collision_only_with_exception(tmp_path):
    ignore = {"*": "collision", "!body": "collision"}
    root = urdf(export(tmp_path, "quadruped", "urdf", ignore=ignore))
    collisions = [
        mesh.get("filename")
        for mesh in root.iter("mesh")
        if mesh in [m for c in root.iter("collision") for m in c.iter("mesh")]
    ]
    visuals = [m.get("filename") for v in root.iter("visual") for m in v.iter("mesh")]
    assert collisions and all(f.endswith("/body.stl") for f in collisions)
    assert len(visuals) > len(collisions)


def test_color(tmp_path):
    root = urdf(export(tmp_path, "quadruped", "urdf", color=[1, 0, 0, 1]))
    colors = {color.get("rgba") for color in root.iter("color")}
    assert colors == {"1 0 0 1"}


@pytest.mark.parametrize("output_format", ["urdf", "sdf", "mujoco"])
def test_color_without_alpha(tmp_path, output_format):
    path = export(tmp_path, "quadruped", output_format, color=[1, 0, 0])
    text = path.read_text(encoding="utf-8")
    colors = set(re.findall(r'(?:rgba="|<diffuse>)([^"<]*)', text))
    assert colors == {"1 0 0 1"}


def test_no_dynamics(tmp_path):
    root = urdf(export(tmp_path, "quadruped", "urdf", no_dynamics=True))
    assert set(link_masses(root).values()) == {0.0}


def test_include_configuration_suffix(tmp_path):
    with_suffix = part_names(export(tmp_path / "a", "spm", "urdf"))
    without = part_names(
        export(tmp_path / "b", "spm", "urdf", include_configuration_suffix=False)
    )
    assert len(with_suffix) == len(without)
    # Configured parts (e.g. library screws, with a long configuration hashed
    # in their name) lose their configuration suffix
    assert any(re.search(r"_[0-9a-f]{32}", name) for name in with_suffix)
    assert not any(re.search(r"_[0-9a-f]{32}", name) for name in without)


def test_draw_frames(tmp_path):
    """
    The part placing a frame_ (here the marker of planar-2dof) is exported
    when draw_frames is enabled, and the frame is still exported
    """
    without = export(tmp_path / "a", "planar-2dof", "urdf")
    with_frames = export(tmp_path / "b", "planar-2dof", "urdf", draw_frames=True)
    added = set(part_names(with_frames)) - set(part_names(without))
    assert added == {"frame"}

    def frames(path):
        return {
            j.get("name")
            for j in urdf(path).findall("joint")
            if j.get("name").endswith("_frame")
        }

    assert frames(with_frames) == frames(without) != set()


# ------------------------------------------------------------------- joints
def test_ignore_limits(tmp_path):
    root = urdf(export(tmp_path, "megabot", "urdf", ignore_limits=True))
    limits = {
        (joint.find("limit").get("lower"), joint.find("limit").get("upper"))
        for joint in root.findall("joint")
        if joint.get("type") == "revolute"
    }
    # Only the default limits (+/- pi, rounded to round_decimals)
    assert limits == {("-3.14159265359", "3.14159265359")}


def test_joint_properties_urdf(tmp_path):
    properties = {
        "*": {"max_effort": 20, "max_velocity": 6},
        "leg1_a": {"limits": [-0.5, 0.5], "friction": 0.3, "damping": 0.2},
        "leg1_b": {"damping": 0.1},
    }
    root = urdf(export(tmp_path, "quadruped", "urdf", joint_properties=properties))
    joints = {joint.get("name"): joint for joint in root.findall("joint")}
    limit = joints["leg1_a"].find("limit")
    assert (limit.get("effort"), limit.get("velocity")) == ("20", "6")
    assert (limit.get("lower"), limit.get("upper")) == ("-0.5", "0.5")
    assert joints["leg1_a"].find("dynamics").attrib == {"friction": "0.3", "damping": "0.2"}
    assert joints["leg1_b"].find("dynamics").attrib == {"damping": "0.1"}
    assert joints["leg2_a"].find("dynamics") is None
    assert joints["leg2_a"].find("limit").get("effort") == "20"


@pytest.mark.parametrize("joint_type", ["revolute", "continuous", "prismatic"])
def test_urdf_friction_and_damping_are_read(tmp_path, joint_type):
    """
    The friction was in a tag that doesn't exist in URDF, and was ignored when
    loading the robot: checks the values read by MuJoCo
    """
    mujoco = pytest.importorskip("mujoco")
    from onshape_to_robot.exporter_urdf import ExporterURDF

    robot = two_links(joint_type)
    for link in robot.links:
        link.parts = [part(f"{link.name}_part")]
    robot.joints[0].properties = {"friction": 0.3, "damping": 0.2}

    xml_text = ExporterURDF(make_config(tmp_path)).build(robot)
    model = mujoco.MjModel.from_xml_string(xml_text)
    assert model.dof_frictionloss.tolist() == [0.3]
    assert model.dof_damping.flatten().tolist() == [0.2]


def test_joint_properties_mujoco(tmp_path):
    properties = {
        "leg1_*": {"type": "velocity", "kv": 5, "forcerange": 2},
        "leg2_a": {"actuated": False},
        "leg3_a": {"damping": 0.5, "armature": 0.01},
    }
    path = export(tmp_path, "quadruped", "mujoco", joint_properties=properties)
    text = path.read_text()
    assert len(re.findall(r'<velocity [^>]*joint="leg1_', text)) == 3
    assert 'forcerange="-2 2"' in text
    assert 'joint="leg2_a"' not in text
    assert re.search(r'<joint [^>]*name="leg3_a"[^>]*damping="0.5"', text)
    load_mujoco(path)


def test_joint_properties_mujoco_friction_constraint(tmp_path):
    """
    solreffriction and solimpfriction set how rigidly MuJoCo enforces the dry
    friction (frictionloss) of a joint
    """
    properties = {
        "leg3_a": {
            "frictionloss": 0.2,
            "solreffriction": "0.004 1",
            "solimpfriction": "0.99 0.999 0.001",
        }
    }
    path = export(tmp_path, "quadruped", "mujoco", joint_properties=properties)
    joint = re.search(r'<joint [^>]*name="leg3_a"[^>]*>', path.read_text()).group(0)
    assert 'solreffriction="0.004 1"' in joint
    assert 'solimpfriction="0.99 0.999 0.001"' in joint

    model = load_mujoco(path)
    if model is not None:
        dof = model.jnt_dofadr[model.joint("leg3_a").id]
        assert model.dof_solref[dof] == pytest.approx([0.004, 1])
        assert model.dof_solimp[dof][:3] == pytest.approx([0.99, 0.999, 0.001])


def test_joint_properties_mujoco_lists(tmp_path):
    """Values with several numbers can be given as lists in config.json"""
    properties = {
        "leg3_a": {"solreffriction": [0.004, 1], "solimpfriction": [0.99, 0.999, 0.001]}
    }
    path = export(tmp_path, "quadruped", "mujoco", joint_properties=properties)
    joint = re.search(r'<joint [^>]*name="leg3_a"[^>]*>', path.read_text()).group(0)
    assert 'solreffriction="0.004 1"' in joint
    assert 'solimpfriction="0.99 0.999 0.001"' in joint
    load_mujoco(path)


def test_joint_properties_mujoco_friction_doesnt_creep(tmp_path):
    """
    The quadruped standing on the floor, its joints only held by their
    friction: with stiffer friction constraints, they creep much less
    """
    mujoco = pytest.importorskip("mujoco")

    def creep(properties: dict) -> float:
        default = {"actuated": False, "frictionloss": 2.0, **properties}
        path = export(
            tmp_path / str(len(properties)),
            "quadruped",
            "mujoco",
            joint_properties={"default": default},
        )
        model = mujoco.MjModel.from_xml_path(str(path.parent / "scene.xml"))
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        hinges = [
            model.jnt_qposadr[j]
            for j in range(model.njnt)
            if model.jnt_type[j] == mujoco.mjtJoint.mjJNT_HINGE
        ]
        start = data.qpos[hinges].copy()
        for _ in range(round(3 / model.opt.timestep)):
            mujoco.mj_step(model, data)
        return np.abs(data.qpos[hinges] - start).max()

    soft = creep({})
    stiff = creep({"solreffriction": "0.004 1", "solimpfriction": "0.99 0.999 0.001"})
    assert stiff < soft / 10


def test_ball_to_euler(tmp_path):
    from onshape_to_robot.exporter_urdf import ExporterURDF
    from onshape_to_robot.processor_ball_to_euler import ProcessorBallToEuler

    config = make_config(tmp_path, ball_to_euler=True, ball_to_euler_order="zyx")
    robot = Robot("r")
    a, b = Link("a"), Link("b")
    robot.links, robot.base_links = [a, b], [a]
    robot.joints = [Joint("hip", Joint.BALL, a, b, np.eye(4))]
    ProcessorBallToEuler(config).process(robot)
    assert [joint.name for joint in robot.joints] == ["hip_z", "hip_y", "hip_x"]
    assert {joint.joint_type for joint in robot.joints} == {Joint.REVOLUTE}
    # The URDF export now works
    ET.fromstring(ExporterURDF(config).build(robot))


def joint_names(path: Path) -> set:
    return {
        joint.get("name")
        for joint in urdf(path).findall("joint")
        if not joint.get("name").endswith("_frame")
    }


def test_rename_dofs(tmp_path):
    path = export(
        tmp_path, "quadruped", "urdf", rename_dofs={"leg1_a": "front_left_hip"}
    )
    names = joint_names(path)
    assert "front_left_hip" in names and "leg1_a" not in names
    assert "leg2_a" in names


def test_rename_dofs_regular_expression(tmp_path):
    rename = {r"leg(\d)_(.)": r"l\1_\2"}
    names = joint_names(export(tmp_path, "quadruped", "urdf", rename_dofs=rename))
    assert names == {f"l{leg}_{dof}" for leg in range(1, 5) for dof in "abc"}


def test_rename_dofs_first_matching_key_applies(tmp_path):
    rename = {"leg1_a": "first", r"leg1_(.)": r"second_\1"}
    names = joint_names(export(tmp_path, "quadruped", "urdf", rename_dofs=rename))
    assert "first" in names and "second_a" not in names
    assert {"second_b", "second_c"} <= names


def test_rename_dofs_used_by_joint_properties(tmp_path):
    path = export(
        tmp_path,
        "quadruped",
        "urdf",
        rename_dofs={"leg1_a": "front_left_hip"},
        joint_properties={"front_left_hip": {"max_effort": 7}},
    )
    joint = next(
        j for j in urdf(path).findall("joint") if j.get("name") == "front_left_hip"
    )
    assert joint.find("limit").get("effort") == "7"


def test_rename_dofs_unused_entry_warns(tmp_path, capsys):
    export(tmp_path, "quadruped", "urdf", rename_dofs={"no_such_dof": "x"})
    assert "matched no DOF" in capsys.readouterr().out


@pytest.mark.parametrize(
    "rename, error",
    [
        ({"leg(": "x"}, "invalid rename_dofs pattern"),
        ({"leg1_a": "same", "leg2_a": "same"}, "several DOFs are named same"),
        (["leg1_a"], "should be a dict"),
    ],
)
def test_rename_dofs_errors(tmp_path, rename, error):
    with pytest.raises(Exception, match=error):
        export(tmp_path, "quadruped", "urdf", rename_dofs=rename)


def test_joint_properties_sdf(tmp_path):
    properties = {
        "leg1_a": {
            "max_effort": 20,
            "max_velocity": 6,
            "friction": 0.3,
            "damping": 0.2,
        }
    }
    path = export(tmp_path, "quadruped", "sdf", joint_properties=properties)
    model = ET.parse(path).getroot().find("model")
    joint = next(j for j in model.findall("joint") if j.get("name") == "leg1_a")
    assert joint.find("axis/limit/effort").text == "20"
    assert joint.find("axis/limit/velocity").text == "6"
    assert joint.find("axis/dynamics/friction").text == "0.3"
    assert joint.find("axis/dynamics/damping").text == "0.2"


def test_mujoco_assets_directory_with_ampersand(tmp_path):
    directory = "R&D meshes"
    path = export(tmp_path, "quadruped", "mujoco", assets_directory=directory)
    assert ET.parse(path).find("compiler").get("meshdir") == directory
    load_mujoco(path)


def test_mujoco_actuator_ctrlrange(tmp_path):
    """A velocity actuator with explicit limits gets them as control range"""
    properties = {"leg1_a": {"type": "velocity", "limits": [-2, 2]}}
    text = export(
        tmp_path, "quadruped", "mujoco", joint_properties=properties
    ).read_text()
    actuator = re.search(r'<velocity [^>]*joint="leg1_a"[^>]*>', text).group(0)
    assert 'ctrlrange="-2 2"' in actuator
    position = re.search(r'<position [^>]*joint="leg2_a"[^>]*>', text).group(0)
    assert "ctrlrange" not in position


# ------------------------------------------------------------------- links
def test_use_fixed_links(tmp_path):
    root = urdf(export(tmp_path, "quadruped", "urdf", use_fixed_links=True))
    fixed = [j for j in root.findall("joint") if j.get("name").endswith("_fixed")]
    # One link (and fixed joint) per part
    assert len(fixed) == len(part_names(tmp_path / "quadruped" / "robot.urdf"))
    for link in root.findall("link"):
        assert len(link.findall("visual")) <= 1


def test_add_dummy_base_link(tmp_path):
    root = urdf(export(tmp_path, "quadruped", "urdf", add_dummy_base_link=True))
    children = {joint.find("child").get("link") for joint in root.findall("joint")}
    roots = [
        link.get("name")
        for link in root.findall("link")
        if link.get("name") not in children
    ]
    assert roots == ["base_link"]


@pytest.mark.parametrize("merge_stls", [True, "visual", "collision"])
def test_merge_stls(tmp_path, merge_stls):
    path = export(tmp_path, "quadruped", "mujoco", merge_stls=merge_stls)
    text = path.read_text()
    merged = re.findall(r'<mesh file="(merged/[^"]*)"', text)
    assert merged
    assert all((tmp_path / "quadruped" / "assets" / f).exists() for f in merged)
    if merge_stls is True:
        # A single visual and a single collision mesh per link
        bodies = re.findall(r"<body name=.*?(?=<body |</body>)", text, re.S)
        for body in bodies:
            assert len(re.findall(r'class="visual"', body)) <= 1
    load_mujoco(path)


def test_no_collision_meshes(tmp_path):
    root = urdf(export(tmp_path, "quadruped", "urdf", no_collision_meshes=True))
    assert root.find(".//collision") is None
    assert root.find(".//visual") is not None


def test_collisions_as_visual(tmp_path):
    ignore = {"*": "collision", "!body": "collision"}
    root = urdf(
        export(tmp_path, "quadruped", "urdf", ignore=ignore, collisions_as_visual=True)
    )
    visuals = [m.get("filename") for v in root.iter("visual") for m in v.iter("mesh")]
    collisions = [
        m.get("filename") for c in root.iter("collision") for m in c.iter("mesh")
    ]
    assert sorted(visuals) == sorted(collisions)


def test_set_zero_mass_to_fixed(tmp_path):
    """The base of irb6620 is fixed in the assembly"""
    root = urdf(export(tmp_path, "irb6620", "urdf", set_zero_mass_to_fixed=True))
    children = {joint.find("child").get("link") for joint in root.findall("joint")}
    base = next(
        link for link in root.findall("link") if link.get("name") not in children
    )
    assert float(base.find("inertial/mass").get("value")) == 0
    assert sum(link_masses(root).values()) > 0


# ------------------------------------------------------------------- exporters
def test_package_name(tmp_path):
    root = urdf(export(tmp_path, "quadruped", "urdf", package_name="my_robot"))
    files = {mesh.get("filename") for mesh in root.iter("mesh")}
    assert files and all(f.startswith("package://my_robot/assets/") for f in files)


@pytest.mark.parametrize("output_format", ["urdf", "sdf", "mujoco"])
def test_additional_xml(tmp_path, output_format):
    directory = tmp_path / "quadruped"
    directory.mkdir(parents=True)
    (directory / "extra.xml").write_text('<custom_tag value="42"/>')
    path = export(tmp_path, "quadruped", output_format, additional_xml="extra.xml")
    assert '<custom_tag value="42"/>' in path.read_text()


def test_equalities(tmp_path):
    """spm has closing_ mates, exported as MuJoCo equality constraints"""
    equalities = {"closing_*": {"solref": "0.002 1"}}
    path = export(tmp_path, "spm", "mujoco", equalities=equalities)
    constraints = re.findall(
        r"<(?:weld|connect) [^>]*>", path.read_text(encoding="utf-8")
    )
    assert constraints and all('solref="0.002 1"' in c for c in constraints)
    load_mujoco(path)


def mujoco_equalities(path: Path) -> list[dict]:
    root = ET.parse(path).getroot()
    return [dict(element.attrib) for element in root.find("equality")]


def test_equalities_are_stiff_by_default(tmp_path, capsys):
    """
    Closing constraints and relations are made stiffer than the MuJoCo defaults
    (closed loops drifted by about 1 cm), without warning
    """
    for case in "spm", "features-mechanisms":
        equalities = mujoco_equalities(export(tmp_path / case, case, "mujoco"))
        assert equalities
        for equality in equalities:
            assert equality["solref"] == "0.004 1"
            assert equality["solimp"] == "0.99 0.999 0.001"
    output = capsys.readouterr().out
    assert "written as equality constraints" in output
    assert "WARNING: the equality" not in output


def test_equalities_override_the_defaults(tmp_path, capsys):
    """
    An "equalities" entry overrides the default attributes (null removes one),
    and its key also matches the joints of the relations
    """
    equalities = {
        "closing_*": {"solref": "0.008 1", "solimp": None},
        "gear_a*": {"solref": "0.005 1"},
    }
    spm = mujoco_equalities(
        export(tmp_path / "spm", "spm", "mujoco", equalities=equalities)
    )
    assert all(e["solref"] == "0.008 1" and "solimp" not in e for e in spm)
    gears = {
        e["joint1"]: e
        for e in mujoco_equalities(
            export(
                tmp_path / "gears",
                "features-mechanisms",
                "mujoco",
                equalities=equalities,
            )
        )
    }
    assert gears["gear_a2"]["solref"] == "0.005 1"
    assert gears["gear_b2"]["solref"] == "0.004 1"
    assert gears["gear_a2"]["solimp"] == "0.99 0.999 0.001"


@pytest.mark.parametrize(
    "solref, message",
    [
        ("0.002 1", "4 equality constraint(s) with a solref time constant of 0.002 s"),
        ("0.02 1", "4 equality constraint(s) are soft"),
    ],
)
def test_equalities_warnings(tmp_path, capsys, solref, message):
    """
    A time constant below twice the time step, or a soft one, is warned (once
    for all the constraints of spm)
    """
    export(tmp_path, "spm", "mujoco", equalities={"*": {"solref": solref}})
    output = capsys.readouterr().out
    assert message in output
    assert output.count("WARNING: 4 equality") == 1


def test_equalities_timestep_of_additional_xml(tmp_path, capsys):
    """With a time step of 1 ms (in additional_xml), 0.002 s is allowed"""
    (tmp_path / "option.xml").write_text('<option timestep="0.001"/>')
    export(
        tmp_path,
        "spm",
        "mujoco",
        equalities={"*": {"solref": "0.002 1"}},
        additional_xml="../option.xml",
    )
    assert "equality constraint(s) with a solref" not in capsys.readouterr().out


def test_robot_name_and_output_filename(tmp_path):
    directory = tmp_path / "quadruped"
    entries = {
        "output_format": "urdf",
        "robot_name": "my_quad",
        "output_filename": "quad",
    }
    run_cli("quadruped", directory, entries)
    root = urdf(directory / "quad.urdf")
    assert root.get("name") == "my_quad"


def test_round_decimals(tmp_path):
    text = export(tmp_path, "quadruped", "urdf", round_decimals=3).read_text()
    xyz = re.findall(r'<origin xyz="([^"]*)"', text)
    numbers = [n for value in xyz for n in value.split()]
    assert numbers and all(len(n.split(".")[1]) <= 3 for n in numbers if "." in n)


SCAD = """
cube([10, 20, 30], center=true);
translate([0, 0, 20]) cylinder(r=5, h=10, center=true);
sphere(3);
"""


def scad_shapes(path: Path, output_format: str, node: str) -> dict:
    """Shapes of the given node (visual or collision): {kind: [sizes]}"""
    root = ET.parse(path).getroot()
    shapes = {"box": [], "cylinder": [], "sphere": []}
    for element in root.iter(node):
        for kind in shapes:
            for shape in element.iter(kind):
                if output_format == "urdf":
                    attributes = {
                        "box": ["size"],
                        "cylinder": ["length", "radius"],
                        "sphere": ["radius"],
                    }
                    shapes[kind].append(
                        " ".join(shape.get(a) for a in attributes[kind])
                    )
                else:
                    shapes[kind].append(" ".join(child.text for child in shape))
    return shapes


@pytest.mark.parametrize("output_format", ["urdf", "sdf"])
@pytest.mark.parametrize("as_visual", [False, True])
def test_use_scads_pure_shapes(tmp_path, output_format, as_visual):
    """
    Pure shapes from a .scad file, in URDF and SDF (MuJoCo is tested elsewhere),
    also as visuals with collisions_as_visual
    """
    if shutil.which("openscad") is None:
        pytest.skip("OpenSCAD not installed")
    directory = tmp_path / "quadruped"
    (directory / "assets").mkdir(parents=True)
    (directory / "assets" / "body.scad").write_text(SCAD)
    path = export(
        tmp_path,
        "quadruped",
        output_format,
        use_scads=True,
        collisions_as_visual=as_visual,
    )
    # body.stl is used by two parts, sizes are in meters
    expected = {
        "box": ["0.01 0.02 0.03"] * 2,
        "cylinder": ["0.01 0.005"] * 2,
        "sphere": ["0.003"] * 2,
    }
    assert scad_shapes(path, output_format, "collision") == expected
    visual = scad_shapes(path, output_format, "visual")
    assert visual == (expected if as_visual else {k: [] for k in expected})


def test_several_assemblies_without_assembly_name(tmp_path):
    """The document of subasm-robot contains several assemblies"""
    with pytest.raises(Exception, match="Multiple assemblies found"):
        export(tmp_path, "subasm-robot", "urdf", assembly_name=None)


def test_unknown_assembly_name(tmp_path):
    with pytest.raises(Exception, match="Unable to find required assembly"):
        export(tmp_path, "subasm-robot", "urdf", assembly_name="no such assembly")


# ------------------------------------------------------------------- geom_properties
def part_geoms(path: Path, part: str) -> list:
    """Attributes of the MuJoCo geoms of a part"""
    text = re.search(
        rf"<!-- Part {part} -->(.*?)(?=<!--|</body>|<body)", path.read_text(), re.S
    ).group(1)
    return [ET.fromstring(geom).attrib for geom in re.findall(r"<geom [^>]*/>", text)]


def assets(path: Path, tag: str) -> list:
    root = ET.parse(path).getroot()
    return [node.attrib for node in root.find("asset").iter(tag)]


@pytest.mark.parametrize("output_format", ["urdf", "sdf", "mujoco"])
def test_geom_properties(tmp_path, output_format):
    properties = {"body": {"collision": {"friction": "0.8"}}}
    path = export(tmp_path, "quadruped", output_format, geom_properties=properties)
    if output_format == "mujoco":
        geoms = part_geoms(path, "body")
        assert [g.get("friction") for g in geoms] == [None, "0.8"]
        load_mujoco(path)
    else:
        root = ET.parse(path).getroot()
        assert len(root.findall(".//collision/friction")) == 1


def test_geom_properties_override_type(tmp_path):
    """
    A mesh collision replaced with a capsule at the origin of the body: the
    type is overridden, and pos and quat are removed with null
    """
    collision = {
        "type": "capsule",
        "size": "0.01",
        "fromto": "0 0 0 0 0 0.02",
        "pos": None,
        "quat": None,
    }
    properties = {"body": {"collision": collision}}
    path = export(tmp_path, "quadruped", "mujoco", geom_properties=properties)
    visual, capsule = part_geoms(path, "body")
    assert visual["type"] == "mesh" and visual["mesh"] == "body"
    assert capsule == {
        "type": "capsule",
        "class": "collision",
        "material": "body_material",
        "size": "0.01",
        "fromto": "0 0 0 0 0 0.02",
    }
    load_mujoco(path)


def test_geom_properties_replace_both_geometries(tmp_path):
    """Without visual/collision, the properties apply to both geoms; a mesh
    that is no longer used is not in the assets"""
    properties = {"body*": {"type": "box", "size": "0.05 0.05 0.01"}}
    path = export(tmp_path, "quadruped", "mujoco", geom_properties=properties)
    for part in ["body", "body_2"]:
        geoms = part_geoms(path, part)
        assert [(g["class"], g["type"]) for g in geoms] == [
            ("visual", "box"),
            ("collision", "box"),
        ]
        assert all("mesh" not in g and "pos" in g for g in geoms)
    assert "body.stl" not in [mesh["file"] for mesh in assets(path, "mesh")]
    assert "body_material" in [m["name"] for m in assets(path, "material")]
    load_mujoco(path)


def test_geom_properties_list(tmp_path):
    """
    A list adds a geom per entry. Dicts of other patterns are merged into its
    entries, whether they come before or after it
    """
    properties = {
        "*": {"collision": {"friction": "0.5"}},
        "body": {
            "collision": [
                {"type": "sphere", "size": "0.02", "pos": "0 0 0.01", "quat": None},
                {"type": "box", "size": "0.03 0.03 0.01"},
                {},
            ]
        },
        "bod?": {"collision": {"condim": "4"}},
    }
    path = export(tmp_path, "quadruped", "mujoco", geom_properties=properties)
    visual, sphere, box, mesh = part_geoms(path, "body")
    assert visual["type"] == "mesh" and "friction" not in visual
    assert {k: sphere[k] for k in ["type", "size", "pos"]} == {
        "type": "sphere",
        "size": "0.02",
        "pos": "0 0 0.01",
    }
    assert "quat" not in sphere and "pos" in box and "quat" in box
    assert box["type"] == "box" and mesh["type"] == "mesh" and mesh["mesh"] == "body"
    for geom in (sphere, box, mesh):
        assert geom["friction"] == "0.5" and geom["condim"] == "4"
    # Other parts are not affected
    assert [g["type"] for g in part_geoms(path, "body_2")] == ["mesh", "mesh"]
    load_mujoco(path)


def test_geom_properties_list_with_convert(tmp_path):
    directory = tmp_path / "quadruped"
    run_cli("quadruped", directory, {"output_format": "mujoco"}, "--retrieve")
    properties = {"body": {"collision": [{"type": "sphere", "size": "0.02"}] * 2}}
    entries = {"output_format": "mujoco", "geom_properties": properties}
    run_cli("quadruped", directory, entries, "--convert")
    types = [g["type"] for g in part_geoms(directory / "robot.xml", "body")]
    assert types == ["mesh", "sphere", "sphere"]


@pytest.mark.parametrize("output_format", ["urdf", "sdf"])
def test_geom_properties_list_in_urdf_and_sdf(tmp_path, output_format):
    properties = {"body": {"collision": [{"friction": "0.8"}]}}
    with pytest.raises(Exception, match="only supported by the MuJoCo export"):
        export(tmp_path, "quadruped", output_format, geom_properties=properties)


def test_geom_properties_null_in_urdf(tmp_path):
    properties = {"body": {"collision": {"friction": "0.8", "mu2": None}}}
    root = urdf(export(tmp_path, "quadruped", "urdf", geom_properties=properties))
    assert len(root.findall(".//collision/friction")) == 1
    assert root.find(".//mu2") is None


def test_geom_properties_invalid(tmp_path):
    with pytest.raises(Exception, match="expected a dict or a list of dicts"):
        export(
            tmp_path,
            "quadruped",
            "mujoco",
            geom_properties={"body": {"collision": ["friction"]}},
        )


def test_geom_properties_pure_shapes(tmp_path):
    """The attributes of pure shapes (e.g. from OpenSCAD) can be overridden too"""
    from onshape_to_robot.exporter_mujoco import ExporterMuJoCo
    from onshape_to_robot.geometry import Box

    config = make_config(tmp_path, output_format="mujoco")
    robot = two_links(Joint.REVOLUTE, limits=(-1, 1))
    box = Box(np.eye(4), np.array([0.1, 0.2, 0.3]), np.array([1, 0, 0, 1]))
    box.collision_properties = [{"type": "sphere", "size": "0.05", "quat": None}, {}]
    robot.links[0].parts = [part("p", shapes=[box])]
    geoms = re.findall(r"<geom [^>]*/>", ExporterMuJoCo(config).build(robot))
    # Geoms of the part (the ones of the <default> section have no class)
    attributes = [ET.fromstring(geom).attrib for geom in geoms]
    attributes = [geom for geom in attributes if "class" in geom]
    assert [(g["class"], g["type"], g["size"]) for g in attributes] == [
        ("visual", "box", "0.05 0.1 0.15"),
        ("collision", "sphere", "0.05"),
        ("collision", "box", "0.05 0.1 0.15"),
    ]
    assert "quat" not in attributes[1] and "quat" in attributes[2]


# ------------------------------------------------------------------- mesh format
def read_obj(path: Path) -> dict:
    """Lines of an OBJ (or MTL) file, by keyword: {keyword: [values]}"""
    lines = {}
    for line in path.read_text().splitlines():
        keyword, *values = line.split()
        lines.setdefault(keyword, []).append(values)
    return lines


def mesh_files(path: Path, output_format: str) -> list:
    """Mesh files referenced by an export, relative to its directory"""
    text = path.read_text()
    if output_format == "urdf":
        files = re.findall(r'<mesh filename="(?:package://)?([^"]*)"', text)
    elif output_format == "sdf":
        files = re.findall(r"<uri>model://[^/]*/([^<]*)</uri>", text)
    else:
        files = ["assets/" + f for f in re.findall(r'<mesh file="([^"]*)"', text)]
    return sorted(set(files))


@pytest.mark.parametrize("output_format", ["urdf", "sdf", "mujoco"])
def test_mesh_format_obj(tmp_path, output_format):
    """
    The export is the same as with STL files, except that it references the
    OBJ files, written next to the STL files with their color in a MTL file
    """
    stl = export(tmp_path / "stl", "quadruped", output_format)
    obj = export(tmp_path / "obj", "quadruped", output_format, mesh_format="obj")
    files = mesh_files(obj, output_format)
    assert files and all(f.endswith(".obj") for f in files)
    assert obj.read_text() == stl.read_text().replace(".stl", ".obj")

    directory = obj.parent
    for file in files:
        mtl = read_obj(directory / file)["mtllib"][0][0]
        assert (directory / file).with_suffix(".stl").exists()
        assert read_obj(directory / file).keys() >= {"v", "vn", "f", "usemtl"}
        assert read_obj((directory / file).parent / mtl).keys() == {"newmtl", "Kd", "d"}

    if output_format == "urdf":
        # The MTL file has the color of the part
        root = urdf(obj)
        for visual in root.iter("visual"):
            file = visual.find("geometry/mesh").get("filename")[len("package://") :]
            mtl = read_obj((directory / file).with_suffix(".mtl"))
            rgba = visual.find("material/color").get("rgba").split()
            assert np.allclose(
                [float(x) for x in mtl["Kd"][0] + mtl["d"][0]],
                [float(x) for x in rgba],
                atol=1e-6,
            )
    if output_format == "mujoco":
        stl_model, obj_model = load_mujoco(stl), load_mujoco(obj)
        if obj_model is not None:
            # Same meshes once loaded by MuJoCo
            assert list(obj_model.mesh_vertnum) == list(stl_model.mesh_vertnum)
            assert list(obj_model.mesh_facenum) == list(stl_model.mesh_facenum)
            assert np.allclose(obj_model.body_mass, stl_model.body_mass)


def test_mesh_format_obj_geometry(tmp_path):
    """The OBJ faces are the STL triangles, with their (outward) normal"""
    from stl import mesh as stl_mesh

    path = export(tmp_path, "quadruped", "urdf", mesh_format="obj")
    for stl_file in (path.parent / "assets").glob("*.stl"):
        triangles = stl_mesh.Mesh.from_file(str(stl_file)).vectors
        obj = read_obj(stl_file.with_suffix(".obj"))
        vertices = np.array(obj["v"], dtype=float)
        normals = np.array(obj["vn"], dtype=float)
        faces = (
            np.array([[c.split("//") for c in face] for face in obj["f"]], dtype=int)
            - 1
        )
        # Duplicated vertices are merged
        assert len(vertices) < 3 * len(triangles)
        assert np.allclose(vertices[faces[:, :, 0]], triangles, atol=1e-7)
        # A single normal per face, in the direction given by the vertex order
        assert (faces[:, :, 1] == faces[:, :1, 1]).all()
        cross = np.cross(
            triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0]
        )
        assert (np.sum(cross * normals[faces[:, 0, 1]], axis=1) >= 0).all()


def test_mesh_format_obj_with_processors(tmp_path):
    """
    The meshes written by the other processors (merged meshes) are converted,
    and the surface of the features case keeps its shell inertia in MuJoCo
    """
    path = export(tmp_path, "quadruped", "mujoco", mesh_format="obj", merge_stls=True)
    files = mesh_files(path, "mujoco")
    assert files and all(f.startswith("assets/merged/") for f in files)
    assert all((path.parent / f).exists() for f in files)
    load_mujoco(path)

    path = export(tmp_path, "features-mechanisms", "mujoco", mesh_format="obj")
    assert '<mesh file="sheet.obj" inertia="shell"/>' in path.read_text()
    load_mujoco(path)


def test_mesh_format_obj_one_file_per_color(tmp_path):
    """A STL file used with two colors gets an OBJ file for each color"""
    from onshape_to_robot.geometry import Mesh
    from onshape_to_robot.processor_mesh_format import ProcessorMeshFormat

    config = make_config(tmp_path, mesh_format="obj")
    write_stl(tmp_path / "assets" / "cube.stl")
    robot = Robot("r")
    links = []
    for name, color in [("a", [0.2, 0.4, 0.6, 1]), ("b", [0.8, 0.1, 0.1, 0.5])]:
        links.append(Link(name))
        links[-1].parts = [
            part(name, meshes=[Mesh("assets/cube.stl", np.array(color))]),
            part(
                name + "_same_color", meshes=[Mesh("assets/cube.stl", np.array(color))]
            ),
        ]
    robot.links = links
    ProcessorMeshFormat(config).process(robot)

    files = [[m.filename for p in link.parts for m in p.meshes] for link in links]
    assert files == [["assets/cube.obj"] * 2, ["assets/cube__1.obj"] * 2]
    assert read_obj(tmp_path / "assets" / "cube.mtl")["Kd"] == [["0.2", "0.4", "0.6"]]
    mtl = read_obj(tmp_path / "assets" / "cube__1.mtl")
    assert mtl["Kd"] == [["0.8", "0.1", "0.1"]] and mtl["d"] == [["0.5"]]


@pytest.mark.parametrize(
    "processors, warns",
    [
        (["ProcessorMergeParts"], True),
        (["ProcessorMergeParts", "ProcessorMeshFormat"], False),
    ],
)
def test_mesh_format_with_processors_list(tmp_path, capsys, processors, warns):
    """mesh_format is only applied by ProcessorMeshFormat: with a processors
    list that doesn't contain it, a warning tells it is ignored"""
    make_config(tmp_path, mesh_format="obj", processors=processors)
    assert ("mesh_format is ignored" in capsys.readouterr().out) == warns


def test_mesh_format_unknown(tmp_path):
    from onshape_to_robot.processor_mesh_format import ProcessorMeshFormat

    with pytest.raises(Exception, match="mesh_format"):
        ProcessorMeshFormat(make_config(tmp_path, mesh_format="dae"))


# ------------------------------------------------------------------- command line
def test_retrieve_then_convert_gives_the_same_export(tmp_path):
    direct = export(tmp_path / "direct", "quadruped", "urdf").read_text()
    directory = tmp_path / "steps" / "quadruped"
    run_cli("quadruped", directory, {"output_format": "urdf"}, "--retrieve")
    assert (directory / "robot.pkl").exists() and not (
        directory / "robot.urdf"
    ).exists()
    run_cli("quadruped", directory, {"output_format": "urdf"}, "--convert")
    converted = (directory / "robot.urdf").read_text()
    # Same export, except the robot name (the directory name)
    assert converted.replace('name="quadruped"', "") == direct.replace(
        'name="quadruped"', ""
    )


def test_convert_to_another_format(tmp_path):
    directory = tmp_path / "quadruped"
    run_cli("quadruped", directory, {"output_format": "urdf"}, "--retrieve")
    run_cli("quadruped", directory, {"output_format": "mujoco"}, "--convert")
    load_mujoco(directory / "robot.xml")


def test_convert_with_mesh_format(tmp_path):
    """robot.pkl keeps the STL files: --convert can be run again, with or
    without mesh_format"""
    directory = tmp_path / "quadruped"
    run_cli("quadruped", directory, {"output_format": "urdf"}, "--retrieve")
    for _ in range(2):
        run_cli(
            "quadruped",
            directory,
            {"output_format": "urdf", "mesh_format": "obj"},
            "--convert",
        )
        files = mesh_files(directory / "robot.urdf", "urdf")
        assert files and all(f.endswith(".obj") for f in files)
    run_cli("quadruped", directory, {"output_format": "urdf"}, "--convert")
    files = mesh_files(directory / "robot.urdf", "urdf")
    assert files and all(f.endswith(".stl") for f in files)


def test_safe_mode(tmp_path):
    """--safe disables post_import_commands and custom processors"""
    marker = tmp_path / "command_was_run"
    entries = {
        "output_format": "urdf",
        "post_import_commands": [f'touch "{marker}"'],
        "processors": ["ProcessorScad", "my_module:DoesNotExist"],
    }
    run_cli("quadruped", tmp_path / "safe" / "quadruped", entries, "--safe")
    assert not marker.exists()

    entries["processors"] = ["ProcessorScad"]
    run_cli("quadruped", tmp_path / "unsafe" / "quadruped", entries)
    assert marker.exists()
