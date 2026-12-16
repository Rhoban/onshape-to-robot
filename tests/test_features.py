"""
Tests on the "features" document, built for the tests (see cases.json): the
behaviors are checked explicitly, in addition to the comparison with the
expected outputs.
"""

from __future__ import annotations

import re
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest

from helpers import load_mujoco, run_cli

EXTENSIONS = {"urdf": "urdf", "sdf": "sdf", "mujoco": "xml"}


def export(tmp_path: Path, case: str, output_format: str, **entries) -> Path:
    directory = tmp_path / case
    run_cli(case, directory, {"output_format": output_format, **entries})
    return directory / f"robot.{EXTENSIONS[output_format]}"


def mujoco_joints(path: Path) -> dict:
    joints = {}
    for joint in ET.parse(path).getroot().iter("joint"):
        if joint.get("name") and not joint.get("name").endswith("_freejoint"):
            joints[joint.get("name")] = joint.attrib
    return joints


def urdf_joints(path: Path) -> dict:
    return {
        joint.get("name"): joint for joint in ET.parse(path).getroot().findall("joint")
    }


# ------------------------------------------------------------------- mechanisms
def test_continuous_wheel_ignores_onshape_limits(tmp_path):
    """dof_left_wheel has limits enabled in Onshape (+/- 30 deg)"""
    joints = mujoco_joints(export(tmp_path, "features-mechanisms", "mujoco"))
    assert joints["left_wheel"]["type"] == "hinge"
    assert "range" not in joints["left_wheel"]


def test_ball_joint(tmp_path):
    """dof_shoulder is a ball mate, its cone is limited by the #cone variable"""
    joints = mujoco_joints(export(tmp_path / "mujoco", "features-mechanisms", "mujoco"))
    assert joints["shoulder"]["type"] == "ball"
    assert np.allclose(
        [float(x) for x in joints["shoulder"]["range"].split()], [0, np.pi / 4]
    )

    model = ET.parse(export(tmp_path / "sdf", "features-mechanisms", "sdf")).getroot()
    shoulder = next(j for j in model.iter("joint") if j.get("name") == "shoulder")
    assert shoulder.get("type") == "ball"

    with pytest.raises(Exception, match="ball_to_euler"):
        export(tmp_path / "urdf", "features-mechanisms", "urdf")


def test_ball_to_euler(tmp_path):
    joints = urdf_joints(export(tmp_path, "features-mechanisms-euler", "urdf"))
    euler = {
        name: joints[name].get("type") for name in joints if name.startswith("shoulder")
    }
    assert euler == {f"shoulder_{axis}": "revolute" for axis in "xyz"}


def test_limits_from_variables(tmp_path):
    """
    dof_slide is limited by "#slide_min" (-1 cm) and "max(#slide_max, 2 cm)"
    (#slide_max = #slide_half * 2 = 2.54 cm); limits are relative to the
    position of the slider in the assembly (2.54 cm)
    """
    joints = mujoco_joints(export(tmp_path, "features-mechanisms", "mujoco"))
    limits = [float(x) for x in joints["slide"]["range"].split()]
    assert np.allclose(limits, [-0.01 - 0.0254, 0.0254 - 0.0254])


def test_gear_relations(tmp_path):
    """
    "Gear A" (ratio 2) and "Gear B (reversed)" (ratio 3, reversed direction).
    The signs were checked in Onshape: rotating gear_a1 by 0.1 rad rotates
    gear_a2 by -0.2 rad, and rotating gear_b1 by 0.1 rad rotates gear_b2 by
    0.3 rad.
    """
    urdf = urdf_joints(export(tmp_path / "urdf", "features-mechanisms-euler", "urdf"))
    mimic = {
        name: joint.find("mimic")
        for name, joint in urdf.items()
        if joint.find("mimic") is not None
    }
    assert {
        n: (m.get("joint"), float(m.get("multiplier"))) for n, m in mimic.items()
    } == {
        "gear_a2": ("gear_a1", -2.0),
        "gear_b2": ("gear_b1", 3.0),
    }

    text = export(tmp_path / "mujoco", "features-mechanisms", "mujoco").read_text()
    equalities = re.findall(
        r'<joint joint1="([^"]*)" joint2="([^"]*)" polycoef="0 ([^ ]*) ', text
    )
    assert {(a, b, float(r)) for a, b, r in equalities} == {
        ("gear_a2", "gear_a1", -2.0),
        ("gear_b2", "gear_b1", 3.0),
    }


RACK_PER_PINION = -0.15957296 / (2 * np.pi)


def test_rack_and_pinion_and_linear_relations(tmp_path, capsys):
    """
    "relations": the pinion drives the rack (rack and pinion relation, 6.2824
    in per turn) and the secondary gear (gear relation, ratio 2), the rack
    drives the upper rack (linear relation 1 : 0.5, selected from the upper
    rack to the rack in Onshape, which is reversed so that the rack is only
    driven by the pinion). The upper rack then directly follows the pinion,
    since many tools don't support a mimic joint mimicking another one
    """
    expected = {
        "rack": ("pinion", RACK_PER_PINION),
        "secondary": ("pinion", -2.0),
        "upper_rack": ("pinion", 2.0 * RACK_PER_PINION),
    }

    urdf = urdf_joints(export(tmp_path / "urdf", "relations", "urdf"))
    mimics = {
        name: joint.find("mimic")
        for name, joint in urdf.items()
        if joint.find("mimic") is not None
    }
    assert {
        name: (mimic.get("joint"), float(mimic.get("multiplier")))
        for name, mimic in mimics.items()
    } == {name: (source, pytest.approx(k)) for name, (source, k) in expected.items()}

    sdf_root = ET.parse(export(tmp_path / "sdf", "relations", "sdf")).getroot()
    mimics = {
        joint.get("name"): joint.find("axis/mimic")
        for joint in sdf_root.iter("joint")
        if joint.find("axis/mimic") is not None
    }
    assert {
        name: (mimic.get("joint"), float(mimic.find("multiplier").text))
        for name, mimic in mimics.items()
    } == {name: (source, pytest.approx(k)) for name, (source, k) in expected.items()}
    assert "can only express one mimic relation" not in capsys.readouterr().out

    mujoco_path = export(tmp_path / "mujoco", "relations", "mujoco")
    assert sorted(mujoco_equalities(mujoco_path)) == sorted(
        (name, source, pytest.approx(k)) for name, (source, k) in expected.items()
    )
    # Only the pinion is guessed as actuated
    actuators = ET.parse(mujoco_path).getroot().find("actuator")
    assert [actuator.get("joint") for actuator in actuators] == ["pinion"]
    load_mujoco(mujoco_path)


def test_relations_mujoco_simulation(tmp_path):
    """Driving the pinion moves the other joints according to the relations"""
    mujoco = pytest.importorskip("mujoco")
    path = export(tmp_path, "relations", "mujoco")
    model = mujoco.MjModel.from_xml_path(str(path))
    data = mujoco.MjData(model)
    data.ctrl[model.actuator("pinion").id] = 0.3
    for _ in range(3000):
        mujoco.mj_step(model, data)
    q = {
        name: data.joint(name).qpos[0]
        for name in ["pinion", "rack", "secondary", "upper_rack"]
    }
    assert q["pinion"] == pytest.approx(0.3, abs=0.01)
    assert q["rack"] == pytest.approx(RACK_PER_PINION * q["pinion"], rel=0.01)
    assert q["secondary"] == pytest.approx(-2.0 * q["pinion"], rel=0.01)
    assert q["upper_rack"] == pytest.approx(2.0 * q["rack"], rel=0.01)


def mujoco_equalities(path: Path) -> list:
    """(joint1, joint2, multiplier) for each joint equality of a MuJoCo model"""
    return [
        (
            joint.get("joint1"),
            joint.get("joint2"),
            float(joint.get("polycoef").split()[1]),
        )
        for joint in ET.parse(path).getroot().iter("joint")
        if joint.get("joint1")
    ]


def recorded_joint_values(case: str) -> dict:
    """
    Joint coordinates of the pose recorded in Onshape: the mate values, with
    the opposite sign for inverted DOFs
    """
    from onshape_replay import Cassette
    from onshape_to_robot.assembly import Assembly

    entries = Cassette(case).entries
    answer = next(entry for key, entry in entries.items() if "/matevalues" in key)
    values = {}
    for mate in answer["json"]["mateValues"]:
        name, inverted = Assembly.parse_dof_name(mate["mateName"])
        value = mate.get("rotationZ", mate.get("translationZ"))
        values[name] = -value if inverted else value
    return values


def test_relations_match_the_onshape_pose(tmp_path):
    """
    The pose solved by Onshape (where no joint is at zero) satisfies every
    exported relation, which checks their multipliers and their signs
    """
    values = recorded_joint_values("relations")
    equalities = mujoco_equalities(export(tmp_path, "relations", "mujoco"))
    assert len(equalities) == 3
    for target, source, multiplier in equalities:
        assert values[source] != 0
        assert values[target] == pytest.approx(multiplier * values[source], abs=1e-9)


def recorded_part_poses(case: str) -> dict:
    """Part poses solved by Onshape, relative to the body: {instance name: T}"""
    from onshape_replay import Cassette

    entries = Cassette(case).entries
    answer = next(e for k, e in entries.items() if "includeMateFeatures" in k)
    assembly = answer["json"]["rootAssembly"]
    names = {instance["id"]: instance["name"] for instance in assembly["instances"]}
    poses = {
        names[occurrence["path"][0]]: np.array(occurrence["transform"]).reshape(4, 4)
        for occurrence in assembly["occurrences"]
    }
    return {name: np.linalg.inv(poses["Body <1>"]) @ T for name, T in poses.items()}


def mujoco_part_poses(model, data, path: Path) -> list:
    """Frames of the visual parts (mesh frames), relative to the first one"""
    import mujoco

    geoms = list(ET.parse(path).getroot().find("worldbody").iter("geom"))
    poses = []
    for index, geom in enumerate(geoms):
        if geom.get("class") != "visual":
            continue
        body = model.geom_bodyid[index]
        T_world_body = np.eye(4)
        T_world_body[:3, :3] = data.xmat[body].reshape(3, 3)
        T_world_body[:3, 3] = data.xpos[body]
        rotation = np.zeros(9)
        mujoco.mju_quat2Mat(rotation, np.array(geom.get("quat").split(), dtype=float))
        T_body_part = np.eye(4)
        T_body_part[:3, :3] = rotation.reshape(3, 3)
        T_body_part[:3, 3] = np.array(geom.get("pos").split(), dtype=float)
        poses.append(T_world_body @ T_body_part)
    return [np.linalg.inv(poses[0]) @ T for T in poses]


@pytest.mark.parametrize("case", ["relations", "relations-variants"])
@pytest.mark.parametrize("drive", ["all", "pinion"])
def test_relations_kinematics_match_onshape(tmp_path, case, drive):
    """
    "relations-moved" is the same robot, moved by Onshape (pinion at 0.45 rad).
    Setting the joints of the export to these mate values (all of them, or only
    the pinion, the others following the exported relations) gives the part
    poses solved by Onshape. This checks the joint conventions (including
    inverted DOFs), and the relations
    """
    mujoco = pytest.importorskip("mujoco")
    path = export(tmp_path, case, "mujoco")
    model = mujoco.MjModel.from_xml_path(str(path))
    data = mujoco.MjData(model)

    # Joints at zero: the pose of the case
    mujoco.mj_kinematics(model, data)
    initial = recorded_part_poses(case)
    names = []
    for T in mujoco_part_poses(model, data, path):
        matches = [n for n, T2 in initial.items() if np.allclose(T, T2, atol=2e-4)]
        assert len(matches) >= 1
        names.append(matches[0])
    # The two racks are the same part: tell them apart
    assert len(set(names)) == len(names)

    start, moved = recorded_joint_values(case), recorded_joint_values("relations-moved")
    for joint, value in moved.items():
        if case == "relations-variants" and joint == "upper_rack":
            # dof_upper_rack_inv in the variants: opposite joint coordinate
            value = -value
        if drive == "all" or joint == "pinion":
            data.joint(joint).qpos[0] = value - start[joint]
    if drive == "pinion":
        for _ in range(3):
            for e in range(model.neq):
                target, source = model.eq_obj1id[e], model.eq_obj2id[e]
                data.qpos[model.jnt_qposadr[target]] = (
                    model.eq_data[e][1] * data.qpos[model.jnt_qposadr[source]]
                )
    mujoco.mj_kinematics(model, data)

    expected = recorded_part_poses("relations-moved")
    for name, T in zip(names, mujoco_part_poses(model, data, path)):
        assert T == pytest.approx(expected[name], abs=2e-4), name


def test_relations_inverted_dof_and_suppressed_relation(tmp_path):
    """
    In "Robot - variants", dof_upper_rack_inv is inverted: the (reversed)
    linear relation gets the opposite sign. The suppressed relation "Gear
    ratio 3" is ignored.
    """
    path = export(tmp_path, "relations-variants", "mujoco")
    assert sorted(mujoco_equalities(path)) == [
        ("rack", "pinion", pytest.approx(RACK_PER_PINION)),
        ("secondary", "pinion", pytest.approx(-2.0)),
        ("upper_rack", "pinion", pytest.approx(-2.0 * RACK_PER_PINION)),
    ]
    load_mujoco(path)


def find_relations(*relations: tuple[str, str, float]) -> dict:
    """
    Relations found from gear relations (source, target, ratio) between
    revolute DOFs, in this order
    """
    from onshape_to_robot.assembly import DOF, Assembly
    from onshape_to_robot.robot import Joint

    names = sorted({name for relation in relations for name in relation[:2]})
    features = [
        {"id": name, "featureType": "mate", "featureData": {"name": f"dof_{name}"}}
        for name in names
    ]
    for index, (source, target, ratio) in enumerate(relations):
        features.append(
            {
                "id": f"relation{index}",
                "featureType": "mateRelation",
                "suppressed": False,
                "featureData": {
                    "name": f"relation{index}",
                    "relationType": "GEAR",
                    "mates": [
                        {"featureId": name, "occurrence": []}
                        for name in (source, target)
                    ],
                    "relationRatio": ratio,
                    "reverseDirection": True,
                },
            }
        )
    assembly = Assembly.__new__(Assembly)
    assembly.assembly_data = {"rootAssembly": {"features": features}}
    assembly.dofs = [DOF(0, 1, name, Joint.REVOLUTE, np.eye(4), None) for name in names]
    for dof in assembly.dofs:
        dof.feature_id = dof.name
    assembly.relations = {}
    assembly.subassembly_instances = []
    assembly.find_relations()
    return {
        target.name: [
            (source.name, pytest.approx(ratio)) for source, ratio, _ in relations
        ]
        for target, relations in assembly.relations.items()
    }


def test_relations_chain_is_flattened():
    """c follows b, which follows a: c directly follows a"""
    assert find_relations(("a", "b", 2), ("b", "c", 3)) == {
        "b": [("a", 2)],
        "c": [("a", 6)],
    }


def test_relations_orientation_does_not_depend_on_their_order():
    """
    b is driven by a and by c, a also drives d: the relation from c is
    reversed (c drives fewer joints than a), whatever the order of the
    relations, and c then follows a (c = b / 0.5 = 2 x 2 a)
    """
    relations = [("a", "b", 2), ("a", "d", 3), ("c", "b", 0.5)]
    expected = {"b": [("a", 2)], "d": [("a", 3)], "c": [("a", 4)]}
    assert find_relations(*relations) == expected
    assert find_relations(*reversed(relations)) == expected


def test_relations_loop_is_not_created():
    """
    A third relation closing a loop is not reversed into a cycle where every
    joint mimics another one (it is redundant, and merged), a relation
    making two joints drive each other is ignored, and so is a relation from
    a joint to itself
    """
    expected = {"b": [("a", 2)], "c": [("a", 6)]}
    assert find_relations(("a", "b", 2), ("b", "c", 3), ("a", "c", 6)) == expected
    assert find_relations(("a", "b", 2), ("b", "a", 0.5)) == {"b": [("a", 2)]}
    assert find_relations(("a", "a", 2)) == {}


def test_relations_follow_duplicate_dof_names():
    """
    dof_x and dof_x_inv are both named x, then numbered: the relation from a
    to dof_x_inv follows the DOF to its final name (and so does rename_dofs)
    """
    from types import SimpleNamespace

    from onshape_to_robot.assembly import DOF, Assembly
    from onshape_to_robot.robot import Joint

    mates = {"A": "dof_a", "X1": "dof_x", "X2": "dof_x_inv"}
    features = [
        {"id": id, "featureType": "mate", "featureData": {"name": name}}
        for id, name in mates.items()
    ]
    features.append(
        {
            "id": "R",
            "featureType": "mateRelation",
            "suppressed": False,
            "featureData": {
                "name": "Gear",
                "relationType": "GEAR",
                "mates": [{"featureId": "A"}, {"featureId": "X2"}],
                "relationRatio": 2,
                "reverseDirection": True,
            },
        }
    )
    assembly = Assembly.__new__(Assembly)
    assembly.assembly_data = {"rootAssembly": {"features": features}}
    assembly.dofs = []
    for id, name in mates.items():
        dof = DOF(
            0, 1, Assembly.parse_dof_name(name)[0], Joint.REVOLUTE, np.eye(4), None
        )
        dof.feature_id = id
        dof.inverted = Assembly.parse_dof_name(name)[1]
        assembly.dofs.append(dof)
    assembly.relations = {}
    assembly.subassembly_instances = []
    assembly.config = SimpleNamespace(rename_dofs={"a": "motor"})
    assembly.find_relations()
    assembly.finalize_dof_names()
    assert [dof.name for dof in assembly.dofs] == ["motor", "x_1", "x_2"]
    # Inverted DOF: opposite sign
    assert assembly.relations == {"x_2": [("motor", -2.0, "GEAR")]}


def test_joint_driven_by_two_relations(tmp_path, capsys):
    """
    When a joint is driven by two relations that can't be reversed, URDF and
    SDF get the first one (with a warning) and MuJoCo both; Joint.relation
    (from before several relations were supported) gives the first one
    """
    from helpers import make_config, two_links
    from onshape_to_robot.exporter_mujoco import ExporterMuJoCo
    from onshape_to_robot.exporter_sdf import ExporterSDF
    from onshape_to_robot.exporter_urdf import ExporterURDF
    from onshape_to_robot.robot import Joint, Relation

    robot = two_links(Joint.REVOLUTE)
    joint = robot.joints[0]
    joint.relations = [Relation("m1", 2.0), Relation("m2", 3.0)]
    assert joint.relation.source_joint == "m1"

    urdf = ExporterURDF(make_config(tmp_path, output_format="urdf")).build(robot)
    assert re.findall(r"<mimic [^>]*>", urdf) == [
        '<mimic joint="m1" multiplier="2.0" />'
    ]
    assert "URDF can only express one mimic relation for j" in capsys.readouterr().out
    sdf = ExporterSDF(make_config(tmp_path, output_format="sdf")).build(robot)
    assert re.findall(r'<mimic joint="([^"]*)"', sdf) == ["m1"]
    assert "SDF can only express one mimic relation for j" in capsys.readouterr().out
    mujoco = ExporterMuJoCo(make_config(tmp_path, output_format="mujoco")).build(robot)
    assert re.findall(r'joint1="j" joint2="([^"]*)" polycoef="0 ([^ ]*) ', mujoco) == [
        ("m1", "2.0"),
        ("m2", "3.0"),
    ]

    joint.relation = None
    assert joint.relations == [] and joint.relation is None


def test_relations_of_subassemblies(tmp_path):
    """
    "Robot - sub-assemblies" has two instances of the relations robot: the
    relations of each articulated sub-assembly drive its own DOFs (numbered
    after the instance)
    """
    path = export(tmp_path, "relations-subassemblies", "mujoco")
    k = RACK_PER_PINION
    assert sorted(mujoco_equalities(path)) == [
        (f"robot_{joint}_{n}", f"robot_pinion_{n}", pytest.approx(multiplier))
        for joint, multiplier in [
            ("rack", k),
            ("secondary", -2.0),
            ("upper_rack", 2.0 * k),
        ]
        for n in (1, 2)
    ]
    load_mujoco(path)


def test_closing_mates_of_repeated_subassemblies(tmp_path):
    """
    A sub-assembly with a closed loop, instantiated twice: the frames of the
    closing mates are numbered after the instance (they had the same names,
    which MuJoCo refuses). Here, a closing_ mate is added to the recorded
    "relations-subassemblies", at the place of its dof_secondary.
    """
    import copy
    import json
    from unittest import mock

    from onshape_replay import Cassette, FakeResponse

    get = Cassette.get

    def with_closing_mate(self, key):
        answer = get(self, key)
        if "includeMateFeatures" not in key:
            return answer
        assembly = answer.json()
        features = assembly["subAssemblies"][0]["features"]
        mate = next(
            feature
            for feature in features
            if feature["featureData"].get("name") == "dof_secondary"
        )
        closing = copy.deepcopy(mate)
        closing["id"] = "closing"
        closing["featureData"]["name"] = "closing_loop"
        features.append(closing)
        return FakeResponse(200, json.dumps(assembly).encode())

    with mock.patch.object(Cassette, "get", with_closing_mate):
        path = export(tmp_path, "relations-subassemblies", "mujoco")
    connects = [
        (connect.get("site1"), connect.get("site2"))
        for connect in ET.parse(path).getroot().iter("connect")
    ]
    assert connects == [
        (f"closing_robot_loop_{n}_1{z}", f"closing_robot_loop_{n}_2{z}")
        for n in (1, 2)
        for z in ("", "_z")
    ]
    # Each loop is closed inside its own robot: both sites are at the same place
    model = load_mujoco(path)
    if model is not None:
        import mujoco

        data = mujoco.MjData(model)
        mujoco.mj_kinematics(model, data)
        for site1, site2 in connects:
            distance = data.site(site1).xpos - data.site(site2).xpos
            assert np.abs(distance).max() < 1e-4


def test_relation_of_the_root_between_subassemblies():
    """
    A relation of the root assembly can relate mates of sub-assemblies (their
    occurrence is the path of the instance)
    """
    from onshape_to_robot.assembly import DOF, Assembly
    from onshape_to_robot.robot import Joint

    assembly = Assembly.__new__(Assembly)
    assembly.dofs = []
    for instance in ("I1", "I2"):
        dof = DOF(0, 1, f"pinion_{instance}", Joint.REVOLUTE, np.eye(4), None)
        dof.source_path, dof.feature_id = [instance], "P"
        assembly.dofs.append(dof)
    relation = {
        "name": "Gear between robots",
        "relationType": "GEAR",
        "mates": [
            {"featureId": "P", "occurrence": ["I1"]},
            {"featureId": "P", "occurrence": ["I2"]},
        ],
        "relationRatio": 3,
        "reverseDirection": True,
    }
    assembly.assembly_data = {
        "rootAssembly": {
            "features": [
                {
                    "id": "R",
                    "featureType": "mateRelation",
                    "suppressed": False,
                    "featureData": relation,
                }
            ]
        }
    }
    assembly.relations = {}
    assembly.subassembly_instances = []
    assembly.find_relations()
    assert {
        target.name: [(source.name, ratio) for source, ratio, _ in relations]
        for target, relations in assembly.relations.items()
    } == {"pinion_I2": [("pinion_I1", 3.0)]}


def test_fixed_joint_and_merged_bodies(tmp_path):
    """
    dof_fixed_block is a fixed joint, while the parts attached with fix_spacer
    (a revolute mate named fix_), with the mate group and with an unnamed
    fastened mate (the surface) are merged into the base link
    """
    path = export(tmp_path, "features-mechanisms-euler", "urdf")
    assert urdf_joints(path)["fixed_block"].get("type") == "fixed"
    links = {link.get("name") for link in ET.parse(path).getroot().findall("link")}
    robot_links = {
        name for name in links if not name.startswith(("shoulder_", "frame"))
    }
    assert robot_links == {
        "base",
        "wheel",
        "arm",
        "block",
        "slider",
        "gear",
        "gear_2",
        "gear_3",
        "gear_4",
    }
    text = path.read_text()
    start = text.index('<link name="base">')
    base = text[start : text.index("</link>", start)]
    # Parts are named in the order of the export: the blocks merged into the
    # base come first
    assert set(re.findall(r"<!-- Part (\S+) -->", base)) == {
        "base",
        "block",
        "block_2",
        "sheet",
    }


def test_surface_without_collision(tmp_path, capsys):
    """The surface part (no volume) is exported as a visual only"""
    path = export(tmp_path, "features-mechanisms", "mujoco")
    text = path.read_text()
    assert re.search(r'class="visual"[^>]*mesh="sheet"', text)
    assert not re.search(r'class="collision"[^>]*mesh="sheet"', text)
    assert '<mesh file="sheet.stl" inertia="shell"' in text
    assert "is a surface" in capsys.readouterr().out
    load_mujoco(path)


# ------------------------------------------------------------------- closures
def test_closures(tmp_path, capsys):
    text = export(tmp_path, "features-closures", "mujoco").read_text()
    constraints = set(re.findall(r'<(weld|connect) site1="([^"]*)"', text))
    assert constraints == {
        ("weld", "closing_fastened_1"),
        ("connect", "closing_revolute_1"),
        ("connect", "closing_revolute_1_z"),
        ("connect", "closing_ball_1"),
    }
    assert "slider is not supported" in capsys.readouterr().out
    load_mujoco(tmp_path / "features-closures" / "robot.xml")


# ------------------------------------------------------------------- configurations
@pytest.mark.parametrize(
    "case, elbow, wrist",
    [
        # Default configuration: Size = "Small arm", Limited = true
        ("features-configured", (-10, 30), (-20, 20)),
        ("features-configured-large", (-45, 90), (-20, 60)),
        # The limits of the elbow are disabled by the configuration
        ("features-configured-unlimited", None, (-20, 20)),
    ],
)
def test_configured_limits(tmp_path, case, elbow, wrist):
    """
    The limits of dof_elbow (and their activation) and the upper limit of
    dof_wrist depend on the configuration (list parameter "Size", boolean
    parameter "Limited", whose ids differ from their names)
    """
    joints = mujoco_joints(export(tmp_path, case, "mujoco"))
    for name, expected in (("elbow", elbow), ("wrist", wrist)):
        if expected is None:
            assert "range" not in joints[name], name
        else:
            limits = [float(x) for x in joints[name]["range"].split()]
            assert np.allclose(limits, np.radians(expected)), name


def test_unknown_configuration_value(tmp_path):
    with pytest.raises(Exception, match="should be true or false"):
        export(
            tmp_path,
            "features-configured-large",
            "urdf",
            configuration={"Size": "Small arm", "Limited": "maybe"},
        )


# ------------------------------------------------------------------- masses
def test_masses_and_overrides(tmp_path, capsys):
    """
    "masses" assembly (tests-v2), one link per part: Onshape reports the
    overridden mass of a part, with or without material, as long as
    useMassPropertyOverrides is requested (#212, #213); a part without
    material and without override has no mass (and a warning)
    """
    path = export(tmp_path, "features-masses", "urdf")
    masses = {
        link.get("name"): float(link.find("inertial/mass").get("value"))
        for link in ET.parse(path).getroot().findall("link")
    }
    assert masses == pytest.approx(
        {
            "mass_base": 0.7776,
            "material": 0.1728,
            "no_material": 1e-9,
            "override_mass": 1.5,
            "material_override": 2.0,
        }
    )
    assert "part no_material <1> has no dynamics" in capsys.readouterr().out
