"""
Copies made by assembly patterns (linear, circular). Onshape places them
relatively to the reference of the pattern (its direction or axis), not to the
seed: when the seed moves, a copy makes the same motion at its own place.
"""

from __future__ import annotations

import copy
import json
import xml.etree.ElementTree as ET
from pathlib import Path
from unittest import mock

import numpy as np
import pytest

from helpers import load_mujoco, run_cli
from onshape_replay import Cassette, FakeResponse


def export(tmp_path: Path, case: str, output_format: str) -> ET.Element:
    run_cli(case, tmp_path / case, {"output_format": output_format})
    extension = "xml" if output_format == "mujoco" else output_format
    return ET.parse(tmp_path / case / f"robot.{extension}").getroot()


def modified(change):
    """
    Replays with modified answers: change(definition, features) edits the
    assembly definition, and the features of the assemblies
    """
    get = Cassette.get

    def patched(self, key):
        answer = get(self, key)
        if answer is None or not ("includeMateFeatures" in key or "/features?" in key):
            return answer
        content = answer.json()
        if "includeMateFeatures" in key:
            change(content, None)
        else:
            change(None, content)
        return FakeResponse(200, json.dumps(content).encode())

    return mock.patch.object(Cassette, "get", patched)


def meshes(body: ET.Element) -> list[str]:
    """Meshes of a MuJoCo body (without its children)"""
    return sorted(
        geom.get("mesh")
        for geom in body.findall("geom")
        if geom.get("class") == "visual"
    )


def bodies(root: ET.Element) -> dict[str, list[str]]:
    return {body.get("name"): meshes(body) for body in root.iter("body")}


def test_copy_of_a_static_part(tmp_path):
    """
    "relations-patterns": Pinion <2> is grouped with the body, and copied along
    one of its edges. The copy is attached to the body, one inch away
    """
    root = export(tmp_path, "relations-patterns", "mujoco")
    assert bodies(root)["body"] == ["body", "pinion", "pinion"]
    positions = [
        np.array(geom.get("pos").split(), dtype=float)
        for geom in root.find("worldbody/body").findall("geom")
        if geom.get("class") == "visual" and geom.get("mesh") == "pinion"
    ]
    assert np.linalg.norm(positions[0] - positions[1]) == pytest.approx(
        0.0254, abs=1e-5
    )


@pytest.mark.parametrize("output_format", ["urdf", "sdf", "mujoco"])
def test_copy_of_a_moving_part_has_its_own_joint(tmp_path, output_format):
    """
    "relations-patterns": Small Pinion <1> turns on the body (dof_secondary),
    driven by the pinion, and is copied along an edge of the body. The copy has
    its own joint, driven like the one of the seed
    """
    root = export(tmp_path, "relations-patterns", output_format)
    if output_format == "mujoco":
        driven = {
            joint.get("joint1"): (
                joint.get("joint2"),
                float(joint.get("polycoef").split()[1]),
            )
            for joint in root.find("equality").findall("joint")
        }
    else:
        driven = {}
        for joint in root.iter("joint"):
            mimic = next(joint.iter("mimic"), None)
            if mimic is not None:
                multiplier = mimic.get("multiplier") or mimic.find("multiplier").text
                driven[joint.get("name")] = (mimic.get("joint"), float(multiplier))
    assert driven["secondary_1"] == driven["secondary_2"] == ("pinion", -2.0)


def test_copy_of_a_moving_part_turns_at_its_own_place(tmp_path):
    """
    In Onshape, turning the pinion of "relations-patterns" turns Small Pinion
    <1> and its copy by the same angle, each one around its own axis (the copy
    doesn't orbit around the one of the seed)
    """
    mujoco = pytest.importorskip("mujoco")
    export(tmp_path, "relations-patterns", "mujoco")
    model = mujoco.MjModel.from_xml_path(
        str(tmp_path / "relations-patterns" / "robot.xml")
    )
    data = mujoco.MjData(model)

    def poses(angle: float) -> list:
        data.joint("secondary_1").qpos = data.joint("secondary_2").qpos = angle
        mujoco.mj_kinematics(model, data)
        return [
            (data.body(name).xpos.copy(), data.body(name).xmat.reshape(3, 3).copy())
            for name in ("small_pinion", "small_pinion_2")
        ]

    before, after = poses(0.0), poses(0.8)
    for (position, rotation), (new_position, new_rotation) in zip(before, after):
        assert new_position == pytest.approx(position, abs=1e-9)
        angle = np.arccos((np.trace(rotation.T @ new_rotation) - 1) / 2)
        assert angle == pytest.approx(0.8)
    assert after[0][1] == pytest.approx(after[1][1], abs=1e-5)
    assert np.linalg.norm(before[0][0] - before[1][0]) == pytest.approx(
        0.0254, abs=1e-5
    )


def test_copies_of_an_articulated_subassembly(tmp_path, capsys):
    """
    "relations-pattern-subassemblies": the robot, fastened to a hub, is copied
    around it. Each copy has its own joints, driven by its own pinion, and its
    body is attached to the hub like the one of the seed (a copy has no mate
    values, and was considered as locked)
    """
    root = export(tmp_path, "relations-pattern-subassemblies", "mujoco")
    assert "is locked in Onshape" not in capsys.readouterr().out
    assert len(root.find("worldbody").findall("body")) == 1
    base = root.find("worldbody/body")
    assert meshes(base) == ["body", "body", "wheel"]
    assert len(base.findall("body")) == 8
    equalities = {
        (joint.get("joint1"), joint.get("joint2"))
        for joint in root.find("equality").findall("joint")
    }
    assert equalities == {
        (f"robot_{name}_{n}", f"robot_pinion_{n}")
        for name in ("rack", "secondary", "upper_rack")
        for n in (1, 2)
    }
    load_mujoco(tmp_path / "relations-pattern-subassemblies" / "robot.xml")


def test_copies_of_a_leg(tmp_path):
    """
    Like the legs of a hexapod: the copied sub-assembly turns on the hub (its
    fastened mate is replaced with dof_hip). Each copy has its own hip
    """

    def change(definition, features):
        if definition:
            mate = next(
                feature["featureData"]
                for feature in definition["rootAssembly"]["features"]
                if feature["featureData"]["name"] == "Fastened base"
            )
            mate["name"], mate["mateType"] = "dof_hip", "REVOLUTE"

    with modified(change):
        root = export(tmp_path, "relations-pattern-subassemblies", "mujoco")
    assert len(root.find("worldbody").findall("body")) == 1
    hub = root.find("worldbody/body")
    assert meshes(hub) == ["wheel"]
    legs = hub.findall("body")
    assert [meshes(leg) for leg in legs] == [["body"], ["body"]]
    assert [leg.find("joint").get("name") for leg in legs] == ["hip_1", "hip_2"]
    assert [len(leg.findall("body")) for leg in legs] == [4, 4]
    assert len(root.find("equality").findall("joint")) == 6
    load_mujoco(tmp_path / "relations-pattern-subassemblies" / "robot.xml")


@pytest.mark.parametrize(
    "case", ["relations-patterns", "relations-pattern-subassemblies"]
)
def test_parts_are_placed_as_in_onshape(tmp_path, case):
    """Every part, copies included, is exported at its place in Onshape"""
    mujoco = pytest.importorskip("mujoco")
    root = export(tmp_path, case, "mujoco")
    model = mujoco.MjModel.from_xml_path(str(tmp_path / case / "robot.xml"))
    data = mujoco.MjData(model)
    mujoco.mj_kinematics(model, data)
    exported = []
    for body in root.find("worldbody").iter("body"):
        T_world_body = np.eye(4)
        T_world_body[:3, :3] = data.body(body.get("name")).xmat.reshape(3, 3)
        T_world_body[:3, 3] = data.body(body.get("name")).xpos
        for geom in body.findall("geom"):
            if geom.get("class") == "visual":
                rotation = np.zeros(9)
                quaternion = np.array(geom.get("quat").split(), dtype=float)
                mujoco.mju_quat2Mat(rotation, quaternion)
                T_body_part = np.eye(4)
                T_body_part[:3, :3] = rotation.reshape(3, 3)
                T_body_part[:3, 3] = np.array(geom.get("pos").split(), dtype=float)
                exported.append(T_world_body @ T_body_part)

    entries = Cassette(case).entries
    definition = next(e for k, e in entries.items() if "includeMateFeatures" in k)
    assembly = definition["json"]["rootAssembly"]
    assemblies = {
        instance["id"]
        for instance in assembly["instances"]
        if instance["type"] == "Assembly"
    }
    expected = [
        np.array(occurrence["transform"]).reshape(4, 4)
        for occurrence in assembly["occurrences"]
        if occurrence["path"][-1] not in assemblies
    ]
    assert len(exported) == len(expected)
    for T in expected:
        assert min(np.abs(T - T2).max() for T2 in exported) < 1e-4


def pattern_feature(features: dict, name: str) -> dict:
    feature = next(f for f in features["features"] if f["message"]["name"] == name)
    return {
        p["message"]["parameterId"]: p["message"]
        for p in feature["message"]["parameters"]
    }


def test_several_copies_are_numbered_after_their_instance(tmp_path):
    """
    Small Pinion <1> with three copies, <2>, <4> and <3> in this order: their
    joints are numbered like the instances
    """

    def change(definition, features):
        if not definition:
            return
        assembly = definition["rootAssembly"]
        ((_, copies),) = assembly["patterns"][0]["seedToPatternInstances"].items()
        instance = next(i for i in assembly["instances"] if i["id"] == copies[0])
        occurrence = next(o for o in assembly["occurrences"] if o["path"] == copies)
        for n in (4, 3):
            copied = {**instance, "id": f"C{n}", "name": f"Small Pinion <{n}>"}
            assembly["instances"].append(copied)
            moved = copy.deepcopy(occurrence)
            moved["path"] = [f"C{n}"]
            moved["transform"][3] -= 0.1 * n
            assembly["occurrences"].append(moved)
            copies.append(f"C{n}")

    with modified(change):
        root = export(tmp_path, "relations-patterns", "mujoco")
    places = {
        body.find("joint").get("name"): float(body.get("pos").split()[0])
        for body in root.find("worldbody/body").findall("body")
    }
    names = sorted(name for name in places if name.startswith("secondary"))
    assert names == [f"secondary_{n}" for n in (1, 2, 3, 4)]
    assert places["secondary_2"] - places["secondary_3"] == pytest.approx(0.3, abs=1e-5)
    assert places["secondary_2"] - places["secondary_4"] == pytest.approx(0.4, abs=1e-5)


def test_pattern_along_the_origin(tmp_path):
    """
    A pattern whose direction is not carried by a part (an axis of the origin
    of the assembly) is relative to the base of the robot
    """

    def change(definition, features):
        if features and any(
            f["typeName"] == "BTMAssemblyPatternFeature" for f in features["features"]
        ):
            for name in "Linear pattern 1", "Linear pattern 2":
                pattern_feature(features, name)["direction"]["queries"][0]["message"][
                    "path"
                ] = []

    with modified(change):
        links = bodies(export(tmp_path, "relations-patterns", "mujoco"))
    assert links["body"] == ["body", "pinion", "pinion"]
    assert links["small_pinion_2"] == ["small_pinion"]


def test_pattern_along_the_moving_part(tmp_path):
    """
    If the direction is an edge of the moving seed itself, the copy is rigidly
    attached to it (e.g. the screws of a wheel, around its own axis)
    """

    def change(definition, features):
        if features and any(
            f["typeName"] == "BTMAssemblyPatternFeature" for f in features["features"]
        ):
            parameters = pattern_feature(features, "Linear pattern 1")
            seed = parameters["seeds"]["queries"][0]["message"]["path"]
            parameters["direction"]["queries"][0]["message"]["path"] = seed

    with modified(change):
        links = bodies(export(tmp_path, "relations-patterns", "mujoco"))
    assert links["small_pinion"] == ["small_pinion", "small_pinion"]
    assert "small_pinion_2" not in links


def test_pattern_around_the_axis_of_the_joint(tmp_path):
    """
    The copy of a moving part around (or along) the axis of its own joint makes
    the same motion: it is rigidly attached to the seed, even if the axis is
    carried by the body. Here, the copy of the small pinion is moved above it
    """

    def change(definition, features):
        if definition:
            assembly = definition["rootAssembly"]
            seeds = assembly["patterns"][0]["seedToPatternInstances"]
            ((seed, (copied,)),) = seeds.items()
            transforms = {
                occurrence["path"][0]: occurrence
                for occurrence in assembly["occurrences"]
            }
            transform = list(transforms[seed]["transform"])
            transform[11] += 0.02  # z is the axis of the joint
            transforms[copied]["transform"] = transform

    with modified(change):
        links = bodies(export(tmp_path, "relations-patterns", "mujoco"))
    assert links["small_pinion"] == ["small_pinion", "small_pinion"]
    assert "small_pinion_2" not in links


def test_pattern_with_references_moving_relatively(tmp_path, capsys):
    """
    Two directions carried by parts that move relatively to each other: nothing
    can be attached
    """

    def change(definition, features):
        if features and any(
            f["typeName"] == "BTMAssemblyPatternFeature" for f in features["features"]
        ):
            parameters = pattern_feature(features, "Linear pattern 2")
            parameters["enableDirection2"]["value"] = True
            query = copy.deepcopy(parameters["direction"]["queries"][0])
            moving = pattern_feature(features, "Linear pattern 1")["seeds"]["queries"][
                0
            ]
            query["message"]["path"] = moving["message"]["path"]
            parameters["direction2"]["queries"] = [query]

    with modified(change):
        links = bodies(export(tmp_path, "relations-patterns", "mujoco"))
    assert links["body"] == ["body", "pinion"]
    output = capsys.readouterr().out
    assert "Pinion <3>, copied by Linear pattern 2, can't be attached" in output


def test_suppressed_pattern(tmp_path):
    """The copies of a suppressed pattern are ignored (they don't exist)"""

    def change(definition, features):
        if definition:
            for pattern in definition["rootAssembly"]["patterns"]:
                pattern["suppressed"] = True
                for copies in pattern["seedToPatternInstances"].values():
                    root = definition["rootAssembly"]
                    root["instances"] = [
                        i for i in root["instances"] if i["id"] not in copies
                    ]
                    root["occurrences"] = [
                        o for o in root["occurrences"] if o["path"][0] not in copies
                    ]

    with modified(change):
        links = bodies(export(tmp_path, "relations-patterns", "mujoco"))
    assert links["body"] == ["body", "pinion"]
    assert "small_pinion_2" not in links


RACK = "MzHkXsFGV4P2qUREu"  # Rack <1> of the relations robot


def test_pattern_inside_repeated_subassemblies(tmp_path):
    """
    A pattern inside an articulated sub-assembly, along an edge of its moving
    rack: in each instance, the copy follows its own rack
    """

    def change(definition, features):
        if definition:
            subassembly = definition["subAssemblies"][0]
            rack = next(i for i in subassembly["instances"] if i["id"] == RACK)
            duplicate = {**copy.deepcopy(rack), "id": "COPY", "name": "Rack <3>"}
            subassembly["instances"].append(duplicate)
            subassembly["patterns"] = [
                {
                    "id": "PATTERN",
                    "name": "Linear pattern",
                    "type": "LINEAR",
                    "suppressed": False,
                    "seedToPatternInstances": {rack["id"]: ["COPY"]},
                }
            ]
            occurrences = definition["rootAssembly"]["occurrences"]
            for occurrence in list(occurrences):
                if occurrence["path"][-1] == rack["id"]:
                    new = copy.deepcopy(occurrence)
                    new["path"][-1] = "COPY"
                    new["transform"][11] += 0.1
                    occurrences.append(new)
        elif any(f["message"]["name"] == "dof_rack" for f in features["features"]):
            parameters = [
                {
                    "message": {
                        "parameterId": name,
                        "queries": [{"message": {"path": [RACK]}}],
                    }
                }
                for name in ("seeds", "direction")
            ]
            message = {"name": "Linear pattern", "parameters": parameters}
            features["features"].append(
                {"typeName": "BTMAssemblyPatternFeature", "message": message}
            )

    with modified(change):
        links = bodies(export(tmp_path, "relations-subassemblies", "mujoco"))
    assert sorted(len(m) for m in links.values()) == [1] * 8 + [2] * 2
    assert [m for m in links.values() if len(m) == 2] == [["rack", "rack"]] * 2
