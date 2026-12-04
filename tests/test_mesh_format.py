import json
import os
import pickle
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pytest
from stl import mesh as stl_mesh

from onshape_to_robot.export import main
from onshape_to_robot.geometry import Mesh
from onshape_to_robot.robot import Joint, Link, Part, Robot

BLUE = np.array([0.2, 0.4, 0.6, 1.0])
RED = np.array([0.8, 0.1, 0.1, 0.5])


def write_cube_stl(filename: str):
    """
    Writes a 0.1 m cube as 12 triangles, each with its own copy of the vertices.
    """
    corners = np.array(
        [[x, y, z] for x in (0, 0.1) for y in (0, 0.1) for z in (0, 0.1)]
    )
    # Counter-clockwise when seen from outside
    faces = [
        [0, 1, 2],
        [1, 3, 2],  # x = 0
        [4, 6, 5],
        [5, 6, 7],  # x = 0.1
        [0, 4, 1],
        [1, 4, 5],  # y = 0
        [2, 3, 6],
        [3, 7, 6],  # y = 0.1
        [0, 2, 4],
        [2, 6, 4],  # z = 0
        [1, 5, 3],
        [3, 5, 7],  # z = 0.1
    ]
    cube = stl_mesh.Mesh(np.zeros(len(faces), dtype=stl_mesh.Mesh.dtype))
    cube.vectors[:] = corners[faces]
    cube.save(filename)


def make_robot_directory(path, output_format: str, **config) -> str:
    """
    Prepares a robot directory that can be exported with --convert, without
    Onshape: a config.json, a robot.pkl and a STL file in assets/. The base
    link and the arm link both use the cube STL, with different colors.
    """
    os.makedirs(path / "assets")
    write_cube_stl(str(path / "assets" / "cube.stl"))

    with open(path / "config.json", "w") as stream:
        json.dump(
            {"document_id": "offline", "output_format": output_format, **config}, stream
        )

    robot = Robot("test_robot")
    links = []
    for name, color in [("base", BLUE), ("arm", RED)]:
        link = Link(name)
        link.parts.append(
            Part(
                name + "_part",
                np.eye(4),
                1.0,
                np.zeros(3),
                np.eye(3) * 1e-3,
                meshes=[Mesh("assets/cube.stl", color)],
            )
        )
        robot.links.append(link)
        links.append(link)
    robot.base_links = [links[0]]
    robot.joints.append(
        Joint(
            "hinge", Joint.REVOLUTE, links[0], links[1], np.eye(4), limits=(-1.0, 1.0)
        )
    )

    with open(path / "robot.pkl", "wb") as stream:
        pickle.dump(robot, stream)

    return str(path)


def convert(monkeypatch, robot_path: str):
    monkeypatch.setattr(sys, "argv", ["onshape-to-robot", robot_path, "--convert"])
    main()


def read_obj(filename: str) -> dict:
    lines = {}
    with open(filename) as stream:
        for line in stream:
            keyword, *values = line.split()
            lines.setdefault(keyword, []).append(values)
    return lines


def test_obj_and_mtl_files(tmp_path, monkeypatch):
    robot_path = make_robot_directory(tmp_path / "robot", "urdf", mesh_format="obj")
    convert(monkeypatch, robot_path)

    obj = read_obj(f"{robot_path}/assets/cube.obj")
    assert obj["mtllib"] == [["cube.mtl"]]
    assert obj["usemtl"] == [["cube_material"]]
    # Duplicated vertices are merged, and flat faces share their normal
    assert len(obj["v"]) == 8
    assert len(obj["vn"]) == 6
    assert len(obj["f"]) == 12

    # Faces keep the STL triangles, with outward normals
    vertices = np.array(obj["v"], dtype=float)
    normals = np.array(obj["vn"], dtype=float)
    triangles = stl_mesh.Mesh.from_file(f"{robot_path}/assets/cube.stl").vectors
    for face, triangle in zip(obj["f"], triangles):
        indices = [[int(i) - 1 for i in corner.split("//")] for corner in face]
        np.testing.assert_allclose(
            vertices[[v for v, _ in indices]], triangle, atol=1e-7
        )
        normal = normals[indices[0][1]]
        assert np.dot(normal, triangle.mean(axis=0) - 0.05) > 0

    with open(f"{robot_path}/assets/cube.mtl") as stream:
        assert stream.read().split("\n") == [
            "newmtl cube_material",
            "Kd 0.2 0.4 0.6",
            "d 1",
            "",
        ]
    # The same STL with another color gets its own OBJ and material
    with open(f"{robot_path}/assets/cube__1.mtl") as stream:
        assert "Kd 0.8 0.1 0.1\nd 0.5\n" in stream.read()
    assert read_obj(f"{robot_path}/assets/cube__1.obj")["mtllib"] == [["cube__1.mtl"]]


@pytest.mark.parametrize("output_format", ["urdf", "sdf"])
def test_exporters_reference_obj(tmp_path, monkeypatch, output_format):
    robot_path = make_robot_directory(
        tmp_path / "robot", output_format, mesh_format="obj"
    )
    convert(monkeypatch, robot_path)

    tree = ET.parse(f"{robot_path}/robot.{output_format}")
    if output_format == "urdf":
        uris = [mesh.get("filename") for mesh in tree.iter("mesh")]
    else:
        uris = [uri.text for mesh in tree.iter("mesh") for uri in mesh.iter("uri")]
    assert uris
    assert all(uri.endswith(".obj") for uri in uris)
    assert any(uri.endswith("assets/cube.obj") for uri in uris)
    assert any(uri.endswith("assets/cube__1.obj") for uri in uris)


def test_mujoco_loads_obj(tmp_path, monkeypatch):
    mujoco = pytest.importorskip("mujoco")
    robot_path = make_robot_directory(tmp_path / "robot", "mujoco", mesh_format="obj")
    convert(monkeypatch, robot_path)

    tree = ET.parse(f"{robot_path}/robot.xml")
    files = sorted(mesh.get("file") for mesh in tree.iter("mesh"))
    assert files == ["cube.obj", "cube__1.obj"]

    model = mujoco.MjModel.from_xml_path(f"{robot_path}/scene.xml")
    assert model.nmesh == 2
    assert list(model.mesh_vertnum) == [8, 8]
    assert list(model.mesh_facenum) == [12, 12]


def test_stl_is_the_default(tmp_path, monkeypatch):
    robot_path = make_robot_directory(tmp_path / "robot", "urdf")
    convert(monkeypatch, robot_path)

    tree = ET.parse(f"{robot_path}/robot.urdf")
    assert all(
        mesh.get("filename").endswith("assets/cube.stl") for mesh in tree.iter("mesh")
    )
    assert not os.path.exists(f"{robot_path}/assets/cube.obj")


def test_unknown_mesh_format(tmp_path, monkeypatch):
    robot_path = make_robot_directory(tmp_path / "robot", "urdf", mesh_format="dae")
    with pytest.raises(Exception, match="mesh_format"):
        convert(monkeypatch, robot_path)
