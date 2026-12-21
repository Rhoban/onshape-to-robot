from __future__ import annotations
import numpy as np
import os
import fnmatch
import re
from collections import Counter
from .message import success, warning, info
from .robot import Robot, Link, Part, Joint, Closure
from .config import Config
from .geometry import Box, Cylinder, Sphere, Mesh, Shape
from .exporter import Exporter
from .exporter_utils import (
    xml_escape,
    xml_comment_escape,
    rotation_matrix_to_rpy,
    uri_path,
)
from transforms3d.quaternions import mat2quat

# Equality constraints (closing constraints and relations) are soft in MuJoCo.
# With its defaults (solref="0.02 1" solimp="0.9 0.95 0.001"), closed loops
# drifted by about 1 cm under gravity: they are made stiffer by default. The
# time constant of solref can't be below twice the time step (0.002 s by
# default), MuJoCo raises it otherwise.
DEFAULT_EQUALITY_ATTRIBUTES = {"solref": "0.004 1", "solimp": "0.99 0.999 0.001"}
DEFAULT_TIMESTEP = 0.002
# Above this time constant, closed loops drift noticeably
SOFT_TIME_CONSTANT = 0.01


class ExporterMuJoCo(Exporter):
    def __init__(self, config: Config | None = None):
        super().__init__()
        self.config: Config = config

        self.no_dynamics: bool = False
        self.additional_xml: str = ""
        self.meshes: list = []
        # Meshes of surfaces (no volume), with a shell inertia for MuJoCo
        self.shell_meshes: set = set()
        self.materials: dict = {}
        self.equalities: dict = {}

        if config is not None:
            self.equalities = self.config.get("equalities", {})
            self.no_dynamics = config.no_dynamics
            additional_xml_file = config.get("additional_xml", None, required=False)
            if isinstance(additional_xml_file, str):
                self.add_additional_xml(additional_xml_file)
            elif isinstance(additional_xml_file, list):
                for filename in additional_xml_file:
                    self.add_additional_xml(filename)

    def add_additional_xml(self, xml_file: str):
        self.additional_xml += f"<!-- Additional {xml_comment_escape(xml_file)} -->"
        with open(
            self.config.output_directory + "/" + xml_file, "r", encoding="utf-8"
        ) as file:
            self.additional_xml += file.read()

    def append(self, line: str):
        self.xml += line

    def build(self, robot: Robot):
        self.xml = ""
        self.append('<?xml version="1.0" ?>')
        self.append("<!-- Generated using onshape-to-robot -->")
        if self.config:
            self.append(f"<!-- Onshape {xml_comment_escape(self.config.printable_version())} -->")
        self.append(f'<mujoco model="{xml_escape(robot.name)}">')
        self.append(
            f'<compiler angle="radian" meshdir="{xml_escape(self.config.assets_directory)}" autolimits="true" />'
        )

        # Boilerplate
        self.default_class = robot.name
        self.append("<default>")
        self.append(f'<default class="{xml_escape(self.default_class)}">')
        self.append('<joint frictionloss="0.1" armature="0.005"/>')
        self.append('<position kp="50" dampratio="1" />')
        self.append('<default class="visual">')
        self.append('<geom type="mesh" contype="0" conaffinity="0" group="2"/>')
        self.append("</default>")
        self.append('<default class="collision">')
        self.append('<geom group="3"/>')
        self.append("</default>")
        self.append("</default>")
        self.append("</default>")

        if self.additional_xml:
            self.append(self.additional_xml)

        # Adding robot links
        self.append("<worldbody>")
        for base_link in robot.base_links:
            self.add_link(robot, base_link)
        self.append("</worldbody>")

        # Asset (mesh & materials)
        self.append("<asset>")
        # Unique meshes, in a deterministic order (iterating a set of strings
        # gives a different order at each run)
        for mesh_file in dict.fromkeys(self.meshes):
            # MuJoCo can't compute the volume inertia of a surface
            shell = ' inertia="shell"' if mesh_file in self.shell_meshes else ""
            self.append(f'<mesh file="{xml_escape(mesh_file)}"{shell} />')
        for material_name, color in self.materials.items():
            color_str = "%g %g %g %g" % self.config.round(tuple(color))
            self.append(f'<material name="{xml_escape(material_name)}" rgba="{color_str}" />')
        self.append("</asset>")

        # Adding actuators
        self.add_actuators(robot)

        # Adding equalities (loop closure)
        self.add_equalities(robot)

        self.append("</mujoco>")

        return self.xml

    def add_actuators(self, robot: Robot):
        self.append("<actuator>")

        for joint in robot.joints:
            if joint.joint_type == "fixed":
                continue

            # Suppose joints with relation equality is not actuated, unless specified
            guess_actuated = not joint.relations

            if (
                joint.properties.get("actuated", guess_actuated)
                and joint.joint_type != Joint.BALL
            ):
                type = joint.properties.get("type", "position")
                actuator_class = joint.properties.get("class", self.default_class)
                actuator: str = f'<{type} class="{xml_escape(actuator_class)}" name="{xml_escape(joint.name)}" joint="{xml_escape(joint.name)}" '

                for key in "kp", "kv", "dampratio":
                    if key in joint.properties:
                        actuator += f'{key}="{joint.properties[key]}" '

                if "forcerange" in joint.properties:
                    actuator += f'forcerange="-{joint.properties["forcerange"]} {joint.properties["forcerange"]}" '

                joint_limits = joint.properties.get("limits", joint.limits)
                limits_are_set = joint.properties.get("limits", False) != False
                if joint_limits and (type == "position" or limits_are_set):
                    if joint.properties.get("range", True) and type == "position":
                        actuator += f'inheritrange="1" '
                    else:
                        actuator += f'ctrlrange="{self.config.round(joint_limits[0])} {self.config.round(joint_limits[1])}" '

                actuator += "/>"
                self.append(actuator)

        self.append("</actuator>")

    def get_equality_attributes(self, name1: str, name2: str) -> str:
        """
        Attributes of the equality constraint between name1 and name2 (sites
        of a closing constraint, or joints of a relation): the defaults,
        overridden by the "equalities" entries matching both names
        """
        all_attributes = dict(DEFAULT_EQUALITY_ATTRIBUTES)
        for name, attributes in self.equalities.items():
            if fnmatch.fnmatch(name1, name) and fnmatch.fnmatch(name2, name):
                all_attributes.update(attributes)
        self.check_solref(all_attributes.get("solref"))

        return " ".join(
            f'{key}="{xml_escape(str(value))}"'
            for key, value in all_attributes.items()
            if value is not None
        ) + " "

    def timestep(self) -> float:
        """Time step of the simulation (MuJoCo default, or set in additional_xml)"""
        match = re.search(r'timestep\s*=\s*"([^"]+)"', self.additional_xml)
        try:
            return float(match.group(1)) if match else DEFAULT_TIMESTEP
        except ValueError:
            return DEFAULT_TIMESTEP

    def check_solref(self, solref) -> None:
        """Counts the equalities with a too low, or soft, time constant"""
        try:
            time_constant = float(str(solref).split()[0])
        except (ValueError, IndexError):
            return
        # A negative value is a direct stiffness
        if 0 < time_constant < 2 * self.timestep():
            self.solref_issues["low", time_constant] += 1
        elif time_constant > SOFT_TIME_CONSTANT:
            self.solref_issues["soft", time_constant] += 1

    def warn_solref_issues(self):
        for (issue, time_constant), count in sorted(self.solref_issues.items()):
            if issue == "low":
                print(
                    warning(
                        f"WARNING: {count} equality constraint(s) with a solref time "
                        f"constant of {time_constant} s: MuJoCo raises it to twice the "
                        f"time step ({2 * self.timestep()} s)"
                    )
                )
            else:
                print(
                    warning(
                        f"WARNING: {count} equality constraint(s) are soft (solref time "
                        f"constant of {time_constant} s): closed loops can drift by "
                        "several millimeters in simulation"
                    )
                )

    def add_equalities(self, robot: Robot):
        relations = [
            (joint, relation) for joint in robot.joints for relation in joint.relations
        ]
        if robot.closures or relations:
            attributes = " ".join(
                f'{key}="{value}"' for key, value in DEFAULT_EQUALITY_ATTRIBUTES.items()
            )
            print(
                info(
                    f"* MuJoCo: {len(robot.closures)} closing constraint(s) and "
                    f"{len(relations)} relation(s), written as equality constraints "
                    f"with {attributes} by default (see the \"equalities\" entry)"
                )
            )

        self.solref_issues = Counter()
        self.append("<equality>")
        for closure in robot.closures:
            attributes = self.get_equality_attributes(closure.frame1, closure.frame2)

            if closure.closure_type == Closure.FIXED:
                self.append(
                    f'<weld site1="{xml_escape(closure.frame1)}" site2="{xml_escape(closure.frame2)}" {attributes}/>'
                )
            elif closure.closure_type == Closure.REVOLUTE:
                self.append(
                    f'<connect site1="{xml_escape(closure.frame1)}" site2="{xml_escape(closure.frame2)}" {attributes}/>'
                )
            elif closure.closure_type == Closure.BALL:
                self.append(
                    f'<connect site1="{xml_escape(closure.frame1)}" site2="{xml_escape(closure.frame2)}" {attributes}/>'
                )
            else:
                print(
                    warning(
                        f"Closure type: {closure.closure_type} is not supported with MuJoCo equality constraints"
                    )
                )

        for joint, relation in relations:
            source = relation.source_joint
            attributes = self.get_equality_attributes(joint.name, source)
            self.append(
                f'<joint joint1="{xml_escape(joint.name)}" joint2="{xml_escape(source)}" polycoef="0 {self.config.round(relation.ratio)} 0 0 0" {attributes}/>'
            )

        self.append("</equality>")
        self.warn_solref_issues()

    def add_inertial(self, mass: float, com: np.ndarray, inertia: np.ndarray):
        # Ensuring epsilon masses and inertias
        mass = max(1e-9, mass)
        inertia[0, 0] = max(1e-9, inertia[0, 0])
        inertia[1, 1] = max(1e-9, inertia[1, 1])
        inertia[2, 2] = max(1e-9, inertia[2, 2])

        # Populating body inertial properties
        # https://mujoco.readthedocs.io/en/stable/XMLreference.html#body-inertial
        inertial: str = "<inertial "
        inertial += 'pos="%g %g %g" ' % self.config.round(tuple(com))
        inertial += 'mass="%g" ' % self.config.round(mass)
        inertial += 'fullinertia="%s" ' % self.full_inertia(inertia)
        inertial += " />"
        self.append(inertial)

    def full_inertia(self, inertia: np.ndarray) -> str:
        """
        Inertia as written in fullinertia (ixx iyy izz ixy ixz iyz).

        MuJoCo rejects an inertia whose principal moments don't satisfy the
        triangle inequality (A + B >= C). For flat parts, C is very close to
        A + B and rounding the written values can break the inequality: the
        same small value is then added to the diagonal, which keeps the
        principal axes and fixes it.
        """
        values = self.config.round(
            (
                inertia[0, 0],
                inertia[1, 1],
                inertia[2, 2],
                inertia[0, 1],
                inertia[0, 2],
                inertia[1, 2],
            )
        )
        # Values as read by MuJoCo
        written = [float("%g" % value) for value in values]
        ixx, iyy, izz, ixy, ixz, iyz = written
        if ixy == ixz == iyz == 0:
            moments = sorted([ixx, iyy, izz])
        else:
            moments = np.linalg.eigvalsh(
                [[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]]
            )
        # Computed like MuJoCo checks it (A + B >= C)
        violation = moments[2] - (moments[0] + moments[1])
        if violation <= 0:
            return "%g %g %g %g %g %g" % values

        delta = violation + 1e-9 * moments[2]
        diagonal = ["%.17g" % (value + delta) for value in written[:3]]
        return " ".join(diagonal + ["%g" % value for value in values[3:]])

    def geom_properties_list(self, properties: dict | list) -> list:
        """
        geom_properties of a geometry, as a list: a geom is added for each
        entry (a single one for a dict)
        """
        return properties if isinstance(properties, list) else [properties]

    def append_geom(self, attributes: dict, properties: dict) -> dict:
        """
        Adds a geom node, and returns its attributes. The properties (from
        geom_properties) override the attributes, and a None value (null in
        config.json) removes one.
        """
        attributes = {
            key: value
            for key, value in {**attributes, **properties}.items()
            if value is not None
        }
        geom = "<geom "
        for key, value in attributes.items():
            geom += f'{key}="{xml_escape(str(value))}" '
        geom += " />"
        self.append(geom)

        return attributes

    def add_mesh(self, part: Part, class_: str, T_world_link: np.ndarray, mesh: Mesh):
        """
        Add a mesh node (e.g. STL) to the MuJoCo file
        """
        # Retrieving mesh file and material name
        mesh_file = uri_path(
            os.path.relpath(
                self.config.output_directory + "/" + mesh.filename,
                self.config.asset_path(""),
            )
        )
        mesh_file_no_ext = ".".join(os.path.basename(mesh_file).split(".")[:-1])
        material_name = mesh_file_no_ext + "_material"

        # Relative frame
        T_link_part = np.linalg.inv(T_world_link) @ part.T_world_part

        # Apply properties based on class (visual or collision)
        properties = mesh.visual_properties if class_ == "visual" else mesh.collision_properties
        for entry in self.geom_properties_list(properties):
            attributes = {
                "type": "mesh",
                "class": class_,
                **self.pos_quat_attributes(T_link_part),
                "mesh": mesh_file_no_ext,
                "material": material_name,
            }
            if entry.get("type", "mesh") != "mesh":
                # The mesh is replaced with another geometry type
                del attributes["mesh"]
            geom = self.append_geom(attributes, entry)

            # Adding the mesh and material to appear in the assets section
            if geom.get("type") == "mesh" and geom.get("mesh") == mesh_file_no_ext:
                self.meshes.append(mesh_file)
                if getattr(mesh, "surface", False):
                    self.shell_meshes.add(mesh_file)
            if geom.get("material") == material_name:
                self.materials[material_name] = mesh.color

    def add_shape(
        self, part: Part, class_: str, T_world_link: np.ndarray, shape: Shape
    ):
        """
        Add pure shape geometry.
        """
        T_link_shape = (
            np.linalg.inv(T_world_link) @ part.T_world_part @ shape.T_part_shape
        )
        attributes = {"class": class_, **self.pos_quat_attributes(T_link_shape)}

        if isinstance(shape, Box):
            attributes["type"] = "box"
            attributes["size"] = "%g %g %g" % self.config.round(tuple(shape.size / 2))
        elif isinstance(shape, Cylinder):
            attributes["type"] = "cylinder"
            attributes["size"] = "%g %g" % (
                self.config.round(shape.radius),
                self.config.round(shape.length / 2),
            )
        elif isinstance(shape, Sphere):
            attributes["type"] = "sphere"
            attributes["size"] = "%g" % self.config.round(shape.radius)

        material_name = None
        if class_ == "visual":
            material_name = f"{part.name}_material"
            attributes["material"] = material_name

        # Apply properties based on class (visual or collision)
        properties = shape.visual_properties if class_ == "visual" else shape.collision_properties
        for entry in self.geom_properties_list(properties):
            geom = self.append_geom(attributes, entry)
            if material_name is not None and geom.get("material") == material_name:
                self.materials[material_name] = shape.color

    def add_geometries(self, part: Part, T_world_link: np.ndarray):
        """
        Add a part geometries
        """
        for shape in part.shapes:
            if shape.visual:
                self.add_shape(part, "visual", T_world_link, shape)
            if shape.collision:
                self.add_shape(part, "collision", T_world_link, shape)

        for mesh in part.meshes:
            if mesh.visual:
                self.add_mesh(part, "visual", T_world_link, mesh)
            if mesh.collision:
                self.add_mesh(part, "collision", T_world_link, mesh)

    def add_joint(self, joint: Joint):
        self.append(f"<!-- Joint from {xml_comment_escape(joint.parent.name)} to {xml_comment_escape(joint.child.name)} -->")
        if joint.joint_type == "fixed":
            self.append(f'<!-- Joint is "fixed", skipping it -->')
            return

        joint_xml: str = "<joint "
        joint_xml += 'axis="%g %g %g" ' % self.config.round(tuple(joint.axis))
        joint_xml += f'name="{xml_escape(joint.name)}" '
        if joint.joint_type in (Joint.REVOLUTE, Joint.CONTINUOUS):
            joint_xml += 'type="hinge" '
        elif joint.joint_type == Joint.PRISMATIC:
            joint_xml += 'type="slide" '
        elif joint.joint_type == Joint.BALL:
            joint_xml += 'type="ball" '
        else:
            print(warning(f"Unknown joint type: {joint.joint_type}"))

        joint_limits = joint.properties.get("limits", joint.limits)
        if joint_limits is not None and joint.properties.get("range", True):
            joint_xml += f'range="{self.config.round(joint_limits[0])} {self.config.round(joint_limits[1])}" '

        for key in (
            "class",
            "frictionloss",
            "armature",
            "damping",
            "stiffness",
            "solreffriction",
            "solimpfriction",
        ):
            if key in joint.properties:
                value = joint.properties[key]
                # Several values (e.g. solreffriction) can be given as a list
                if isinstance(value, (list, tuple)):
                    value = " ".join(str(item) for item in value)
                joint_xml += f'{key}="{xml_escape(str(value))}" '

        joint_xml += " />"
        self.append(joint_xml)

    def add_frame(
        self,
        frame: str,
        T_world_link: np.ndarray,
        T_world_frame: np.ndarray,
        group: int = 0,
    ):
        self.append(f"<!-- Frame {xml_comment_escape(frame)} -->")
        T_link_frame = np.linalg.inv(T_world_link) @ T_world_frame

        site: str = f'<site group="{group}" name="{xml_escape(frame)}" '
        site += self.pos_quat(T_link_frame) + " "
        site += " />"
        self.append(site)

    def add_link(
        self,
        robot: Robot,
        link: Link,
        parent_joint: Joint | None = None,
        T_world_parent: np.ndarray = np.eye(4),
    ):
        """
        Adds a link recursively to the URDF file
        """
        if parent_joint is None:
            T_world_link = np.eye(4)
        else:
            T_world_link = parent_joint.T_world_joint

        childclass = ""
        if parent_joint is None:
            childclass = f'childclass="{xml_escape(self.default_class)}" '
        self.append(f"<!-- Link {xml_comment_escape(link.name)} -->")
        T_parent_link = np.linalg.inv(T_world_parent) @ T_world_link
        self.append(
            f'<body name="{xml_escape(link.name)}" {self.pos_quat(T_parent_link)} {childclass}>'
        )

        if parent_joint is None:
            if not link.fixed:
                self.append(f'<freejoint name="{xml_escape(link.name)}_freejoint" />')
        else:
            self.add_joint(parent_joint)

        # Adding inertial properties
        mass, com, inertia = link.get_dynamics(T_world_link)
        self.add_inertial(mass, com, inertia)

        # Adding geometry objects
        for part in link.parts:
            self.append(f"<!-- Part {xml_comment_escape(part.name)} -->")
            self.add_geometries(part, T_world_link)

        # Adding frames attached to current link
        for frame, T_world_frame in link.frames.items():
            self.add_frame(frame, T_world_link, T_world_frame, group=3)

        # Adding joints and children links
        for joint in robot.get_link_joints(link):
            self.add_link(robot, joint.child, joint, T_world_link)

        self.append("</body>")

    def pos_quat(self, matrix: np.ndarray) -> str:
        """
        Turn a transformation matrix into 'pos="..." quat="..."' attributes
        """
        pos = matrix[:3, 3]
        quat = mat2quat(matrix[:3, :3])
        xml = 'pos="%g %g %g" quat="%g %g %g %g"' % self.config.round((*pos, *quat))

        return xml

    def pos_quat_attributes(self, matrix: np.ndarray) -> dict:
        """
        Turn a transformation matrix into pos and quat attributes
        """
        pos = matrix[:3, 3]
        quat = mat2quat(matrix[:3, :3])
        values = self.config.round((*pos, *quat))
        return {
            "pos": "%g %g %g" % values[:3],
            "quat": "%g %g %g %g" % values[3:],
        }

    def write_xml(self, robot: Robot, filename: str) -> str:
        super().write_xml(robot, filename)

        dirname = os.path.dirname(filename)
        scene_filename = dirname + "/scene.xml"
        if not os.path.exists(scene_filename):
            scene_xml: str = (
                os.path.dirname(os.path.realpath(__file__)) + "/assets/scene.xml"
            )
            with open(scene_xml, "r", encoding="utf-8") as file:
                scene_xml = file.read()
            scene_xml = scene_xml.format(robot_filename=os.path.basename(filename))
            with open(scene_filename, "w", encoding="utf-8") as file:
                file.write(scene_xml)
                print(success(f"* Writing scene.xml"))
        else:
            print(info(f"* scene.xml already exists, not over-writing it"))
