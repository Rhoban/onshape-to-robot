from __future__ import annotations
import numpy as np
import os
from .message import success, warning
from .robot import Robot, Link, Part, Joint
from .config import Config
from .geometry import Box, Cylinder, Sphere, Mesh, Shape
from .exporter import Exporter
from .exporter_utils import (
    xml_escape,
    xml_comment_escape,
    uri_path,
    rotation_matrix_to_rpy,
    geom_property_elements,
)

MODEL_CONFIG_XML = """
<?xml version="1.0" ?>
<model>
    <name>%s</name>
    <version>1.0</version>
    <sdf version="1.7">%s</sdf>
    <author>
        <name></name>
        <email></email>
    </author>
    <description></description>
</model>
"""


class ExporterSDF(Exporter):
    def __init__(self, config: Config | None = None):
        super().__init__()
        self.config: Config = config

        self.ext: str = "sdf"
        self.no_dynamics: bool = False
        self.additional_xml: str = ""

        if config is not None:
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
        self.append('<sdf version="1.7">')
        self.append(f'<model name="{xml_escape(robot.name)}">')

        self.find_link_names(robot)

        for base_link in robot.base_links:
            self.add_link(robot, base_link)

        if self.additional_xml:
            self.append(self.additional_xml)

        self.append("</model>")
        self.append("</sdf>")

        return self.xml

    def find_link_names(self, robot: Robot):
        """
        SDF forbids two elements of a model (links, joints, frames) with the
        same name, e.g. a part "pinion" moved by the DOF "pinion". Such links
        are suffixed with "_link", and such frames with "_frame"
        """
        joints = {joint.name for joint in robot.joints}
        frames = {frame for link in robot.links for frame in link.frames}
        taken = joints | frames | {link.name for link in robot.links}

        def unique(name: str, suffix: str) -> str:
            new_name, index = f"{name}{suffix}", 2
            while new_name in taken:
                new_name, index = f"{name}{suffix}_{index}", index + 1
            taken.add(new_name)
            return new_name

        self.link_names = {}
        for link in robot.links:
            name = link.name
            # The link must not be named like a joint, a frame, or make its
            # fixed joint to the world named like a joint
            if (
                name in joints
                or name in frames
                or (link.fixed and f"{name}_fixed_world" in joints)
            ):
                name = unique(link.name, "_link")
                print(
                    warning(
                        f"WARNING: a joint or frame is named {link.name}, the link "
                        f"{link.name} is named {name} in the SDF"
                    )
                )
            self.link_names[id(link)] = name

        self.frame_names = {}
        for link in robot.links:
            for frame in link.frames:
                if frame in joints:
                    self.frame_names[frame] = unique(frame, "_frame")
                    print(
                        warning(
                            f"WARNING: a joint is named {frame}, the frame {frame} is "
                            f"named {self.frame_names[frame]} in the SDF"
                        )
                    )

    def link_name(self, link: Link) -> str:
        return self.link_names.get(id(link), link.name)

    def add_inertial(
        self, mass: float, com: np.ndarray, inertia: np.ndarray, frame: str = ""
    ):
        # Unless "no_dynamics" is set, we make sure that mass and inertia
        # are not zero
        if not self.no_dynamics:
            mass = max(1e-9, mass)
            inertia[0, 0] = max(1e-9, inertia[0, 0])
            inertia[1, 1] = max(1e-9, inertia[1, 1])
            inertia[2, 2] = max(1e-9, inertia[2, 2])

        self.append("<inertial>")
        self.append(
            '<pose>%g %g %g 0 0 0</pose>'
            % self.config.round((
                com[0],
                com[1],
                com[2],
            ))
        )
        self.append("<mass>%g</mass>" % self.config.round(mass))
        self.append(
            "<inertia><ixx>%g</ixx><ixy>%g</ixy><ixz>%g</ixz><iyy>%g</iyy><iyz>%g</iyz><izz>%g</izz></inertia>"
            % self.config.round((
                inertia[0, 0],
                inertia[0, 1],
                inertia[0, 2],
                inertia[1, 1],
                inertia[1, 2],
                inertia[2, 2],
            ))
        )
        self.append("</inertial>")

    def append_material(self, color: np.ndarray):
        self.append(f"<material>")
        self.append("<ambient>%g %g %g %g</ambient>" % self.config.round((color[0], color[1], color[2], color[3])))
        self.append("<diffuse>%g %g %g %g</diffuse>" % self.config.round((color[0], color[1], color[2], color[3])))
        self.append("<specular>0.1 0.1 0.1 1</specular>")
        self.append("<emissive>0 0 0 0</emissive>")
        self.append("</material>")

    def add_mesh(
        self,
        link: Link,
        part: Part,
        node: str,
        T_world_link: np.ndarray,
        mesh: Mesh,
        mesh_n: int,
    ):
        """
        Add a mesh node (e.g. STL) to the SDF file
        """
        self.append(f'<{node} name="{xml_escape(part.name)}_{node}_mesh_{mesh_n}">')

        T_link_part = np.linalg.inv(T_world_link) @ part.T_world_part
        self.append(self.pose(T_link_part, relative_to=self.link_name(link)))

        mesh_file = uri_path(mesh.filename)
        # Gazebo resolves model:// URIs with the name of the model directory
        # (where model.config is), which can differ from the robot name
        model_directory = os.path.basename(self.config.output_directory)

        self.append("<geometry>")
        self.append(
            f"<mesh><uri>model://{xml_escape(model_directory)}/{xml_escape(mesh_file)}</uri></mesh>"
        )
        self.append("</geometry>")

        if node == "visual":
            self.append_material(mesh.color)

        # Apply properties based on node type (visual or collision)
        properties = mesh.visual_properties if node == "visual" else mesh.collision_properties
        self.append(geom_property_elements(properties, "SDF"))

        self.append(f"</{node}>")

    def add_shape(
        self,
        link: Link,
        part: Part,
        node: str,
        T_world_link: np.ndarray,
        shape: Shape,
        shape_n: int,
    ):
        """
        Add shapes (box, sphere and cylinder) nodes to the SDF.
        """
        self.append(f'<{node} name="{xml_escape(part.name)}_{node}_shapes_{shape_n}">')

        T_link_shape = (
            np.linalg.inv(T_world_link) @ part.T_world_part @ shape.T_part_shape
        )
        self.append(self.pose(T_link_shape, relative_to=self.link_name(link)))

        self.append("<geometry>")
        if isinstance(shape, Box):
            self.append("<box><size>%g %g %g</size></box>" % self.config.round(tuple(shape.size)))
        elif isinstance(shape, Cylinder):
            self.append(
                "<cylinder><length>%g</length><radius>%g</radius></cylinder>"
                % self.config.round((shape.length, shape.radius))
            )
        elif isinstance(shape, Sphere):
            self.append("<sphere><radius>%g</radius></sphere>" % self.config.round((shape.radius,)))
        self.append("</geometry>")

        if node == "visual":
            self.append_material(shape.color)

        # Apply properties based on node type (visual or collision)
        properties = shape.visual_properties if node == "visual" else shape.collision_properties
        self.append(geom_property_elements(properties, "SDF"))

        self.append(f"</{node}>")

    def add_geometries(self, link: Link, part: Part, T_world_link: np.ndarray):
        """
        Add a part geometries
        """
        shape_n = 0
        for shape in part.shapes:
            if shape.visual:
                shape_n += 1
                self.add_shape(link, part, "visual", T_world_link, shape, shape_n)
            if shape.collision:
                shape_n += 1
                self.add_shape(link, part, "collision", T_world_link, shape, shape_n)

        mesh_n = 0
        for mesh in part.meshes:
            if mesh.visual:
                mesh_n += 1
                self.add_mesh(link, part, "visual", T_world_link, mesh, mesh_n)
            if mesh.collision:
                mesh_n += 1
                self.add_mesh(link, part, "collision", T_world_link, mesh, mesh_n)

    def add_joint(self, joint: Joint, T_world_link: np.ndarray):
        self.append(f"<!-- Joint from {xml_comment_escape(joint.parent.name)} to {xml_comment_escape(joint.child.name)} -->")

        joint_type = joint.properties.get("type", joint.joint_type)
        # Continuous joints are revolute joints without limits (Gazebo doesn't
        # support the continuous type, and replaces it with a fixed joint)
        sdf_type = "revolute" if joint_type == "continuous" else joint_type
        self.append(f'<joint name="{xml_escape(joint.name)}" type="{sdf_type}">')

        T_link_joint = np.linalg.inv(T_world_link) @ joint.T_world_joint
        self.append(self.pose(T_link_joint, relative_to=self.link_name(joint.parent)))

        self.append(f"<parent>{xml_escape(self.link_name(joint.parent))}</parent>")
        self.append(f"<child>{xml_escape(self.link_name(joint.child))}</child>")

        # Fixed and ball joints have no axis
        if joint_type in ("fixed", "ball"):
            self.append("</joint>")
            return

        self.append("<axis>")
        self.append("<xyz>%g %g %g</xyz>" % self.config.round(tuple(joint.axis)))

        self.append("<limit>")
        if "max_effort" in joint.properties:
            self.append("<effort>%g</effort>" % self.config.round(joint.properties["max_effort"]))
        else:
            self.append("<effort>10</effort>")

        if "max_velocity" in joint.properties:
            self.append("<velocity>%g</velocity>" % self.config.round(joint.properties["max_velocity"]))
        else:
            self.append("<velocity>10</velocity>")

        joint_limits = joint.properties.get("limits", joint.limits)
        if joint_limits is None:
            if joint_type == "revolute":
                joint_limits = [-np.pi, np.pi]
            if joint_type == "prismatic":
                joint_limits = [-1, 1]

        # Continuous joints have no limits
        if joint_limits is not None:
            self.append(f"<lower>{self.config.round(joint_limits[0])}</lower>")
            self.append(f"<upper>{self.config.round(joint_limits[1])}</upper>")
        self.append("</limit>")

        if len(joint.relations) > 1:
            print(
                warning(
                    f"WARNING: SDF can only express one mimic relation for "
                    f"{joint.name}; exporting the first of {len(joint.relations)}"
                )
            )

        if joint.relations:
            relation = joint.relations[0]
            self.append(
                f'<mimic joint="{xml_escape(relation.source_joint)}"><multiplier>{self.config.round(relation.ratio)}</multiplier></mimic>'
            )

        self.append("<dynamics>")
        self.append(f"<friction>{joint.properties.get('friction', 0.)}</friction>")
        self.append(f"<damping>{joint.properties.get('damping', 0.)}</damping>")
        self.append("</dynamics>")

        self.append("</axis>")

        self.append("</joint>")

    def add_frame(
        self,
        link: Link,
        frame: str,
        T_world_link: np.ndarray,
        T_world_frame: np.ndarray,
    ):
        self.append(f"<!-- Frame {xml_comment_escape(frame)} -->")
        T_link_frame = np.linalg.inv(T_world_link) @ T_world_frame

        frame = self.frame_names.get(frame, frame)
        self.append(f'<frame name="{xml_escape(frame)}">')
        self.append(self.pose(T_link_frame, relative_to=self.link_name(link)))
        self.append("</frame>")

    def add_link(self, robot: Robot, link: Link, joint: Joint = None):
        """
        Adds a link recursively to the SDF file
        """
        self.append(f"<!-- Link {xml_comment_escape(link.name)} -->")
        self.append(f'<link name="{xml_escape(self.link_name(link))}">')

        T_world_link = np.eye(4)
        if joint is not None:
            T_world_link = joint.T_world_joint

        # Adding inertial properties
        mass, com, inertia = link.get_dynamics(T_world_link)
        self.add_inertial(mass, com, inertia, self.link_name(link))

        relative_to = ""
        if joint is not None:
            relative_to = joint.name
        self.append(self.pose(np.eye(4), relative_to=relative_to))

        # Adding geometry objects
        for part in link.parts:
            self.append(f"<!-- Part {xml_comment_escape(part.name)} -->")
            self.add_geometries(link, part, T_world_link)

        self.append("</link>")

        if link.fixed:
            name = xml_escape(self.link_name(link))
            self.append(f'<joint name="{name}_fixed_world" type="fixed">')
            self.append(f"<parent>world</parent>")
            self.append(f"<child>{name}</child>")
            self.append("</joint>")

        # Adding frames attached to current link
        for frame, T_world_frame in link.frames.items():
            self.add_frame(link, frame, T_world_link, T_world_frame)

        # Adding joints and children links
        for joint in robot.get_link_joints(link):
            self.add_link(robot, joint.child, joint)
            self.add_joint(joint, T_world_link)

    def pose(self, matrix: np.ndarray, relative_to: str = ""):
        """
        Transforms a transformation matrix into a SDF pose tag
        """
        relative = ""
        if relative_to:
            relative = f' relative_to="{xml_escape(relative_to)}"'

        sdf = "<pose%s>%g %g %g %g %g %g</pose>"

        return sdf % (relative, *self.config.round((*matrix[:3, 3], *rotation_matrix_to_rpy(matrix))))

    def write_xml(self, robot: Robot, filename: str) -> str:
        model_config = MODEL_CONFIG_XML % (
            xml_escape(robot.name),
            xml_escape(os.path.basename(filename)),
        )

        super().write_xml(robot, filename)

        dirname = os.path.dirname(filename)
        with open(dirname + "/model.config", "w", encoding="utf-8") as file:
            file.write(model_config)
            print(success(f"* Writing model.config"))
