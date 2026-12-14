from __future__ import annotations
import math
import numpy as np
from xml.sax.saxutils import escape


def xml_escape(unescaped: str) -> str:
    """
    Escapes XML characters in a string so that it can be safely added to an XML file
    """
    return escape(unescaped, entities={"'": "&apos;", '"': "&quot;"})


def xml_comment_escape(text: str) -> str:
    """
    Makes a string safe to be put in an XML comment, which can't contain "--"
    """
    while "--" in text:
        text = text.replace("--", "- -")
    return text


def uri_path(path: str) -> str:
    """Use portable forward slashes in exported mesh URIs."""
    return path.replace("\\", "/")


def geom_property_elements(properties: dict | list, output_format: str) -> str:
    """
    geom_properties of a geometry as XML elements (URDF and SDF). A None value
    (null in config.json) adds nothing.
    """
    if isinstance(properties, list):
        raise Exception(
            f"geom_properties: lists (one geometry per entry) are only supported "
            f"by the MuJoCo export, not by {output_format}"
        )
    return "".join(
        f"<{key}>{xml_escape(str(value))}</{key}>"
        for key, value in properties.items()
        if value is not None
    )


def rotation_matrix_to_rpy(R):
    """
    Converts a rotation matrix to rpy Euler angles
    """
    sy = math.sqrt(R[0, 0] * R[0, 0] + R[1, 0] * R[1, 0])

    singular = sy < 1e-6

    if not singular:
        x = math.atan2(R[2, 1], R[2, 2])
        y = math.atan2(-R[2, 0], sy)
        z = math.atan2(R[1, 0], R[0, 0])
    else:
        x = math.atan2(-R[1, 2], R[1, 1])
        y = math.atan2(-R[2, 0], sy)
        z = 0

    return np.array([x, y, z])
