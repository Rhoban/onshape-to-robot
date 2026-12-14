import os
import numpy as np
from stl import mesh as stl_mesh
from .config import Config
from .robot import Robot
from .processor import Processor
from .message import bright, info


class ProcessorMeshFormat(Processor):
    """
    Writes the meshes in another format than STL (OBJ, with a MTL material
    file carrying the part color).
    """

    def __init__(self, config: Config):
        super().__init__(config)

        self.mesh_format: str = config.get(
            "mesh_format", "stl", values_list=["stl", "obj"]
        )

    def process(self, robot: Robot):
        if self.mesh_format == "obj":
            print(bright("* Converting meshes to OBJ"))
            # Converted meshes, indexed by STL filename and color
            converted: dict = {}
            used_filenames: set = set()

            for link in robot.links:
                for part in link.parts:
                    for mesh in part.meshes:
                        if not mesh.filename.lower().endswith(".stl"):
                            continue

                        color = tuple(float(c) for c in mesh.color)
                        key = (mesh.filename, color)
                        if key not in converted:
                            obj_filename = self.obj_filename(
                                mesh.filename, used_filenames
                            )
                            used_filenames.add(obj_filename)
                            self.write_obj(mesh.filename, obj_filename, color)
                            converted[key] = obj_filename

                        mesh.filename = converted[key]

    def obj_filename(self, stl_filename: str, used_filenames: set) -> str:
        """
        OBJ filename next to the STL file. The same STL file can be used with
        different colors, in which case a suffix is added.
        """
        base = stl_filename[:-4]
        obj_filename = base + ".obj"
        k = 1
        while obj_filename in used_filenames:
            obj_filename = f"{base}__{k}.obj"
            k += 1

        return obj_filename

    def write_obj(self, stl_filename: str, obj_filename: str, color: tuple):
        """
        Converts a STL file to an OBJ file (with shared vertices and flat
        normals) and its MTL material file
        """
        stl_path = os.path.join(self.config.output_directory, stl_filename)
        obj_path = os.path.join(self.config.output_directory, obj_filename)
        mtl_path = obj_path[:-4] + ".mtl"
        name = os.path.basename(obj_path)[:-4]

        print(info(f"+ Writing {os.path.basename(obj_path)}"))

        triangles = stl_mesh.Mesh.from_file(stl_path).vectors.astype(np.float64)

        # Merging duplicated vertices
        vertices, faces = np.unique(
            triangles.reshape(-1, 3), axis=0, return_inverse=True
        )
        faces = faces.reshape(-1, 3)

        # Face normals, from the vertices order
        normals = np.cross(
            triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0]
        )
        norms = np.linalg.norm(normals, axis=1, keepdims=True)
        normals = np.divide(normals, norms, out=np.zeros_like(normals), where=norms > 0)
        normals, normal_indices = np.unique(
            normals.round(6), axis=0, return_inverse=True
        )

        with open(mtl_path, "w", encoding="utf-8") as stream:
            stream.write(f"newmtl {name}_material\n")
            stream.write("Kd %g %g %g\n" % self.config.round(color[:3]))
            stream.write("d %g\n" % self.config.round(color[3]))

        with open(obj_path, "w", encoding="utf-8") as stream:
            stream.write(f"mtllib {os.path.basename(mtl_path)}\n")
            stream.write(f"o {name}\n")
            stream.write("".join("v %.9g %.9g %.9g\n" % tuple(v) for v in vertices))
            stream.write("".join("vn %g %g %g\n" % tuple(n) for n in normals))
            stream.write(f"usemtl {name}_material\n")
            stream.write(
                "".join(
                    "f %d//%d %d//%d %d//%d\n"
                    % (a + 1, n + 1, b + 1, n + 1, c + 1, n + 1)
                    for (a, b, c), n in zip(faces, normal_indices.reshape(-1))
                )
            )
