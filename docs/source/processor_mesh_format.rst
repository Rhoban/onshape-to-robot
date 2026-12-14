Mesh format (OBJ)
=================

Introduction
------------

Onshape parts are retrieved as STL files. This processor can write them as OBJ files instead, which some
simulators and tools require or prefer. Each OBJ file comes with a MTL material file carrying the part color,
so that the color is kept with the mesh itself (STL files have no colors).

When converting, duplicated vertices are merged and faces keep their (flat) normals. The URDF, SDF and MuJoCo
exporters then reference the ``.obj`` files. The STL files are left in place.

.. note::

    If the same STL file is used with different colors, one OBJ file is written per color (e.g. ``part.obj``
    and ``part__1.obj``). MuJoCo doesn't read MTL files: the color is still applied with the
    ``<material>`` written by the MuJoCo exporter.

``config.json`` entries
-----------------------

.. code-block:: javascript

    {
        // ...
        // General import options (see config.json documentation)
        // ...

        // Mesh format, "stl" or "obj" (default: "stl")
        "mesh_format": "obj"
    }

``mesh_format`` *(default: "stl")*
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

If set to ``"obj"``, the meshes are written as OBJ files (with MTL material files) instead of STL. This applies to
all meshes, after the other processors (merged parts, simplified meshes, convex decomposition) are done.

If you set a custom ``processors`` list, add ``ProcessorMeshFormat`` at its end (otherwise
``mesh_format`` is ignored, with a warning).
