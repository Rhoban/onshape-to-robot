.. _exporter-mujoco:

MuJoCo
======

Introduction
-------------

MuJoCo is a standard physics simulator, coming with an extensive description format.

* Frames will be added as ``site`` tags in the MuJoCo XML file.
* *Actuators* will be created for all actuated joints (see below).
* When :ref:`kinematic loops <kinematic-loops>` are present, they will be enforced using equality constraints.

  * If the loop is achieved using a ``fixed`` connector, a ``weld`` constraint will be added.
  * If a ``ball`` joint is used, a ``connect`` constraint will be added
  * If a ``revolute`` joint is used, two ``connect`` constraints will be used
  * These constraints, and the ones of the relations (gears...), are stiffer than the MuJoCo defaults, see :ref:`equalities <mujoco-equalities>`

* Additionally to the ``robot.xml`` file, a ``scene.xml`` file will be produced, adding floor and lighting useful for testing purpose.

``config.json`` entries (MuJoCo)
--------------------------------

Here is an example of complete ``config.json`` file, with details below:

.. code-block:: javascript

    {
        "url": "document-url",
        "output_format": "mujoco",
        // ...
        // General import options (see config.json documentation)
        // ...

        // Additional XML file to be included in the URDF (default: "")
        "additional_xml": "my_custom_file.xml",

        // Override joint properties (default: {})
        "joint_properties": {
            // Default properties for all joints
            "*": {
                "actuated": true,
                "forcerange": 10.0,
                "frictionloss": 0.5,
                "limits": [0.5, 1.2]
                // ...
            },
            // Set the properties for a specific joint
            "joint_name": {
                "forcerange": 20.0,
                "frictionloss": 0.1
                // ...
            }
        },

        // Override geometry properties (default: {})
        "geom_properties": {
            // Replace mesh collision with capsule geometry at body origin
            "foot": {
                "collision": {
                    "type": "capsule",
                    "size": "0.005",
                    "fromto": "0 0 -0.01 0 0 0.01",
                    "pos": null,
                    "quat": null,
                    "friction": "1.2 0.005 0.0001"
                }
            },
            // Multiple colliders - approximate complex shape with primitives
            "foot_2": {
                "collision": [
                    {
                        "type": "capsule",
                        "size": "0.005",
                        "fromto": "0 0 -0.01 0 0 0",
                        "pos": null,
                        "quat": null
                    },
                    {
                        "type": "sphere",
                        "size": "0.008",
                        "pos": "0 0 0.01",
                        "quat": null
                    }
                ]
            },
            // Wildcard patterns are supported
            "leg_*": {
                "collision": {
                    "solimp": "0.9 0.95 0.001",
                    "solref": "0.02 1"
                },
                "visual": {
                    "rgba": "1 0 0 1"
                }
            }
        },

        // Override equality attributes
        "equalities": {
            "closing_branch*": {
                "solref": "0.002 1",
                "solimp": "0.99 0.999 0.0005 0.5 2"
            }
        }
    }

``joint_properties`` *(default: {})*
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Allow to specify the properties of the joints produced in the URDF output. The key should be joint names. The special ``default`` key will set default values for each joints.

Possible values are:

* ``actuated``: *(default: true)* whether an actuator should be associated to this joint,
* ``class``: a ``class="..."`` to be added to the joint (and actuator) 
* ``type`` *(default: position)* defines the actuator that will be produced
* ``range`` *(default: true)*: if ``true``, the joint limits are reflected on the joint ``range`` attribute
* ``limits``: Override the joint limits, should be a list of two values (min, max)

* The following are reflected as ``<joint ...>`` attributes:

    * ``frictionloss``
    * ``damping``
    * ``armature``
    * ``stiffness``
    * ``solreffriction`` and ``solimpfriction``: how rigidly MuJoCo enforces the dry friction (``frictionloss``) of the joint, e.g. ``"0.004 1"`` and ``"0.99 0.999 0.001"`` so that a joint holding a static load with its friction doesn't creep (values with several numbers can also be given as a list)

* The following are reflected as actuator (``<position ...>`` or other) attributes:

    * ``kp``, ``kv`` and ``dampratio`` gains
    * ``forcerange``

``geom_properties`` *(default: {})*
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Allow to specify the properties of the geometries (collision and visual) produced in the MuJoCo output. The key should be part names with support for wildcard pattern matching.

Properties can be specified separately for ``visual`` and ``collision`` geometries, or applied to both if not nested.

Wildcard patterns (``*``, ``?``, ``[seq]``) are supported for matching part names. When multiple patterns match, properties are merged in order with later matches overriding earlier ones.

The properties are written as attributes of the ``<geom ...>`` tag, and **override the attributes produced by onshape-to-robot**, including ``type``, ``pos`` and ``quat``. Setting a property to ``null`` removes the attribute. Common MuJoCo geom attributes include:

* ``type``: geometry type, to replace a mesh with a primitive (``"capsule"``, ``"box"``, ``"sphere"``, ``"cylinder"``...). The ``mesh`` attribute is then removed, and a mesh that is no longer used is not added to the assets
* ``size``: size of the primitive (e.g. ``"0.005"`` for the radius of a capsule defined with ``fromto``)
* ``pos`` and ``quat``: by default, the pose of the part in the body
* ``name``: Override the geometry name
* ``friction``: Friction coefficients (e.g., ``"1.2 0.005 0.0001"``)
* ``solimp``: Solver impedance parameters (e.g., ``"0.9 0.95 0.001"``)
* ``solref``: Solver reference parameters (e.g., ``"0.02 1"``)
* ``contype``: Contact type bitmask (e.g., ``"1"``)
* ``conaffinity``: Contact affinity bitmask (e.g., ``"1"``)
* ``rgba``: Color and transparency (e.g., ``"1 0 0 1"``)

.. note::

    The ``pos`` and ``quat`` attributes of a part are kept unless they are overridden: a primitive is then placed in the frame of the part. To place it in the frame of the body, set ``pos`` and ``quat`` (or remove them with ``null`` and use ``fromto``), as in the ``foot`` example above.

**Several geometries:** the properties can also be a list, with a ``<geom>`` for each entry, e.g. to approximate a part with several primitives (``foot_2`` example above). The properties of the other matching patterns (dicts) are merged into each entry, whether they come before or after the list, so that ``"*": {"collision": {"friction": "0.8"}}`` also applies to them. A list from a later pattern replaces a previous list.

.. note::

    Lists are only supported by the MuJoCo export: the URDF and SDF exports fail with an explicit message.

.. _mujoco-equalities:

``equalities`` *(default: {})*
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

This entry allows to override the attributes of the equality constraints of the MuJoCo XML file: the closing constraints of the :ref:`kinematic loops <kinematic-loops>`, and the relations (gears...). The key is matched against the names of both sites of a closing constraint (e.g. ``closing_branch*``), or both joints of a relation, and might contain wildcards ``*``. The value is a dictionary of attributes, overriding the default ones (``null`` removes an attribute).

This is used to adjust the ``solref`` and ``solimp`` attributes, which define how stiff the constraints are.

**Default values:** MuJoCo constraints are always slightly soft. With the MuJoCo default values (``solref="0.02 1"``, ``solimp="0.9 0.95 0.001"``), closed loops drift by about 1 cm under gravity (e.g. the parallel mechanisms of the tests, after a few seconds of simulation), while the real parts can't move apart. onshape-to-robot writes stiffer values by default:

.. code-block:: xml

    solref="0.004 1" solimp="0.99 0.999 0.001"

The maximum drift of the closed loops measured on the test robots (scene with a floor, 2 seconds of simulation):

=====================================================================  ==========  ===========
Values                                                                 orbita      spm
=====================================================================  ==========  ===========
MuJoCo defaults (``solref="0.02 1"``)                                  8.4 mm      10 mm
``solref="0.004 1"``                                                   0.59 mm     0.49 mm
``solref="0.004 1" solimp="0.99 0.999 0.001"`` (default)               0.075 mm    0.047 mm
``solref="0.002 1"`` and a time step of 1 ms                           0.021 mm    0.012 mm
=====================================================================  ==========  ===========

.. note::

    The first value of ``solref`` is a time constant, which MuJoCo raises to twice the simulation time step if it is lower (0.004 s with the default time step of 2 ms). To make the constraints even stiffer, reduce the time step (``<option timestep="0.001"/>``, e.g. with :ref:`additional_xml <mujoco-additional-xml>`) and the time constant together.

    The export warns when a time constant is below twice the default time step, or when it is above 0.01 s (closed loops can then drift by several millimeters).

.. versionchanged:: 1.10.0

    The constraints were written with the MuJoCo default values (soft) before.

.. _mujoco-additional-xml:

``additional_xml`` *(default: "")*
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

If you want to include additional XML in the URDF, you can specify the path to the file here. This file will be included in the produced XML.

.. note::

    Alternatively, ``additional_xml`` can be a list of files
