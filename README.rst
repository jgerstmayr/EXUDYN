|RTD documentation| |PyPI version exudyn| |PyPI pyversions| |PyPI download month| |Github release date| 
|Github issues| |Github stars| |Github commits| |Github last commit| |CI build|

.. |PyPI version exudyn| image:: https://badge.fury.io/py/exudyn.svg
   :target: https://pypi.python.org/pypi/exudyn/

.. |PyPI pyversions| image:: https://img.shields.io/pypi/pyversions/exudyn.svg
   :target: https://pypi.python.org/pypi/exudyn/

.. |PyPI download month| image:: https://img.shields.io/pypi/dm/exudyn.svg
   :target: https://pypi.python.org/pypi/exudyn/

.. |RTD documentation| image:: https://readthedocs.org/projects/exudyn/badge/?version=latest
   :target: https://exudyn.readthedocs.io/en/latest/?badge=latest

.. |Github issues| image:: https://img.shields.io/github/issues-raw/jgerstmayr/exudyn
   :target: https://jgerstmayr.github.io/EXUDYN/

.. |Github stars| image:: https://img.shields.io/github/stars/jgerstmayr/exudyn?style=plastic
   :target: https://jgerstmayr.github.io/EXUDYN/

.. |Github release date| image:: https://img.shields.io/github/release-date/jgerstmayr/exudyn?label=release
   :target: https://jgerstmayr.github.io/EXUDYN/

.. |Github commits| image:: https://img.shields.io/github/commits-since/jgerstmayr/exudyn/v1.0.6
   :target: https://jgerstmayr.github.io/EXUDYN/

.. |Github last commit| image:: https://img.shields.io/github/last-commit/jgerstmayr/exudyn
   :target: https://jgerstmayr.github.io/EXUDYN/

.. |CI build| image:: https://github.com/jgerstmayr/EXUDYN/actions/workflows/wheels.yml/badge.svg



******
Exudyn
******


**A flexible multibody dynamics systems simulation code with Python and C++**

**Developers**, after cloning: start with `docs/dev/GETTING_STARTED.md <docs/dev/GETTING_STARTED.md>`_ - from a clone to a build and a passing test run.

**Since version 1.11.0, Exudyn is heavily developed with Anthropic's Claude Code**: code,
workflows, documentation, tests and examples. **Users and developers working with an AI coding
assistant** start it in the root of the repository: ``CLAUDE.md`` there leads a user to the manual,
the reference pages and the examples, and a developer to the plan and the rules.


.. the line below is written by tools/issueTracker/issueTracker.py; everything else in this
.. file is hand-written (decision D11)

+  Exudyn version = 1.13.972.dev1 (Newborn)
+  **University of Innsbruck**, Department of Mechatronics, Innsbruck, Austria

.. |pic7| image:: docs/figures/ExudynLOGO1.9.jpg
   :width: 300

**Reproducible results**: Exudyn computes ``sin``, ``exp``, ... with its own portable functions, so a model gives the same results on every platform; ``exudyn.cMath`` gives them to Python, see `why own math in Exudyn <https://exudyn.readthedocs.io/en/latest/docs/generated/cInterface/Exudyn.html#why-own-math-in-exudyn>`_.

**New in Exudyn V1.14** - the full list, and what can break a script, is in the `revisions chapter <https://exudyn.readthedocs.io/en/latest/docs/manual/revisions.html#sec-revisions-1-14>`_:

+  **Nonlinear solids and materials as items**: ``ObjectSolidTetrahedron`` and ``ObjectSolidFEM`` (Tet4, Tet10) on material items - St. Venant-Kirchhoff, Neo-Hooke, Mooney-Rivlin, user laws -, with plasticity, viscoelasticity, thermal expansion, initial stress and surface pressure; see `solid elements <https://exudyn.readthedocs.io/en/latest/docs/manual/theorySolids.html>`_
+  **The package exudyn.FEM**: mass and stiffness matrices without NGsolve, and the interface elements FlexibleIE and PolynomialIE, which join reduced bodies - and a reduced body to a nonlinear one - by a joint or an elastic layer; see `component mode synthesis <https://exudyn.readthedocs.io/en/latest/docs/manual/theoryModal.html>`_
+  **Curves and surfaces**: curve markers on rigid bodies, beams and superelements with ``ObjectJointCurve`` (sliders, roller coasters, bodies on flexible rails), surface markers on rigid bodies, plates and meshes, and the contacts of spheres, circles and tubes with them; see `curves <https://exudyn.readthedocs.io/en/latest/docs/manual/theoryCurves.html>`_ and `surfaces <https://exudyn.readthedocs.io/en/latest/docs/manual/theorySurfaces.html>`_
+  **3D beams**: ``ObjectANCFBeam`` with 3 nodes and a precurved reference, beams along curves, sections from a material, tubes in contact
+  **Contact between primitive shapes** - spheres, cylinders, cones, capsules, convex polytopes, triangles - with rolling and drilling resistance, bristle friction, plastic contact with adhesion, and a lubricated journal bearing; see `contact <https://exudyn.readthedocs.io/en/latest/docs/manual/theoryContact.html>`_
+  **Robotics, revised**: kinematics, inverse kinematics and inverse dynamics in C++, Cartesian paths, the URDF import with collision shapes, path planning and navigation, more robot models; see `robotics <https://exudyn.readthedocs.io/en/latest/docs/manual/robotics.html>`_
+  **Solvers**: the implicit Runge-Kutta solvers ``TrapezoidalGGL``, ``LobattoIIIA4``, ``LobattoIIIC4GGL``, ``Radau3``, ``Radau5`` with automatic step size, MKL PARDISO, the solution kept in memory, and ``exudyn.diagnostics`` for what happened in a run; see `solvers <https://exudyn.readthedocs.io/en/latest/docs/manual/solver.html>`_
+  **User items and the symbolic system**: user bodies, nodes, connectors, joints and markers, and ``exudyn.symbolics`` with ``SymbolicSystem``, its solvers and the export of the equations to C++; see `the symbolic system <https://exudyn.readthedocs.io/en/latest/docs/manual/symbolicSystem.html>`_
+  **The renderer**: an icon bar, scopes, buttons and sliders, textures, a ruler, and a faster raytracer with soft shadows

+  **Exudyn** is *free, open source* and with plenty of *documentation*, *examples*, and *test models*
+  **pre-built** for Python 3.10 - 3.15 under **Windows** , **Linux** and **MacOS** available ( older versions available for Python >= 3.6); to build wheels yourself, see `docs/dev/BUILD.md <https://github.com/jgerstmayr/EXUDYN/blob/master/docs/dev/BUILD.md>`_
+  Exudyn can be linked to any other Python package, but we explicitly mention: `NGsolve <https://github.com/NGSolve/ngsolve>`_, `OpenAI <https://github.com/openai>`_, `OpenAI gym <https://github.com/openai/gym>`_, `Robotics Toolbox (Peter Corke) <https://github.com/petercorke/robotics-toolbox-python>`_, `Pybind11 <https://github.com/pybind/pybind11>`_

.. |pic1| image:: docs/demo/screenshots/pistonEngine.gif
   :width: 200px

.. |pic2| image:: docs/demo/screenshots/hydraulic2arm.gif
   :width: 200px

.. |pic3| image:: docs/demo/screenshots/particles2M.gif
   :width: 120px

.. |pic4| image:: docs/demo/screenshots/shaftGear.png
   :width: 130px

.. |pic5| image:: docs/demo/screenshots/rotor_runup_plot3.png
   :width: 150px

.. |pic6| image:: docs/figures/DrawSystemGraphExample.png
   :width: 200px

.. |pic8| image:: docs/demo/screenshots/flexBodyDemoPlasticCantilever.gif
   :width: 200px

.. |pic9| image:: docs/demo/screenshots/flexBodyDemoSlidingRails.gif
   :width: 200px

.. |pic10| image:: docs/demo/screenshots/flexBodyDemoTiedBodies.gif
   :width: 200px

| |pic8| |pic9| |pic10|
| |pic1| |pic2| |pic3|
| |pic4| |pic5| |pic6|

The first row is new in 1.14 (``python/Examples/flexBodyDemo*.py``): an elasto-plastic ``ObjectSolidFEM`` bar hit by a ball, a carriage on flexible reduced rails, a pendulum of reduced pieces tied by interface elements with a rubber end.

How to cite:

+ Johannes Gerstmayr. Exudyn -- A C++ based Python package for flexible multibody systems. Multibody System Dynamics, Vol. 60, pp. 533-561, 2024. `https://doi.org/10.1007/s11044-023-09937-1 <https://doi.org/10.1007/s11044-023-09937-1>`_

The full documentation is the HTML documentation on `Read the Docs <https://exudyn.readthedocs.io/>`_ : the user manual, the reference manual of all items, the Exudyn Python modules and the Python-C++ interface.

For license, see LICENSE.txt in the root github folder on github!

If you like using Exudyn, please add a *star* on GitHub!

In addition to the tutorials in the documentation, many ( **250+** ) examples can be downloaded on github under python/Examples and python/TestModels . They are also on ReadTheDocs.

Note that **ChatGPT** and other large language models know Exudyn quite well. They are able to build parts of your code or even full models, see `https://doi.org/10.1007/s11044-023-09962-0 <https://doi.org/10.1007/s11044-023-09962-0>`_

Tutorial videos can be found in the `YouTube channel of Exudyn <https://www.youtube.com/channel/UCsQD2bIPBXB_4J23WtqKkVw/playlists>`_ !

**NOTE**: **NumPy** switched to version 2.x which causes problems with packages that are not adapted to NumPy 2.x. 
The current version of Exudyn is already compatible with NumPy 2.x AND 1.x, however, some external packages (SciPy, robotics tools, etc.) may cause problems, therefore you could still use Numpy 1.26 (not available for Python >= 3.13).

**NOTE**: We finally like to emphasize that this is an open source library; we receive no specific money and most developements are done during free (=night) time; some models are simplifications that work for our needs, but may not be appropriate in your case; some models are under development (usually stated in the documentation) or may have bugs, therefore do not fully rely on all elements of the library!

Enjoy the Python library for multibody dynamics modeling, simulation, creating large scale systems, parameterized systems, component mode synthesis, optimization, ...






Changes can be tracked in the Issue tracker, see Github pages and Read the Docs.

\ **FOR FURTHER INFORMATION see** `Exudyn Github pages <https://jgerstmayr.github.io/EXUDYN>`_\  and `Read the Docs <https://exudyn.readthedocs.io/>`_ !!!

