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

+  Exudyn version = 1.14.589.dev1 (Parker)
+  **University of Innsbruck**, Department of Mechatronics, Innsbruck, Austria

.. |pic7| image:: docs/figures/ExudynLOGO1.9.jpg
   :width: 300

**Reproducible results**: Exudyn computes ``sin``, ``exp``, ... with its own portable functions, so a model gives the same results on every platform; ``exudyn.cMath`` gives them to Python, see `why own math in Exudyn <https://exudyn.readthedocs.io/en/latest/docs/generated/cInterface/Exudyn.html#why-own-math-in-exudyn>`_.

**New in Exudyn V1.15** - the full list, and what can break a script, is in the `revisions chapter <https://exudyn.readthedocs.io/en/latest/docs/manual/revisions.html#sec-revisions-after-1-14>`_:

+  **Item handles**: the index returned by ``mbs.Add...`` and ``mbs.Create...`` gives access to its item, ``oMass.mass = 2``, ``sensor.GetValues()``, materials as ``mSteel.youngsModulus``, and ``createInfo`` for the items a Create function added; see `item handles <https://exudyn.readthedocs.io/en/latest/docs/generated/cInterface/ItemIndices.html#sec-itemindex>`_
+  **Nonlinear reduced bodies**: geometric and parametric stiffening of ``ObjectFFRFreducedOrder``, bases enriched by modal derivatives, and the hyper-reduced elastic force ``ObjectReducedSolidForces`` for large deformations; see `stiffening <https://exudyn.readthedocs.io/en/latest/docs/manual/FEMmodes.html#sec-theory-cms-stiffening>`_ and `hyper-reduction <https://exudyn.readthedocs.io/en/latest/docs/manual/FEMmodes.html#sec-theory-cms-hyperreduction>`_
+  **Solids and meshes**: hexahedra, wedges and pyramids next to the tetrahedra in ``ObjectSolidElement`` and ``ObjectSolidFEM``, mixed meshes, the heat equation, surface pressure; ``exudyn.FEM`` imports Abaqus, gmsh, Ansys and Matrix Market, creates, checks, merges and ties meshes; see `the FEMmodel <https://exudyn.readthedocs.io/en/latest/docs/manual/FEM.html#sec-fem-femmodel>`_ and `solid elements <https://exudyn.readthedocs.io/en/latest/docs/manual/FEMsolids.html>`_
+  **Analysis of a model**: ``mbs.SolveKinematic`` for prescribed motion with joint and actuator loads; ``exudyn.analysis`` with linear state-space models, frequency responses, Campbell diagrams, steady motion and unbalance response of rotors, ride comfort by ISO 2631; see `kinematic solver <https://exudyn.readthedocs.io/en/latest/docs/manual/solver.html#sec-solver-kinematic>`_ and `analysis <https://exudyn.readthedocs.io/en/latest/docs/manual/solver.html#sec-solver-analysis>`_
+  **Forces by sensors**: the forces and torques on bodies from selected sources, and the reactions in the joints of a kinematic tree; see `force sensors <https://exudyn.readthedocs.io/en/latest/docs/manual/introduction.html#sec-overview-sensors-forces>`_
+  **Joint axes**: drives, limits, backlash with impact models and friction of a joint axis, by ``axisFeatures`` of ``CreateRevoluteJoint``, ``CreatePrismaticJoint`` and ``CreateGenericJoint``; see `the example <https://exudyn.readthedocs.io/en/latest/docs/generated/examples/jointAxisFeatures.html>`_
+  **The journal bearing** ``ObjectJournalBearing`` with mixed friction, temperature, its pressure and film drawn in 3D, and ``exudyn.machines`` for the closed forms; see `the item <https://exudyn.readthedocs.io/en/latest/docs/generated/items/ObjectJournalBearing.html>`_
+  **Line and area contacts with surfaces**: a rope over a sheave or a body resting on a surface, with ``ObjectContactCurveSurface`` and ``ObjectContactSurfaceSurface``; see `surfaces <https://exudyn.readthedocs.io/en/latest/docs/manual/theorySurfaces.html>`_
+  **ROS 2**: a robot publishes its joint states, poses, laser scans and camera images and takes trajectories and commands, or follows a real robot as a digital twin; see `ROS 2 <https://exudyn.readthedocs.io/en/latest/docs/manual/robotics.html#sec-robotics-ros>`_
+  **The renderer**: labels and logarithmic sliders in the window, logarithmic axes of the scopes, buttons and sliders in raytracing, render windows that are never shown; see `controls <https://exudyn.readthedocs.io/en/latest/docs/manual/GUI.html#sec-gui-controls>`_
+  **Demos** in `python/Examples/demos <python/Examples/demos>`_: larger models that combine the new features - a hydraulic tipper, marbles on a spiral, two robots drawing, a ball on a rubber mat, a flexible crane boom, a journal bearing with sliders and scopes

+  **Exudyn** is *free, open source* and with plenty of *documentation*, *examples*, and *test models*
+  **pre-built** for Python 3.11 - 3.15 under **Windows** , **Linux** and **MacOS** available ( older versions available for Python >= 3.6); to build wheels yourself, see `docs/dev/BUILD.md <https://github.com/jgerstmayr/EXUDYN/blob/master/docs/dev/BUILD.md>`_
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

.. |pic10| image:: docs/demo/screenshots/excavatorFromCAD.gif
   :width: 200px

| |pic8| |pic9| |pic10|
| |pic1| |pic2| |pic3|
| |pic4| |pic5| |pic6|

The first row (``python/Examples/demos``): an elasto-plastic ``ObjectSolidFEM`` bar hit by a ball, a carriage on flexible reduced rails, an excavator built from a STEP assembly with ``exudyn.geometry``, with reduced flexible parts and their stresses drawn.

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

