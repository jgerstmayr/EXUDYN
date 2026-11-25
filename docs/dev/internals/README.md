# Internals

How parts of Exudyn work inside: written for whoever changes them, after the user manual has said what they do.

| document | contents |
|---|---|
| [symbolic.md](symbolic.md) | exudyn.symbolic inside: the recording, symbolic user functions, the flat program, the copies for the threads, Optimize, the export, exudyn.symbolics.kinematics |
| [symbolicSystem.md](symbolicSystem.md) | the symbolic system inside: the representation, what is assembled, the composed system, the Jacobians, the interface of the solvers, the solvers |
| [userFunctions.md](userFunctions.md) | the C++/Python boundary of the user functions: the stored function, the path of a call, the threads, the cost |
| [userItems.md](userItems.md) | what each kind of item gives the solver, how the user items are built, the rules for built-in items as recorded user items |
| [systemUtilities.md](systemUtilities.md) | exudyn.systemUtilities: SystemQuantity, the energy, the constraint drift, the system graph |
| [symmetricBasis.md](symmetricBasis.md) | the frame of two slope vectors, its rotation Jacobian and the variants measured |
| [systemJacobians.md](systemJacobians.md) | the system Jacobians: the local Jacobians of the items, the connector interface, the parallel assembly, the checks, the arrays of the connector interface (FlatArray) |
| [solvers.md](solvers.md) | the C++ solvers: the files, the classes, the step loop, the step size control, the output, the Python layer, the implicit Runge-Kutta solvers |
| [contactPrimitives.md](contactPrimitives.md) | the contacts between primitive shapes: GJK and EPA, the contact points of each pair, the force, the data node, the journal bearing |
| [robotics.md](robotics.md) | exudyn.robotics inside: the files, Robot and its two models, the control, the kinematic chain in C++ and Python, the inverse kinematics, the trajectories, the URDF import and the inertias, the models and their data |
| [robotPlanning.md](robotPlanning.md) | path planning and navigation of robots: the collision shapes and the check in C++, RRT-Connect, the trajectory along a path, the occupancy grid |
| [helicalJoint.md](helicalJoint.md) | ObjectJointHelicalZ: the coupling on the turn of the axial position, the rows, the locking, the tests; the point on a helix, not built |
| [linearAlgebra.md](linearAlgebra.md) | the linear algebra of src/Linalg: the vectors and matrices, SlimMatrix, the EXUmath kernels and the order of their sums, the transposed view instead of expression templates, the benchmark RunLinalgBenchmark with its results, the decisions |
| [sparseSolvers.md](sparseSolvers.md) | the sparse linear solvers: SparseLU with the substitution by rows, MKL PARDISO loaded at run time, the parallel substitution by nested dissection, the threads during a factorization, the decisions |
| [parallelRegions.md](parallelRegions.md) | the parallel regions of the solvers: the task manager, the cost of a region, the residual in one region, M q_tt per body, the placement and waiting of the threads, the serial threshold, the trace |
| [superElements.md](superElements.md) | the superelements: their matrices as sparse triplets, the mass matrix and analytic Jacobian of ObjectFFRF, the interface of the superelement markers with the precomputed modes, the rotation of MarkerSuperElementRigid (its modes, the tangent operator, the best fit) |
| [solidTetrahedra.md](solidTetrahedra.md) | the solid tetrahedra ObjectSolidFEM and ObjectSolidTetrahedron: the kernel, the rules, the materials and their history, the initial stress, the outputs at nodes and points, the surface pressure, the tasks, the measurements, the tests |
| [contactCurveCircles.md](contactCurveCircles.md) | ObjectContactCurveCircles and the roller chains: the polynomial segments, the contact regions as the state of the discontinuous iteration, the integral and the point model, the analytic Jacobian and the bounding circles, RollerChain, RollerChainSprocket after DIN 8196, the initialization of RollerChainDrive, the tests |
| [beamCurves.md](beamCurves.md) | curves.CurveBuilder and beams.GenerateBeamElementsAlongCurve: the state of the builder, its pieces and their continuity, the orientation, the nodes of each beam type, the stress-free reference, the limits, the decisions, the tests |
| [contactFriction.md](contactFriction.md) | rolling and drilling resistance and the bristle stiffness of the contact objects: which objects, the laws, the data coordinates, the decisions, the tests |
| [constraintForces.md](constraintForces.md) | the reaction forces of the constraints and joints: from the Lagrange multipliers, the marker, the frame, the sign, static and dynamic solvers |
| [raytracer.md](raytracer.md) | the raytracer: one image, the grid and its traversal, one ray, shadows (samples, adaptive probes, transmission, the shadow map), threads, the settings it reads, measurements, decisions |
| [scope.md](scope.md) | the scopes of the render window: the settings, one list of primitives for OpenGL and the raytracer, the static graphics, the locks |

```{toctree}
:hidden:
:maxdepth: 2

/docs/dev/internals/symbolic
/docs/dev/internals/symbolicSystem
/docs/dev/internals/userFunctions
/docs/dev/internals/userItems
/docs/dev/internals/systemUtilities
/docs/dev/internals/symmetricBasis
/docs/dev/internals/systemJacobians
/docs/dev/internals/scope
/docs/dev/internals/solvers
/docs/dev/internals/helicalJoint
/docs/dev/internals/contactPrimitives
/docs/dev/internals/robotics
/docs/dev/internals/robotPlanning
/docs/dev/internals/linearAlgebra
/docs/dev/internals/sparseSolvers
/docs/dev/internals/parallelRegions
/docs/dev/internals/superElements
/docs/dev/internals/solidTetrahedra
/docs/dev/internals/contactCurveCircles
/docs/dev/internals/beamCurves
/docs/dev/internals/contactFriction
/docs/dev/internals/constraintForces
/docs/dev/internals/raytracer
```
