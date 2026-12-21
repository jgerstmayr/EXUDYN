# Internals

How parts of Exudyn work inside: written for whoever changes them, after the user manual has said what they do.

| document | contents |
|---|---|
| [symbolic.md](symbolic.md) | exudyn.symbolic inside: the recording, symbolic user functions, the flat program, the copies for the threads, Optimize, the export, exudyn.symbolics.kinematics |
| [symbolicSystem.md](symbolicSystem.md) | the symbolic system inside: the representation, what is assembled, the composed system, the Jacobians, the interface of the solvers, the solvers, the export (ExportSystem, CompileExport, CompiledSystem) and what is open of it |
| [userFunctions.md](userFunctions.md) | the C++/Python boundary of the user functions: the stored function, the path of a call, the threads, the cost |
| [userItems.md](userItems.md) | what each kind of item gives the solver, how the user items are built, the rules for built-in items as recorded user items |
| [systemUtilities.md](systemUtilities.md) | exudyn.systemUtilities: SystemQuantity, the energy, the constraint drift, the system graph |
| [symmetricBasis.md](symmetricBasis.md) | the frame of two slope vectors, its rotation Jacobian and the variants measured |
| [systemJacobians.md](systemJacobians.md) | the system Jacobians: the local Jacobians of the items, the connector interface, the parallel assembly, the checks, the arrays of the connector interface (FlatArray) |
| [solvers.md](solvers.md) | the C++ solvers: the files, the classes, the step loop, the step size control, the output, the solution in memory (SolutionStorage), the Python layer, the implicit Runge-Kutta solvers, the Python solvers on the symbolic system, the kinematic solver (velocities, accelerations, transmission ratios, actuator loads, marker accelerations) |
| [contactPrimitives.md](contactPrimitives.md) | the contacts between primitive shapes: GJK and EPA, the contact points of each pair, the force, the data node, the journal bearing (with the advanced bearing, not planned) |
| [robotics.md](robotics.md) | exudyn.robotics inside: the files, Robot and its two models, the control, the kinematic chain in C++ and Python, the inverse kinematics, the trajectories, the URDF import and the inertias, the models and their data |
| [ros2.md](ros2.md) | the ROS 2 interface exudyn.robotics.rosInterface: the decisions, the node and the commanded robots, the three levels of tests (the emulation of rclpy, the message definitions of rosbags, ROS 2 by RoboStack with the manual test of the examples) |
| [robotPlanning.md](robotPlanning.md) | path planning and navigation of robots: the collision shapes and the check in C++, RRT-Connect, the trajectory along a path, the occupancy grid |
| [helicalJoint.md](helicalJoint.md) | ObjectJointHelicalZ: the coupling on the turn of the axial position, the rows, the locking, the tests; the point on a helix, not built |
| [linearAlgebra.md](linearAlgebra.md) | the linear algebra of src/Linalg: the vectors and matrices, SlimMatrix, the EXUmath kernels and the order of their sums, the transposed view instead of expression templates, the benchmark RunLinalgBenchmark with its results, the decisions |
| [sparseSolvers.md](sparseSolvers.md) | the sparse linear solvers: SparseLU with the substitution by rows, MKL PARDISO loaded at run time, the parallel substitution by nested dissection, the threads during a factorization, the decisions |
| [parallelRegions.md](parallelRegions.md) | the parallel regions of the solvers: the task manager, the cost of a region, the residual in one region, M q_tt per body, the placement and waiting of the threads, the serial threshold, the trace |
| [superElements.md](superElements.md) | the superelements: their matrices as sparse triplets, the mass matrix and analytic Jacobian of ObjectFFRF, the interface of the superelement markers with the precomputed modes, the rotation of MarkerSuperElementRigid (its modes, the tangent operator, the best fit) |
| [solidElements.md](solidElements.md) | the solid elements ObjectSolidFEM, ObjectSolidTetrahedron and ObjectSolidElement: the kernel, the rules, the materials and their history, the initial stress, the outputs at nodes and points, the faces and their pressure forces, the tasks, the element types and meshes of several types, the measurements, the tests |
| [contactCurveCircles.md](contactCurveCircles.md) | ObjectContactCurveCircles and the roller chains: the polynomial segments, the contact regions as the state of the discontinuous iteration, the integral and the point model, the analytic Jacobian and the bounding circles, RollerChain, RollerChainSprocket after DIN 8196, the initialization of RollerChainDrive, the tests |
| [beamCurves.md](beamCurves.md) | curves.CurveBuilder and beams.GenerateBeamElementsAlongCurve: the state of the builder, its pieces and their continuity, the orientation, the nodes of each beam type, the stress-free reference, the limits, the decisions, the tests |
| [contactFriction.md](contactFriction.md) | rolling and drilling resistance and the bristle stiffness of the contact objects: which objects, the laws, the data coordinates, the decisions, the tests |
| [constraintForces.md](constraintForces.md) | the reaction forces of the constraints and joints: from the Lagrange multipliers, the marker, the frame, the sign, static and dynamic solvers |
| [renderer.md](renderer.md) | the renderer inside: the graphics data with its meshes, instances and unit meshes, the double buffer, the service with the platform and the views, the input, the overlays, the OpenGL and raytracer backends, the rules of the threads, the tests, the measurements, the decisions |
| [raytracer.md](raytracer.md) | the raytracer: one image, the grid and its traversal, one ray, shadows (samples, adaptive probes, transmission, the shadow map), threads, the settings it reads, measurements, decisions |
| [curves.md](curves.md) | the curve markers inside: EGeometry::Curve and its segments, the marker interface with the coordinates of a segment, MarkerRigidCurve, MarkerBeamCurve, MarkerSuperElementCurve, the segment as a state of the user, ObjectJointCurve, the closest points, the tube contacts, the decisions, the tests |
| [surfaces.md](surfaces.md) | the surface markers inside: EGeometry::Surface and its patches, the closest point, MarkerRigidSurface, MarkerShellSurface, MarkerSuperElementSurface and the deformable patches, ObjectContactSphereSurface with the patch switching, the pressure on a surface marker (LoadSurfacePressure, MarkerNodesSurface), the decisions, the tests, the options not planned |
| [interfaceElements.md](interfaceElements.md) | the interface elements inside: GetInterface and the polynomial fields, the FlexibleIE and PolynomialIE modes, MarkerSuperElementInterface, ObjectJointInterface, ObjectConnectorInterfaceSpringDamper as a layer, InterfaceQuadrature, the decisions, the tests |
| [materials.md](materials.md) | the material items inside: CMaterial and MainMaterial, the dictionary interface, the generated classes and pages, active groups and the change counter, the beam and plate sections, the section helpers and standard materials of exudyn.materials, the decisions |
| [analysisPackage.md](analysisPackage.md) | the package exudyn.analysis inside: the scope against solver.py, processing and signalProcessing, the files and the lazy scipy imports, the conventions of the inputs, outputs, results and units, what it reuses, how the modules work, the decisions |
| [netgenOCC.md](netgenOCC.md) | netgen.occ, the first backend of exudyn.geometry, by feature: the conventions and pitfalls, the shapes and the WorkPlane, extrusion to lofts, booleans, fillets, selections and names, the surface types, mass properties, STEP and assemblies, tessellation, meshing, the failures, the index of the API |
| [femPackage.md](femPackage.md) | the package exudyn.FEM inside: the modules, FEMmodel of mixins, the dependency rules, the matrices from ObjectSolidFEM, the TET10 interface weights, the material arguments, the two ways to add a reduced body, the decisions |
| [reducedStiffening.md](reducedStiffening.md) | the stiffening of reduced bodies by a centrifugal prestress: the files, what the FFRF has and what is added, the geometric stiffening matrices, the parametric stiffening fitted over the speed, the force and Jacobian of ObjectFFRFreducedOrder, the reduced Campbell diagram, the decisions, the tests |
| [reducedNonlinear.md](reducedNonlinear.md) | the geometrically nonlinear reduced body: the files, what stays exact, the enriched basis (modal derivatives, nonlinear snapshots, EnrichBasis), the hyper-reduced force (ECSW training, the NNLS, the SVK tensors), ObjectReducedSolidForces and the interface markers, the measurements, the decisions, the tests |
| [ancfBeam.md](ancfBeam.md) | ObjectANCFBeam inside: the kernel for 2 or 3 nodes, the deformations of the slopes, the Jacobian by nested AD, the integration rules, the stress-free reference, the tests |
| [diagnostics.md](diagnostics.md) | exudyn.diagnostics inside: the categories, counts and records, events from threads, PyWarning and diagnostics.Warn as one path, the deprecations, the suppression, the baseline of the test runners |
| [scope.md](scope.md) | the scopes of the render window: the settings, one list of primitives for OpenGL and the raytracer, the static graphics, the locks |
| [itemHandles.md](itemHandles.md) | the item handles and parameter IDs inside: the ID tables and switches, the index classes with their system and token, the attributes of a handle, the material handles and their groups, createInfo of the Create functions, the decisions, the open points |
| [jointAxisFeatures.md](jointAxisFeatures.md) | the joint axes inside: ObjectConnectorCoordinateSpringDamperExt with its data coordinates, stops, backlash and impact models, the relative coordinate markers, JointAxisFeatures and AddJointAxisFeatures, the robots, the sensor output RotationVector over many turns, the decisions, the tests |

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
/docs/dev/internals/ros2
/docs/dev/internals/linearAlgebra
/docs/dev/internals/sparseSolvers
/docs/dev/internals/parallelRegions
/docs/dev/internals/superElements
/docs/dev/internals/solidElements
/docs/dev/internals/contactCurveCircles
/docs/dev/internals/beamCurves
/docs/dev/internals/contactFriction
/docs/dev/internals/constraintForces
/docs/dev/internals/renderer
/docs/dev/internals/raytracer
/docs/dev/internals/curves
/docs/dev/internals/surfaces
/docs/dev/internals/interfaceElements
/docs/dev/internals/materials
/docs/dev/internals/analysisPackage
/docs/dev/internals/femPackage
/docs/dev/internals/netgenOCC
/docs/dev/internals/reducedStiffening
/docs/dev/internals/reducedNonlinear
/docs/dev/internals/ancfBeam
/docs/dev/internals/diagnostics
/docs/dev/internals/itemHandles
/docs/dev/internals/jointAxisFeatures
```
