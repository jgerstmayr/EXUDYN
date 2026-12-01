# User items: what each kind gives the solver, and how the user items are built

What an item of each kind gives the solver in C++, what a new item needs, and how the user items - ObjectUserBody,
NodeUser, MarkerBodyUser, ObjectConnectorUser, ObjectJointUser, SensorUserFunction with item numbers - are built on it. How
a user writes them is {ref}`sec-useritems`; the calls of their user functions are {doc}`userFunctions`.

## 1. What an item of each kind gives the solver

The functions of representative items, from their definitions (generated declarations plus hand-written code):

| kind | example | functions | what they are |
|---|---|---|---|
| node, position | NodePoint | 13 | coordinates (reference, initial), `GetPosition`, `GetVelocity`, `GetAcceleration`, `GetPositionJacobian`, output variables |
| node, rigid | NodeRigidBodyEP | 38 | + `GetRotationMatrix`, `GetAngularVelocity(Local)`, `GetRotationJacobian`, `GetG`, `GetGlocal`, `GetG_t`, `GetGlocal_t`, `GetGTv_q`, `GetGlocalTv_q` (derivatives for the Jacobians), the algebraic equation of the Euler parameters |
| body, point | ObjectMassPoint | 22 | `ComputeMassMatrix`, `ComputeODE2LHS`, the access functions for markers (`GetAccessFunctionTypes`, `GetPositionJacobian`, `GetMassWeightedPositionJacobian`), `GetPosition/Velocity/Displacement` at a local position, output variables |
| body, rigid | ObjectRigidBody | 36 | + rotation, angular velocity, `GetRotationJacobian`, `GetKinematicsRigid`, `AddForceTorque` (#2745) |
| marker, position | MarkerBodyPosition | 14 | `ComputeMarkerData` (value, velocity, Jacobian), `ComputeMarkerDataJacobianDerivative`, `AddGeneralizedForce` |
| marker, rigid | MarkerNodeRigid | 16 | + rotation matrix, angular velocity, `GetKinematicsRigid`, `AddGeneralizedForceTorque` |
| connector | ConnectorSpringDamper | 20 | `GetRequestedMarkerType`, `ComputeODE2LHSConnector` (from marker data), `ComputeJacobianODE2Connector`, output variables |
| constraint | JointSpherical | 21 | `GetAlgebraicEquationsSize`, `ComputeAlgebraicEquations`, `ComputeJacobianAE`, reaction forces |
| load | LoadForceVector | 10 | `GetRequestedMarkerType`, `GetLoadVector`, the body-fixed flag |
| sensor | SensorUserFunction | 12 | `GetSensorValues`, file and storage flags |

The kinds are linked by type flags: a node is `Position`, `Orientation`, `RigidBody`, ...; a marker `Position`,
`Orientation`, `Coordinate(s)`, `BodyMass`, ...; a connector or load requests marker types; a body offers access
functions (`TranslationalVelocity_qt`, `AngularVelocity_qt`, `DisplacementMassIntegral_q`), from which the markers on
it are allowed (`CSystem.cpp`, the checks of the marker types).

**What a new body needs**, in C++ or as a user item, besides its equations of motion: no new node if its coordinates
fit an existing one; no new marker if it gives the **body access functions** - position, velocity and position
Jacobian at a local position, and for rigid markers rotation, angular velocity and rotation Jacobian -, as then
MarkerBodyPosition, MarkerBodyRigid and MarkerBodyMass work, and through them every connector, joint and load; no new
load or sensor, as they act through markers and read output variables. The body access functions are the interface: a
user body with them is complete.

## 2. The user items

| item | what it is | its user functions | test models |
|---|---|---|---|
| ObjectUserBody (#2972, #2986) | a body - a finite element or a rigid body - on existing nodes | mass matrix (or `constantMassMatrix`; not needed for a static problem, #3104), force, position, position Jacobian, optionally rotation matrix and rotation Jacobian, mass integral (#3063), output variables (#3057) | userRigidBodyTest.py, userANCFCable2DTest.py, userANCFBeam3DTest.py, userTetrahedronTest.py, userMassIntegralTest.py |
| NodeUser (#2974) | a node of any number of ODE2 coordinates | position, optionally rotation matrix, and their Jacobians (required where a connector is on the node, #3107) | userNodeTest.py |
| MarkerNodeUser (#3236) | a coordinate of several nodes, for CoordinateConstraint, CoordinateSpringDamper and LoadCoordinate | the coordinate and its Jacobian; no Jacobian derivative; a node marker with `GetNumberOfNodes()` > 1 | userNodeMarkerTest.py |
| MarkerBodyUser (#3065, #3103) | a point of several bodies or nodes, for the built-in connectors, joints, loads and sensors | position, with `providedMarkerType` Position \| Orientation the rotation matrix, their Jacobians; no Jacobian derivative | userMarkerTest.py |
| ObjectConnectorUser (#2975, #3102, #3119) | a connector of two markers by their states, or of any markers with access to them | `forceUserFunction(mbs, t, itemNumber, HT0, twist0, HT1, twist1, dataCoordinates, parameters)` (#3183) returning the forces (and torques), recordable; `markerAccessUserFunction(mbs, t, itemNumber, markers, dataCoordinates, parameters)`, one `exudyn.ConnectorMarker` per marker, valid during the call; the data of a NodeGenericData and a `postNewtonStepUserFunction`; a Python `graphicsDataUserFunction`; its Jacobian numerical | userConnectorTest.py, userConnectorContactTest.py |
| ObjectJointUser (#2976, #3101) | a joint on two rigid markers | `constraintUserFunction(mbs, t, itemNumber, HT0, HT1, parameters)` of 1 to 6 equations of the marker frames and its `jacobianUserFunction`, both required | userJointTest.py |
| SensorUserFunction with `itemNumbers` (#2977) | a sensor of any items | reads the items through `mbs` | sensorUserFunctionItemsTest.py |

No user load (the loads have user functions for their value and act through markers) and no user constraint beyond
ObjectJointUser and ObjectConnectorCoordinateVector. A user item is an item with user function parameters, not a Python
class derived from a C++ class: items stay validated dicts, the functions can be symbolic, pickling and `GetObject`
work as for every item.

**User types** (#2989): OutputVariableType, Node::Type and Marker::Type have `UserType0` to `UserType3` (bits 36-39,
19-22 and 23-26). `exu.special.userTypes.SetName(exu.OutputVariableType.UserType0, 'BendingStrain')` keeps the name in
`src/Main/UserTypes.h` (without pybind11), which the generated string functions write - the header of a sensor file,
the labels of PlotSensor, the messages - and sets it as an alias attribute of the enum class. ObjectUserBody provides
the four user output variables when `outputVariableUserFunction` is given, a conditional output variable of its
definition (`ItemOutputVariable(..., condition=...)`).

## 3. The common pattern

- **Names**: a user function is a parameter `<what>UserFunction`; its def in the definition file carries the
  annotations, from which the `std::function`, the Python Protocol and the argument table of the page are generated.
  Functions with the same signature and meaning share one def.
- **Arguments**: `mbs, t, itemNumber`, then what the function is about (`localPosition`, `outputVariableType`), then
  `qRef, qTotal, q_t` - the reference coordinates, the total coordinates of the configuration asked for (reference plus
  displacement, #3062) and the velocities -, `q_tt` where accelerations are needed, and last `parameters`, the parameter
  vector of the item (#3056). All as read-only numpy arrays; in the reference configuration `qTotal` is `qRef` and the
  velocities are zero; in the visualization, those of the visualization configuration.
- **Results**: a vector or matrix as list or numpy array; a matrix of fixed meaning is checked for its size, a wrong
  size raises a ValueError with the name of the function (`CheckResultSize`).
- **C++** computes what it can from the user functions: velocities from the Jacobians, displacements from the
  reference configuration, the derivative of the projected forces by central differences, the Jacobian of the
  equations numerically. A function that is needed and not given is reported with PyError.
- **Threads**: an item whose user functions are all symbolic is computed in the threads of the parallel loops, one
  with a Python function in the main thread, and so is what reads it (#2978, {ref}`sec-dev-userfunctions-threads`).
  The buffers of the access functions are `static thread_local`. The render thread does not call Python: the item, its
  markers and what depends on them are drawn in the main thread with the graphics user functions
  (`AccessFunctionsCallUserFunctions`, #3003).
- **Output variables** the item provides only with a user function are conditional in the definition.

## 4. Parameters (#3056)

ObjectUserBody and NodeUser have a vector `parameters` of any length, the last argument of all their user functions,
as the stiffness and damping follow the kinematics in the existing user functions. What its entries mean, the user
functions define. `exudyn.advancedUtilities.ParameterLayout([('mass', 1), ('inertia', 6)])` maps it to names:
`ToVector(dict)` checks names and sizes, `ToDict(vector)` works with numpy arrays and symbolic vectors alike. The
layout is not an item parameter: it belongs to the kind of user element, not to the instance, and C++ never calls it.

- **One recording for all items of a kind**: while recording, `parameters` is a named symbolic vector as `q` is, and
  `ToDict` slices it into components - leaves of the recording that read each item's vector at each call. So one
  recording serves every element of a user beam with its own cross section, and `SetObjectParameter(item,
  'parameters', ...)` acts at once (userParametersTest.py).
- **The limit**: a parameter that changes the structure of the computation - the number of Gauss points, the size of a
  matrix, a Python `if` - has no value while recording; it stays a constant of the Python code, and a structural
  variant is a recording of its own.

## 5. The interfaces, and what they leave out (#3056, #3057, #3058, #3062, #3063, #3064)

- **Visualization**: VObjectUserBody keeps `graphicsData` in local coordinates, and every point is mapped with the
  positionUserFunction in the visualization configuration (`EXUvis::AddBodyGraphicsDataMapped`), so a symbolic
  positionUserFunction draws a deformed mesh without Python; the normals of triangles are computed from the mapped
  corners. The graphicsDataUserFunction, in global coordinates, draws anything else; it reads the visualization
  parameters of its item through `mbs.GetObjectParameter(itemNumber, 'V...')` - there is no visualization argument.
- **Against a rigid body or a beam**, the user items have, or lack:

| feature | user items | how it could come, without changing the interfaces |
|---|---|---|
| beam outputs, PotentialEnergy, accelerations, Rotation, directors | through the outputVariableUserFunction, with `q_tt` (#3057) | Acceleration, AngularAcceleration, Rotation, VelocityLocal in C++ from the Jacobians |
| a constant mass matrix | `constantMassMatrix`: computed once and stored (#3058) | - |
| mass integral access, MarkerBodyMass, LoadMassProportional | `massIntegralUserFunction` for `∫ρ J_pos dV`, and `centerOfMass` (#3063) | - |
| an analytic Jacobian | numerical only | an optional jacobianUserFunction, or from the recording |
| algebraic equations, data coordinates, ODE1 | not in ObjectUserBody; ObjectGenericDAE gives ODE2, ODE1 and algebraic equations by its user functions, also symbolic ones, and data coordinates with NodeGenericData and its postNewtonStepUserFunction | - |
| drawing with contour colors and tiling | no | the C++ of the item colors the mapped points by its output variables |
| cable markers, GeneralContact on cables | refused: they name the C++ classes | the shape markers MarkerBeamCurve, MarkerSuperElementCurve and MarkerPlateSurface give curves and surfaces on beams, superelements and plates; a shape marker on the access functions of a user body is not built |
| node types | NodeUser is always Position and Orientation | the type from the given user functions, the user types |

## 6. The cost

**A call into Python**, `tools/benchmarks/measureUserFunctions.py`: a chain of 100 mass points on coordinate
springs, 2000 steps of explicit RK44, Windows, Python 3.13:

| variant | per step and spring | per call, more than C++ |
|---|---|---|
| C++ spring | 1.00 us | - |
| Python `springForceUserFunction` (floats in, float out) | 1.78 us | 0.16 us |
| symbolic user function | 1.20 us | 0.04 us |
| one ObjectGenericODE2 per mass point | 4.58 us | 0.72 us |
| one ObjectUserBody per mass point, Python force, stored mass matrix | 5.85 us | 0.97 us |
| the same, one symbolic force recorded for all bodies | 1.26 us | 0.06 us |

A call into Python costs 0.2 to 0.7 us, a Python user item of a few vectors about 1 to 2 us per evaluation: a model of
a few thousand Python user items runs, one of millions does not - that is what the symbolic functions and the compiled
items (RG8) are for. A Jacobian by numerical differentiation costs n+1 evaluations per item and Newton step. In 4
threads, 200 user rigid bodies with symbolic functions take 0.31 s instead of 0.77 s with one (#2978).

**The code**: per user function, its declaration in the definition file, one wrapper of about 8 lines in
evaluateUserFunctions.cpp and the call in the item; the std::function, its template instantiation and the symbolic
transfer are generated. ObjectUserBody with its user functions is about 520 hand-written lines of C++ and 300 lines of
definition; the user ANCF cable, beam and tetrahedron needed no C++ at all.

## 7. UserItemCreator: user items with the interfaces of the built-in items

`exudyn/symbolics/userItems.py` (#3111, #3125): a creator object with the Create functions of mbs and their arguments,
so that a script built with `creator = mbs` builds the same system of user items with `creator =
UserItemCreator(mbs)` - in Exudyn, to compare with the built-in items, and in the symbolic system (symbolicSystem.md).
The Create functions add the nodes, markers and loads of the built-in functions and an ObjectUserBody,
ObjectConnectorUser, ObjectJointUser or ObjectGenericDAE instead of the built-in object, all through `_AddUserItem(kind,
item, parameters, variant)`, which keeps the item in `items[kind]`, its symbolic parameters in `parameterBindings`
(#3159) and the user functions of its variant. Their user functions are Python first, so that the system runs in Exudyn
as built; `Record()` replaces them by one recording per kind (or per variant of a kind, #3203), each item with its
parameters. An argument the user item does not support raises, naming it. A connector at any local position, also the
center of a user mass point, is on a marker of the body (#3207).

| built-in (Create) | user item |
|---|---|
| CreateGround | the built-in ObjectGround |
| CreateMassPoint | ObjectUserBody on NodePoint: $\Mm = m\Im$, position $\qv + \pLoc$, Jacobian $\Im$, mass integral |
| CreateRigidBody | ObjectUserBody on NodeRigidBodyEP (the default) or NodeRigidBodyRxyz: the mass matrix with the coupling of a center of mass and the quadratic velocity terms of CObjectRigidBody, written once with exudyn.symbolics.kinematics for numbers and recordings (#3128); the Euler parameter constraint as algebraic equation (#3238); Lie group nodes refused |
| CreateSpringDamper, CreateCartesianSpringDamper | ObjectConnectorUser on two position markers with the forceUserFunction of the marker states (#3119, #3193) |
| CreateTorsionalSpringDamper | ObjectConnectorUser on two rigid markers, the turns in a data node with `unlimitedRotations` (#3218) |
| CreateRigidBodySpringDamper | ObjectConnectorUser on two rigid markers, the joint rotations among the parameters, Tait-Bryan or intrinsic (#3193) |
| CreateSphereSphereContact | ObjectConnectorUser with a data node of the gap and the impact velocity, the post-Newton step of ObjectContactSphereSphere, friction on rigid markers (#3197, #3219) |
| CreateRevoluteJoint, CreatePrismaticJoint, CreateSphericalJoint, CreateDistanceConstraint | ObjectJointUser on the rigid markers of the built-in joints, drawn by a graphicsDataUserFunction (#3140, #3147); the constraint functions written, their Jacobians by `JointJacobianUserFunction` (#3235); CreateDistanceConstraint also on given markers, such as those of AddKinematicTreeMarker (#3515); the other joints take a marker of AddKinematicTreeMarker (`_treeMarkers`: tree, link, local position and rotation) and add a copy with the local rotation R_l A^T A_J into the joint frame A_J, as `_MarkerWithRotation` of mbs.Create...Joint does; other markers refused (#3517) |
| SetKinematicTreeParameter | the arguments of `_TreeParameters` kept per tree (`_trees[...]['arguments']`), one replaced by its name of ObjectKinematicTree, the parameters of the tree and of its markers (`_treeMarkers`) set again; the recordings stay, the parameters are data; linkForces/linkTorques only for a tree created with them, another variant (#3518); GetKinematicTreeParameter reads them (#3519) |
| Robot.CreateKinematicTree(userItemCreator=...) | the link data of the robot as TreeLink (inertia in the joint frame, joint HT, parent, PD gains, the graphics of the robot), CreateKinematicTree of the creator with the reference and initial coordinates of the robot; a floating base by CreateRigidBody of the creator on Euler parameters (the built-in tree uses the rotation vector); friction and end stops as CoordinateSpringDamperExt on the joint node as before; PreStepControl by SetKinematicTreeParameter, AddSensors by a SensorUserFunction of the joint node (with its reference for Coordinates) and the parameters of the creator (#3519) |
| CreateCoordinateConstraint | ObjectGenericDAE with a NodeGenericAE (#3193) |
| CreateForce, CreateTorque | the built-in loads on a marker of the user body |
| CreateKinematicTree | ObjectUserBody on the NodeGenericODE2 of the joints (#3508), and with baseNodeNumber on a floating NodeRigidBodyEP (#3511: the base rows by the motion subspace of the node, translations A f and Euler parameters GLocal^T n, its constraint left to the solvers, the base offset a parameter): the recursions of CObjectKinematicTree (placements, velocities, bias accelerations with gravity, recursive Newton-Euler, composite rigid bodies) on Python lists of scalars, so that a known zero is no operation; the composite inertia added without a division by the mass; one variant per topology (`_treeVariants`), the link data, gravity, joint forces, gains and offsets and - in a variant of their own - the forces and torques per link as parameters (`_TreeParameters`); the argument processing and the graphics of the links shared with mbs.CreateKinematicTree (`_KinematicTreeData`), drawn by a graphicsDataUserFunction; forceUserFunction refused, a Python function is not recordable. AddKinematicTreeMarker (#3513): a MarkerBodyUser on the tree, Position | Orientation, its parameters those of the tree, the base offset of a fixed base and the local position; the frames of the links from the root to the link by `_TreeLinks`, the Jacobians by the joints of that chain (a revolute joint its global axis e and e x (p - p_j), a prismatic joint e) and the base columns of CObjectKinematicTree::ComputeJacobian (e_k, A GLocal e_k and its moment); one variant per (topology, link) in `_treeVariants`, recorded in Record by CreateSymbolicUserFunction with the MarkerIndex. The velocity of the marker is J q_t, as that of MarkerKinematicTreeRigid on a floating base (#3514), also off the unit norm of the Euler parameters |

**The Jacobian of a user joint** (#3235): `JointJacobianUserFunction` builds once per number of parameters, for
numbers and for recordings, an `esym.Function` of the derivative of the constraints by the 12 variations of the two
frames - the rotation `(I + skew(theta)) A` written by its components, so that the terms of the variations,
zero, go -, written by codeExport as a Python function of the frames and the parameters ('numpy' for numbers,
'symbolic' for a recording, then `Optimize(level=2)`). The symbolic counterpart of the derivatives of the C++ joints on
the connector interface by the same variations (`ComputeConstraintEquationsRigidDerivatives`, analytic, and
`ComputeConstraintEquationsRigidDiff`, automatic, #2884). The recorded Jacobians of the joints
have 55 instead of 34 operations (revolute), 112 instead of 85 (prismatic), 32 instead of 23 (distance) of the
hand-written ones they replace, with the same results. A recording for a kind has parameters of run-time size, so the
number of parameters is an argument there.

**Checked by the examples of the Create functions**: symbolicUserItemsCreateExamplesTest.py runs the Example of the
docstring of each Create function of mbs that UserItemCreator has, once as it is and once with `UserItemCreator(mbs)`
for the Create functions, recorded, the rigid bodies of both on NodeRigidBodyRxyz; the positions and velocities of the
nodes at the end agree to 4e-10 (the Cartesian spring-damper) and below 1e-11 for the others, and the CPU times of
both solvers are printed - the user items take 1 to 6 times as long, the joints the most. The example of
CreateDistanceConstraint, on a node, is refused by the user item.

**The forceUserFunction of the marker states** (#3119, #3183): a connector gets the frame and the twist of each of its
two markers and returns the forces on them, applied through the marker Jacobians, $\fv_{gen} = -\sum_i
(\Jm_{pos,i}\tp\fv_i + \Jm_{rot,i}\tp\mv_i)$, as ObjectJointUser gets the frames and returns its equations. The
earlier form, a function of `exudyn.ConnectorMarker` objects that applies forces by methods, cannot be recorded: its
methods return the numbers of the call, and the forces are side effects, not a result; it is kept as the
`markerAccessUserFunction`, for forces at points that the function computes on a body of many coordinates (a ball on an
ANCF cable). A user body without mass on the nodes of both bodies, the alternative, would bypass the markers and leave
the connector outside the list of connectors.

### The kinematic tree (#3504, #3508, #3511, #3513, #3515, #3517, #3518)

The user kinematic tree is a kinematic tree as symbolic item: `CreateKinematicTree` records the algorithms of
`CObjectKinematicTree` once per topology, so the tree is composed with the other recorded items in `SymbolicSystem`,
differentiated by the one-pass derivative and exported as code. Against the built-in item:

| property | ObjectKinematicTree | user kinematic tree |
|---|---|---|
| one evaluation | compiled, fastest | the recording in C++ (slower), Python (much slower) |
| joints, forces | six joint types; joint forces, P and D control, link forces, a forceUserFunction | the same, without the forceUserFunction (not recordable) |
| floating base | a rigid-body node; explicit solvers on the Lie group node and on NodeRigidBodyEP (#3507) | NodeRigidBodyEP |
| markers | MarkerKinematicTreeRigid, SensorKinematicTree | MarkerBodyUser of `AddKinematicTreeMarker`, SensorMarker |
| in `SymbolicSystem` | no | yes, with its markers and the items on them |
| derivatives | forward differences | the one-pass derivative of the recording |

**The recursions** (`_TreeLinks`, `_TreeInertia`, `_TreeFunctions`) follow `CObjectKinematicTree` in the same order:
placements $(\mathbf R, \mathbf p)$ of a link in its parent, motions and forces as pairs of 3-vectors, recursive
Newton-Euler for the forces and composite rigid bodies for the mass matrix, on Python lists of scalars so that a known
zero is no operation. The composite inertia of a child is added without a division by its mass, so massless links are
allowed. Measured (userKinematicTreeTest.py): mass matrix and forces to 1e-16 of the built-in tree at random states.

**The floating base** is a NodeRigidBodyEP; the item adds the rows of its seven coordinates by the motion subspace of the
node - translations $\mathbf A\fv$, Euler parameters $\mathbf G\tp\nv$ -, which are $\mathbf G\tp$-projected, and no
term for the constraint $\boldsymbol\theta\tp\boldsymbol\theta = 1$: the implicit solvers take it as algebraic equation,
the explicit C++ solvers as the rank-one term of {ref}`sec-explicitsolver-eulerparameters`, which is exact for
$\mathbf G\tp$-projected rows, `SolveExplicit` by its multiplier and the projection. Measured
(userKinematicTreeFloatingBaseTest.py): 4e-16 at random states, generalized-alpha 1.3e-14 and RK44 2e-15 after 0.4 s.

**The markers** (`_TreeMarkerFunctions`): the frames of the links from the root to the link, the Jacobians by the joints
of that chain and, with a floating base, the columns of `CObjectKinematicTree::ComputeJacobian`; their parameters are a
copy of those of the tree, kept equal by `SetKinematicTreeParameter`. The velocity is $\Jm_{pos}\dot\qv$, as that of
MarkerKinematicTreeRigid also off the unit norm of the Euler parameters (#3514). Measured
(userKinematicTreeMarkerTest.py, userKinematicTreeJointsTest.py): marker outputs 2e-15, connectors, loads, joints and
GeneralContact on them to 1e-11 against the built-in items; in `SymbolicSystem` (userKinematicTreeSymbolicSystemTest.py)
the equations equal Exudyn's, the exact Jacobian 4e-13 against central differences.

**Later, not in this development:** new joint types as Python functions returning a placement and a motion subspace;
forces inside the item; one program over many states (Numba, GPU) for ensembles; a direct inverse of the mass matrix
along the tree, which would first be a change of the C++ explicit solvers (ObjectKinematicTree inverts its mass matrix
densely with `computeMassMatrixInversePerBody`).

## 8. Built-in items as recorded user items

A user item that reproduces a built-in item is recorded by `Record()` for `SymbolicSystem` and the uniform evaluation;
the recording sets the rules for how the built-in computation is rewritten:

- **Fixed structure per kind.** Sizes, the number of markers, loops and the branches of a Python `if` are fixed when
  the function is recorded. A value that changes them - a number of sheaves, the topology of a tree, the constrained
  axes - is a Python constant, and each value is a variant of the kind with a recording of its own
  (`_AddUserItem(kind, item, parameters, variant)`); numbers that do not change the structure are `parameters`.
- **Branches as selects.** A branch on data is `IfThenElse`, `min`, `max`, `abs`; both branches are computed, so the
  branch not taken must not give inf or nan: a denominator is guarded inside the branch,
  `IfThenElse(c, x/IfThenElse(c, y, 1.), 0.)`, as in `_SphereSphereContactFunctions`.
- **Iterations unrolled.** An iteration has a fixed number of steps, no exit on convergence; a closed form is preferred.
- **No exceptions.** A check that raises during the computation moves to the arguments of the Create function, or is
  left out.
- **No mbs inside.** A recording that reads mbs is refused by `SymbolicSystem`; a user function of the built-in item
  (an offset or force user function) is taken only if it can be recorded, and refused by `_Refuse` otherwise.
- **Jacobians.** A user body or ObjectGenericDAE has the one-pass derivative of its recordings; a user connector a
  numerical one in C++ and an exact one in `SymbolicSystem` (`_ConnectorJacobian`); a user joint
  `JointJacobianUserFunction`. The analytic Jacobians of the built-in items are not reproduced, so a user item agrees
  with its built-in item to the bit only with the same formulas in the same order, otherwise to a tolerance.

**Built**: the items of the table of Section 7, each checked against its built-in item (symbolicUserItemsCreateExamplesTest.py,
the test models of Section 2), and the kinematic tree with markers on its links - the MarkerBodyUser recorded and
assembled by `SymbolicSystem` (userKinematicTree*Test.py).

## 9. Decisions

| decision | why |
|---|---|
| the user body is a finite element on existing nodes, with the body access functions (maintainer 2026-10-11) | every marker, connector, load and sensor works on it at once; ObjectGenericODE2 is a superelement, reached only at its mesh nodes |
| the user connector gets its markers as Python objects per call (2026-10-12) | arrays of fixed marker quantities cannot reach a shape marker at varying local coordinates |
| four user types per enumeration (2026-10-12) | enough to start; beyond them a user item reuses a type |
| `qRef, qTotal` instead of displacements (2026-10-22, #3062) | nearly every user body needed the total coordinates; the C++ may move to total coordinates where they give a performance gain (#1910) |
| `parameters` a vector, its names in a ParameterLayout of the kind (#3056) | one recording serves every item of a kind |
| no visualization argument; graphics data mapped by the positionUserFunction (2026-10-22, #3064) | the graphics function reaches its item through `mbs`; a symbolic body is drawn without Python |
| no algebraic equations, data coordinates or ODE1 in ObjectUserBody (2026-10-22) | ObjectGenericDAE gives them, with its own user functions; CreateCoordinateConstraint of the creator uses it |
| the Create functions on a creator object with the signatures of mbs, no classes per item (2026-10-26) | one script for the built-in and the user items |
| connectors by the forceUserFunction of ObjectConnectorUser, drawn by a Python graphicsDataUserFunction (2026-10-26) | the connector stays a connector; returning the forces is the form of the symbolic user items |
| a C++ item with numerical and symbolic parameters, a symbolic item without user functions, not planned (2026-10-28) | the user items are symbolic by their recordings; the parameters as variables (#3152) and the system variables (#3151) would allow it later |
| the symbolic parameters are the `parameters` of the user items, kept by `_AddUserItem` in the ParameterBindings of the creator (2026-11-02, #3159, #3207) | one place adds an item, its kind and its parameters; MainSystem and the C++ items stay numeric |
| `RigidBodyInertia` and its shapes for numbers and symbolic values, no symbolic counterparts (2026-11-01, #3159) | one set of inertia functions; a script gives numbers or expressions |
| the kinematic tree as symbolic item in `exudyn.symbolics.userItems`, with only the arguments of `mbs.CreateKinematicTree` and its six joint types (2026-11-14, #3504) | composed, differentiated and exported with the other recorded items, validated against the built-in tree; not primarily for reinforcement learning |
| Euler parameters in the explicit C++ solvers first, their constraint by projection, no Baumgarte term (2026-11-14, #3507) | the floating base runs with explicit and implicit solvers without a Lie group node; the projection works well usually |
| the mass matrix of the tree solved by the solvers (2026-11-14) | an inverse is hard to include in the symbolic system |
| markers on links as MarkerBodyUser recorded per link, not an index of a body part in ObjectUserBody (2026-11-14, #3513) | the body interface stays; the same serves other multi-part bodies |
| a joint on a tree marker takes a copy turned by `localRotation` (2026-11-15, #3517) | a parameter, no new recording; as `mbs.Create...Joint` turns a given marker |
| `SetKinematicTreeParameter` sets the tree and its markers (2026-11-15, #3518) | the markers keep a copy of the parameters of the tree |
