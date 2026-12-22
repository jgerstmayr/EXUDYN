(sec-revisions)=
# Revisions

What changed between one release of Exudyn and the next, in prose, for somebody who has models
written against the previous one. Every single resolved issue is in the
[changelog](../../CHANGELOG.md), and the issues themselves are in the
{ref}`issue tracker <sec-issuetracker>`; this chapter is the short version, and a new section is
added on top of it at each release.

This chapter is deliberately short. The development behind it is recorded **step by step** in
plans and logs, which are working documents of the project rather than user documentation:
*revision2026* (what version 1.12 is), *revision2026b* and *revision2026c* (what version 1.14 is) are closed, the plan
*revision1.15* is open.
They are linked from the [developer documentation](../dev/README.md), together with the
[decisions](../dev/DECISIONS.md) that set the course of the project.

(sec-revisions-after-1-14)=
## After version 1.14

The development versions after 1.14.6, which lead to 1.15.

### What can break a script

- **`machines.InvoluteGear` samples the involute over the flank only** (#4336, #4329): `maxSteps` is the number of
  points of one flank (at least 2, a ValueError below); from 3 on the pitch point is one of them, so that the tooth
  thickness on the pitch circle is exact. Every gear outline changes; gears with many teeth and small `maxSteps` work.
  The default is 25 instead of 100, about the number of points of before, with the flank within 5e-4 of the module of
  the exact involute; a given `maxSteps` gives 3 to 5 times the points of before.
- **`SetSolutionState` sets the time of the row also in the current state** (#4330), so that the label `time = ...` of
  the render window and of images shows the time of the state drawn; `mbs.systemData.GetTime()` then gives that time.
- **The settings of EigenSparse are in `simulationSettings.linearSolver.eigenSparse`** (#4253), stored with the
  settings of a run: `solveByRows`, `parallelSubstitution`, `parallelSubstitutionPivotThreshold`,
  `parallelSubstitutionTreeDepth`, `levelSubstitution` and `levelSubstitutionMinimumWork`. `exu.special.solver.eigenSparse`
  is removed without deprecation; a script that set one of them sets it in the simulation settings instead.
- **`exudyn.special.beams` is removed** (#4246): the lumped mass of `ObjectBeamGeometricallyExact` is its parameter
  `lumpedMass`, stored with the model and chosen per beam, instead of `exu.special.beams.geometricallyExactLumpedMass`
  for all beams.
- **`ObjectJointSliding` and `MarkerBodyBeamShape` are removed** (#3786), deprecated since 1.14: the sliding joint on
  a chain of beam elements is `ObjectJointCurve` on one `MarkerBeamCurve` over the elements; with `elementShape=True`
  the curve is the shape of the elements and the results are those of `ObjectJointSliding` to round-off. The data node
  holds the segment and the curve parameter, `[-1, s]` lets the joint find the segment of `s`; `constrainRotations`
  locks the rotations about the tangent, the normal and the binormal (none by default). `exudev scripts` reports both
  names in a script.
- **The pressure parameters of the solids are removed** (#3977): `pressureFaces`, `pressures` and `followerPressure`
  of `ObjectSolidTetrahedron` and `ObjectSolidFEM` are `LoadSurfacePressure` on a surface marker, with `pressureMode =
  Follower` for `followerPressure=True` and `Reference` for `False`. On `ObjectSolidFEM` the marker is
  `MarkerSuperElementSurface(bodyNumber=oMesh, faces=fem.GetSolidElementFaceNodes(pressureFaces))`, on single
  tetrahedra `MarkerNodesSurface(nodeNumbers=nodes, faces=fem.GetSolidElementFaceNodes(...))`; several pressures are
  several loads. The results are the same to round-off; the follower stiffness needs `computeLoadsJacobian` in the
  time integration and in `ComputeJacobianODE2RHS`, the static solver has it by default.
- **`ObjectSolidFEM` takes `materialNumbers`** (#4028): the parameter `materialNumber` is replaced by the list
  `materialNumbers`, with `elementMaterials`, the index in it of the material of each element (empty: the first for
  all), so that a mesh of several materials is one object; write `materialNumbers=[material]`.
  `CreateSolidFEM(mbs, fem)` with the materials stored per element set (`FEMmodel.SetMaterial`) creates one object
  with all of them, its faces in their colors; the nodal stresses, strains, temperatures and histories are averaged
  over the elements of one material at a node, the first of its materials in `materialNumbers`, as they jump between
  materials ([solidFEMMaterialsTest.py](../../python/TestModels/solids/solidFEMMaterialsTest.py)).
- **The Green-Lagrange strain of the solids from the displacement gradient** (#4151): the solid elements
  (`ObjectSolidTetrahedron`, `ObjectSolidElement`, `ObjectSolidFEM`, the hyper-reduced bodies and `MeshEvaluator`)
  compute $\Em = \frac{1}{2}(\Hm + \Hm\tp + \Hm\tp\Hm)$ instead of $\frac{1}{2}(\Fm\tp\Fm - \Im)$, and Neo-Hooke and
  Mooney-Rivlin their stresses with $\ln J$ and the deviators of $\Em$ from $\Hm$, so that the round-off of the
  stresses scales with the strain instead of being about $10^{-16}$ of the Young's modulus at any deformation. Newton
  reaches the default `absoluteTolerance` also for stiff bodies at small strain: the hyper-reduced steel beam spinning
  up of `ffrfSpinUpSolidTest.py` (enriched basis) takes with the default 1001 steps and 37 Jacobians instead of 6607
  steps and 13832 Jacobians. Results of the solids change at the level of the Newton tolerance.
- **`FEMmodel.TrainECSW` samples the same elements on every platform** (#4161): elements that reduce the residual of
  the training equally, to $10^{-6}$ - the mirror images in a symmetric mesh -, are taken in a fixed order instead of
  by round-off, which picked another set of the same training residual between environments and moved the results of
  a hyper-reduced body by percents. A symmetric mesh may sample other elements than before; the link of
  `ffrfHyperReducedLinkTest.py` deviates from the full mesh by 0.63 instead of 0.66 percent of its length.
- **Python 3.10 is no longer supported** (#3799): wheels and tests cover Python 3.11 to 3.15, and `requires-python` is
  `>=3.11`.
- **`Robot.CreateRedundantCoordinateMBS` has no joint loads** (#3361): the arguments `createJointTorqueLoads` and
  `jointLoadUserFunctionList`, deprecated since 1.13, are removed, and the result has no `jointTorque0List` and
  `jointTorque1List`; `Robot.SetControl` actuates the joints.
- **`MarkerPlateSurface` is `MarkerShellSurface`, two-sided by default** (#3837): the surface of the plate elements
  is the midsurface of a layer of their thickness, and the contacts act on both faces, on the side where the sphere,
  the curve or the point is - a body that gets below a plate is pushed down, not up through it. A model with
  `offset=h/2` for the upper face gives the same contact from above without the offset. `MarkerRigidSurface` and
  `MarkerSuperElementSurface` stay one-sided; with `twoSided=True` and a `thickness` they are the mid-surface of a
  layer as well, e.g. a bowl of a sphere patch. `visualizationSettings.contact.showSurfaceNormals` draws the normals of
  the patches.
- **No friction of a pulling contact force** (#3847): the contacts of spheres, cylinders, cones, triangles,
  polytopes, curves and surfaces take the friction of the pressing normal force only; at the end of a contact the
  linear damping pulls, and its friction acted along the sliding and accelerated it - a foot leaving the ground was
  thrown up. Models with friction and contact damping give slightly different results. `ObjectConnectorRollingDiscPenalty`
  (also its `rollingViscousFriction`) and `ObjectContactConvexRoll` took the friction of the magnitude of the normal
  force and take that of the pressing force now as well (#3850): the friction of the pulling force held a body leaving
  the ground as if the ground were sticky - the hop of `leggedRobot.py` relied on it.
- **Examples moved** (#3843): eleven larger examples are in `python/Examples/demos` (`contactPrimitivesShowcase`,
  `curveMarkersDemo`, the three `flexBodyDemo...`, `rollerCoaster`, `rollerCoasterFlexible`, `craneReevingSystem`,
  `involuteGearGraphics`, `ballBearningModel`, `pistonEngine`) and `leggedRobot.py` in `python/Examples/robotics`; the
  documentation has a page for each subfolder of the examples (#3838). `leggedRobot.py` controls its joints by
  torsional spring-dampers whose offsets follow the desired angles, about five times faster than the torques from
  sensors before.
- **Test models in folders** (#4019): the test models are in 15 subfolders of `python/TestModels` by the feature
  they test (`rigidBodies`, `connectors`, `contact`, `beams`, `ancf`, `solids`, `fem`, `ffrf`, `robotics`,
  `symbolic`, `userFunctions`, `solvers`, `analysis`, `graphics`, `system`), with a section each in the documentation;
  `testData` stays in `python/TestModels`. `doublePendulum2DControl.py` and `objectFFRFreducedOrderShowModes.py` are
  in `python/Examples`, `interfaceTest.py` in `python/PerformanceModels` (#4024).
- **Test models of the solids merged and renamed** (#4175): `loadSurfacePressureTest.py` is part of
  [solidFEMPressureTest.py](../../python/TestModels/solids/solidFEMPressureTest.py), the pressure on `ObjectSolidFEM`;
  the test of the `FEMmodel` functions per element type is
  [femModelElementTypesTest.py](../../python/TestModels/fem/femModelElementTypesTest.py), beside
  [solidFEMElementTypesTest.py](../../python/TestModels/fem/solidFEMElementTypesTest.py) of `ObjectSolidFEM` per type.
- **`ObjectContactConvexConvex` has contact points where a face or an edge crosses the edge of a face** (#3839):
  besides the corners over a face, the points where the edges of the other shape near the face cross its boundary,
  so that a box sliding over the edge of a plate, or tipping about it, has a force that changes continuously - the
  implicit solver no longer reduces its step to $10^{-7}$ s there; models with such contacts give other results.
- **A shaft in a bore of a small clearance touches where it is closest** (#4090): with `isHollowCylinder1` of
  `ObjectContactCylinderCylinder` and `isHollowCone1` of `ObjectContactConeCone`, the contact points on a rim lie in
  the direction of its eccentricity relative to the clearance of the rim, no longer relative to the radius; at a
  clearance of $10^{-3}$ of the radius the deepest point was up to 35 degrees off and turned with the shaft, which
  penetrated the wall by several micrometers before the contact acted. Models of a small clearance give other results
  ([hollowContactTest.py](../../python/TestModels/contact/hollowContactTest.py)).
- **`ObjectJournalBearing`: other results in a transient, a friction torque, a new user function** (#4113, #4114,
  #4115, #4119); the new features are under *What is new to use*. A model of 1.14 meets four changes:
  - *The film boundary.* The default `filmBoundary=exu.JournalBearingFilm.ZeroPressure` integrates the positive
    pressure between the two angles where it vanishes, which move with the rate of the eccentricity, in closed form;
    1.14 integrated over the half of the circumference from the largest gap whatever the rate (Flores et al.), now
    `FixedPiFilm`. The steady states are the same; in a transient a squeeze motion gets the exact radial force and no
    tangential force, which the fixed half gave it, so that the locus of a journal starting from the center or after a
    load step, and the damping of the film, change. `filmBoundary=exu.JournalBearingFilm.FixedPiFilm` gives the
    results of 1.14 ([journalBearingFilmTest.py](../../python/TestModels/connectors/journalBearingFilmTest.py)).
  - *The friction torque.* The film acts with the torque of its Couette shear and the moment of the film force on the
    journal, and with the negative torque on the bearing, so that the angular momentum is conserved; a journal turning
    without a drive slows down, a free bearing body is taken along. `cavitatedShear` (default 1, the full shear of the
    circumference, Petroff's torque at the center) weights the shear of the cavitated region. A model whose journals
    turned freely at a constant speed needs a drive, or a large polar inertia, to keep the speed
    ([journalBearingTorqueTest.py](../../python/TestModels/connectors/journalBearingTorqueTest.py)).
  - *A bearing that turns about its axis.* The angular velocity of the film is that of the journal relative to the
    bearing, $\omega_J - \omega_B$, as its eccentricity rate already was, so that the wedge velocity is
    $\omega_J + \omega_B - 2\dot\gamma$ of a fixed frame; it was too large by $2\omega_B$, and a journal turning
    together with its bearing got a film force. A fixed bearing gives the same results as before
    ([journalBearingTest.py](../../python/TestModels/connectors/journalBearingTest.py)).
  - *The `forceUserFunction`* has the arguments `(mbs, t, itemNumber, relativePosition, relativeVelocity,
    angularVelocityJournal, angularVelocityBearing, axisBearing, axisJournal)` - the full vector from the bearing
    center to the journal center (the eccentricity is its part normal to `axisBearing`) and its rate seen from the
    bearing, the global angular velocity vectors and the local z axes of marker 1 and marker 0 - and returns 6 values,
    the force and the torque on the journal at its center; the bearing gets the negative force and the negative torque
    with the moment of the offset. A user function of 1.14 computes `eccentricity`, `eccentricity_t` and
    `angularVelocity` (now $\omega_J - \omega_B$) from these as the item page shows and appends `[0, 0, 0]` to its
    force.

  The item page states that the item constrains nothing: the axial motion and the tilting of the journal need other
  joints or connectors.
- **The teeth of `exudyn.machines.InvoluteGear` have the thickness of the standard** (#4098): $\pi m/2$ minus half
  the `backlash` on the pitch circle; the polar angle of the involute at the pitch circle came from the sampled
  profile, which made each tooth thicker by about $0.002\,z\,m$ with the default `maxSteps` (0.7 mm at 30 teeth and a
  module of 12 mm), so that two drawn gears overlapped. A gear with internal teeth has gaps of $\pi m/2$ plus half the
  backlash (they were pointed), `graphics.InvoluteGear` draws its ring as a closed solid, and a gear of more than
  about 100 teeth, with the base circle below the root circle, is generated instead of raising an error. The new
  `machines.InvoluteGearMesh` gives the play of two gears at a center distance - the operating pressure angle, the
  circumferential play for the `backlash` of `ObjectConnectorCoordinateSpringDamperExt` and the contact ratio;
  `Examples/gearBacklash.py` takes its play from a larger center distance and thinned teeth and shows the arm
  swinging inside the play at the bottom, where it settles by the damping `dPlay` inside the play (#4122); the
  damping of the flanks alone cannot stop a swing between them
  ([involuteGearMeshTest.py](../../python/TestModels/graphics/involuteGearMeshTest.py)).
- **The closest point on a patch at a pole** (#3840): at the pole of an ellipsoid or sphere patch the closest point
  leaves the pole towards the point; a ball beside the bottom pole of a bowl (`SpherePatch(..., inward=True)` with its
  poles vertical) fell through it before.
- **`Robot.SetControl` sets the control of the trajectory at time 0 in the model at once** (#3842), before or after
  `CreateKinematicTree` and `CreateRedundantCoordinateMBS`, so that the initial accelerations of the solver see the
  control towards the trajectory and the compensation, rather than the PD control towards `robot.q0`; a robot whose
  start is set only at the node, `mbs.SetNodeParameter(nodeGeneric, 'initialCoordinates', q0)`, no longer jumps by
  centimetres in the first steps, and the results of a controlled robot change slightly in the first steps.
- **`ComputeLinearizedSystem` and `ComputeODE2Eigenvalues` include the couplings of loads** (#3789, #3800): they
  linearize at the initial state, where the loads are not applied; with `staticSolver.computeLoadsJacobian` (default
  True) the stiffness and damping matrices contain the Jacobian of the loads with a user function by the coordinates
  of their markers and of `mbs.systemData.AddODE2LoadDependencies` - a controller in a load user function. With the new
  argument `computeAtStaticEquilibrium=True` both compute the static equilibrium of the loads first and linearize
  there, with the stiffness of all loads and of the reaction forces of the constraints - a pendulum under gravity gets
  its frequency, also without any other stiffness across it (#3822); the initial state of the system is not changed.
- **The static solver with `constraintReactionDerivative`** starts each load step with the Lagrange multipliers of the
  previous one instead of 0 (#3822), so that a mechanism keeps the stiffness of its reaction forces; without the
  setting nothing changes.
- **`ComputeODE2Eigenvalues` with a stiffness matrix that is not symmetric** (#3788) solves the general eigenvalue
  problem (`scipy.linalg.eig`, `scipy.sparse.linalg.eigs`) with the warning `solver.nonsymmetricStiffness`, instead of
  `eigh`, which read one triangle of the matrix; the eigenvalues may be complex.

- **`GetMarkerOutput` of the coordinate markers returns a float** (#3794): an output with one component is a float
  and one with more components a numpy array, for nodes, objects, sensors and now also markers - `Coordinates` of
  `MarkerNodeCoordinate` and its kin was an array of size 1. The docstrings of the `Get...Output` functions state the
  rule.
- **`visualizationSettings.nodes.drawNodesAsPoint` is `nodes.drawSimplified`** (#3796), as for connectors, markers,
  loads and sensors; the former name works with a `DeprecationWarning`.
- **Newton at the round-off level of its residual** (#3792): `newton.roundOffFactor` is 100 (was 10), so that a fine
  mesh of stiff beams, whose residual stagnates at the round-off of its elastic forces far above `absoluteTolerance`,
  is accepted there instead of reducing its steps without end; the implicit Runge-Kutta solvers (`LobattoIIIA4`,
  `Radau5`, ...) accept the round-off level as well. Results of models that stagnated in some steps change slightly.
- **`ObjectConnectorCoordinateSpringDamperExt` recommends a step size at its limit stops** (#1415), as the contact
  items do: a step in which a stop is reached or left is repeated with the step to the switch, if
  `timeIntegration.discontinuous.useRecommendedStepSize` is True (the default); a stiff stop that a constant step
  jumped over gets its penetration and its rebound, and results of models with limit stops change.
- **The limit stops of `ObjectConnectorCoordinateSpringDamperExt` push and never pull** (#3873): the force of the
  stiffness and damping of a stop is clamped to the side of the stop, as for the contacts, so that the damper no longer
  holds a coordinate leaving the stop - it leaves when the force is zero. Results of models with damped limit stops
  change, e.g. the end stops of the robots of `exudyn.robotics`. The regularized friction (`frictionProportionalZone`
  $\neq 0$) is no longer switched in the post-Newton step of an item with limit stops, where it has no state.
- **A click on the icons Contour and Display of the icon bar** opens the dialog of the visualization settings with only
  the group `contour`, or `camera`, `scene` and `window` of the view, expanded (#3797); a click on the icon View does
  nothing. The clicks no longer repeat the last choice of the second layer, which was not visible.
- **Hurty-Craig-Bampton modes with RBE3 interfaces that share nodes** (#3793): `ComputeHurtyCraigBamptonModes` with
  `RBE3` or `FlexibleIE` takes interfaces with common nodes, whose displacements enter the averages of each of them;
  shared nodes made the static modes wrong before.
- **`ObjectConnectorCoordinateVector` with quadratic terms on velocity level** (#1032): the equations of the index 2
  solvers are the time derivative of the position equations, $2\mathbf{Y}(\mathbf{q} \circ \dot{\mathbf{q}})$, where they had
  $\mathbf{Y}\dot{\mathbf{q}}^2$, and with `velocityLevel=True` the Jacobian of the quadratic terms is the one by the velocities.
  Models with `quadraticTermMarker0/1` and an index 2 solver or `velocityLevel=True` change.
- **`ObjectConnectorCoordinateVector`: the `jacobianUserFunction` is optional** (#3803): without it, the Jacobian of
  the `constraintUserFunction` is computed by central differences; the `jacobianUserFunction` may also return an
  `exu.MatrixContainer` with sparse triplets.
- **The solution viewer reopens with the view of the renderer before** (#3774): `SC.renderer.Stop()` saves the view
  of the windows it closes, also of one the user closed already, and `RestoreSavedState()` cancels the zoom all of
  `Start()`; `SetState()`, and with it `RestoreSavedState()`, also resizes and moves an open window to the stored
  size and position.
- **A double click selects an item in the render window** (#3804): a double click with the left mouse button shows
  the information of the item under the mouse and highlights it; a single click only activates the window, which it
  did not before when coming back from another window, e.g. the solution viewer.
- **`processing.Minimize` with `enforceBounds`** clamps the parameters also in the stored `parameterList` and in the
  returned optimum, which could lie outside the bounds, and no longer changes the parameters of scipy in place
  (#3805); the iterations of a model whose parameters reach a bound change. `GeneticOptimization` with
  `useDispyWebMonitor=False` opens no web monitor.
- **`robotics.mobile.MobileKinematics(R, lx, ly)`** takes half the wheel track and half the wheel base, as its
  formulas always did; its docstring said the full distances, and `ROSMobileManipulator.py` turned the platform twice
  as fast as commanded (#3805).
- **The `jacobianUserFunction` of `ObjectConnectorCoordinateVector`** is the derivative by the values of the markers,
  $n_{ae}$ rows and `len(q)` columns, which the connector multiplies by the Jacobians of the markers (#3815); for
  `MarkerSuperElementInterface`, whose values are field amplitudes, it had to be given by the coordinates of the body,
  and the central differences without a `jacobianUserFunction` were wrong. For `MarkerNodeCoordinates` and
  `MarkerObjectODE2Coordinates` nothing changes.
- **The check of the initial velocities** of the implicit solvers takes the time derivative of a position-level
  constraint from its residual (#3814): a coordinate constraint or a generic joint with a time-dependent
  `offsetUserFunction` and without `offsetUserFunction_t` no longer warns for consistent initial velocities, warns for
  inconsistent ones, and `projectInitialVelocities` moves the velocities to the offset velocity instead of to zero.
- **The values of `OutputVariableType.UserType0` to `UserType3`** are the bits 43 to 46 (#3824), the last ones of
  the enum, after the new `RotationVector`; their names and the names a script gives them are unchanged.
- **The robot models give `jointConnectorList`** (#3899): `Robot.CreateKinematicTree` and
  `Robot.CreateRedundantCoordinateMBS` return per link the one `ObjectConnectorCoordinateSpringDamperExt` with the
  friction and the end stops of the joint, or None; the keys `jointFrictionList` and `jointEndStopList`, which held the
  same connector twice, are removed.
- **`exudyn.robotics.rosInterface` is for ROS 2** (#3905): it uses rclpy and the standard topics of ROS 2; the ROS 1
  interface (rospy) and its examples ROSMassPoint.py, ROSTurtle.py and ROSMobileManipulator.py are removed. A model
  creates a `ROSInterface`, adds the publishers and subscriptions of its robots and calls `AddToSystem(mbs)`
  ({ref}`sec-robotics-ros`).
- **`viscousFrictionFactor` of `ObjectConnectorCoordinateSpringDamperExt` acts without dry friction** (#3897): with
  `frictionProportionalZone=0` and no dry friction it is a damping on the relative velocity; before, it gave no force
  then. `JointAxisFeatures(viscousFriction=...)` alone is accepted.
- **The contact drawing settings are in `visualizationSettings.contact.show` and `contact.color`** (#3852): the
  switches `showContactForces`, `showContactForcesValues`, `showSurfaceNormals`, `showSearchTree`,
  `showSearchTreeCells` and `showBoundingBoxes` of `contact` are `contact.show.forces`, `forceValues`,
  `surfaceNormals`, `searchTree`, `searchTreeCells` and `boundingBoxes`; `colorSearchTree` and `colorBoundingBoxes` are
  `contact.color.searchTree` and `boundingBoxes`; `contactForcesFactor`, `contactForcesRadius` and
  `contactPointsDefaultSize` are `contact.forcesFactor`, `forcesRadius` and `pointsSize`. `connectors.showContact` is
  `contact.show.curves`, with the new `contact.show.circles` and `contact.show.points` for the circles and points of the
  cable contacts, of `ObjectContactCurveCircles` and `ObjectContactCoordinate`; the deprecated flag switches the curves
  only. The old names are deprecated until 2029. The surfaces of the surface markers are drawn by the contact items
  with `contact.show.surfaces` (default off), each patch subdivided by its curvature and at least
  `contact.surfaceMinTiling` times; `pointsPerPatch` of the visualization of the surface markers is removed, and the
  markers draw their point, the nodes of the plate elements or the mesh nodes of the faces. `contact.show.curves` also
  draws the curves of the curve markers of the contact items as lines.
- **The solvers refuse a constraint whose offset user function they would not evaluate** (#3861): at velocity level
  (`useIndex2Constraints`, `TrapezoidalIndex2`, the implicit Runge-Kutta methods, the explicit solvers with
  `eliminateConstraints`) `offsetUserFunction` of `ObjectJointGeneric` or `ObjectConnectorCoordinate` (also with
  `velocityLevel=True`) needs `offsetUserFunction_t`, at position level `offsetUserFunction_t` needs
  `offsetUserFunction`; `ObjectJointCurve` and `ObjectJointCurve2D` are refused at index 2. Before, the function was
  ignored without a message. `ObjectJointGeneric` evaluates `offsetUserFunction_t` at velocity level.
- **Every declared deprecation warns** (#3862): `exudyn.SolveStatic`, `exudyn.SolveDynamic`,
  `exudyn.ComputeODE2Eigenvalues` (use `mbs.SolveStatic`, ...), `SC.AttachToRenderEngine`, `SC.DetachFromRenderEngine`,
  `SC.renderer.Detach` and `MatrixContainer.SetWithSparseMatrixCSR` give their `DeprecationWarning`; `localPosition` of
  `MarkerBodyRigid` and `MarkerKinematicTreeRigid` is deprecated (removed in 2031) and warns: use
  `localHT=exu.HT(translation=p)`; `MarkerRotationMode.Standard` warns on `MarkerSuperElementInterface` as well.
- **`FEMmodel.CreateBlockMesh` replaces `CreateTetrahedralBlockMesh`** (#3947): the same meshes, with
  `elementType='Tet4'` or `'Tet10'` in place of `meshOrder=1` or `2`, and the block placed by a homogeneous
  transformation, `transformation=exu.HT(translation=p)` in place of `position=p`; `CreateTetrahedralBlockMesh`
  (new in 1.14.6) is removed.
- **`FEMmodel.eigenValues` holds the eigenvalues of the computed modes, also with the dense solver** (#3935):
  `ComputeEigenmodes(nModes, excludeRigidBodyModes=6, useSparseSolver=False)` stores the `nModes` eigenvalues of the
  modes in `modeBasis`, as the sparse solver does, and no longer all eigenvalues of the mesh; `GetEigenFrequenciesHz()[0]`
  is the first elastic frequency then, where a script took `[6]` before. The free modes of
  `ComputeHurtyCraigBamptonModes` (no interfaces) store those of their modes without the rigid body modes.
- **`exudyn.FEM.FEMmodel` takes the place of `FEMinterface`** (#3929): the same data, files and functions, with one
  argument list per function. `ComputeHurtyCraigBamptonModes(interfaces, nEigenModes, ...)` takes the interfaces as
  node lists or as the dicts of `fem.GetInterface(nodes, weights)` - `interfaces=[fem.GetInterface(n, w) for (n, w) in
  zip(boundaryNodesList, boundaryNodesWeights)]` in place of `boundaryNodesList=..., boundaryNodesWeights=...`, also in
  `ComputeHurtyCraigBamptonModesNGsolve`; `ComputeEigenmodes` and `ComputeEigenmodesNGsolve` take `nEigenModes` in
  place of `nModes`, the HCB modes `verbose` in place of `verboseMode` and `timerTreshold`; `GetNodesInCube` is
  `GetNodesInBox`, `ComputeEigenModesWithBoundaryNodes` is `ComputeEigenmodesWithBoundaryNodes`. `FEMinterface` is
  deprecated (removed in 2031): it keeps the earlier names and arguments and warns once, at `FEMinterface()`;
  `exudev scripts` reports it.
- **The `...NGsolve` computations of the FEMmodel and `excludeRigidBodyMotion` are deprecated** (#3993, removed in
  2031, with `FEMinterface`): `ComputeEigenmodesNGsolve(bfM, bfK, nEigenModes, ...)`,
  `ComputeHurtyCraigBamptonModesNGsolve(bfM, bfK, interfaces, nEigenModes)` and
  `ComputePostProcessingModesNGsolve(fes, material, ...)` are `ComputeEigenmodes(nEigenModes, ..., backend='ngsolve')`,
  `ComputeHurtyCraigBamptonModes(interfaces, nEigenModes, backend='ngsolve')` and
  `ComputePostProcessingModes(material, ..., backend='ngsolve')`, which they call; `excludeRigidBodyMotion=True` of
  `ComputeHurtyCraigBamptonModes` is `frame=HCBframe.firstInterface` (the default), `False` is `frame=HCBframe.none`.
  They warn and are counted in `exudyn.diagnostics.deprecation`; the examples use the new calls.
- **`exudyn.FEM.KirchhoffMaterial` is deprecated** (#3995, removed in 2031): the functions of `FEMmodel` take a
  material item, `KirchhoffMaterial(E, nu, rho)` is `MaterialSolidBasic(youngsModulus=E, poissonsRatio=nu, density=rho)`;
  `KirchhoffMaterial(materials=..., fes=fes)` of the regions of an NGsolve mesh is `{name: material}` or no material,
  the materials that `ImportMeshFromNGsolve` stores per region. It warns, and each `KirchhoffMaterial()` is counted in
  `exudyn.diagnostics.deprecation`.
- **`ImportMeshFromNGsolve` warns on keyword arguments it does not know** (#4158, removed in 2031): it ignored them,
  also a misspelled `meshorder=2`; they are deprecated, warn and are counted as
  `library.FEMmodel.ImportMeshFromNGsolve.kwargs`. `FEMmodel.GetNodesOfNGsolveBoundary(mesh, name)` is deprecated
  (removed in 2031): the node sets of the boundaries, `GetNodeSet(name)` after `ImportMeshFromNGsolve` or
  `CreateNGsolveBoundaryNodeSets`, hold its nodes. `CreateNonlinearFEMObjectGenericODE2NGsolve` with `meshOrder=2`
  works: it made the mesh second order twice, which added nodes that no element uses, and the force failed at the
  first evaluation.
- **`ComputeHurtyCraigBamptonModes` without `computationMode` warns** (#4059): the default `computationMode=None`
  computes RBE2 interfaces as before and warns (`FEM.interfacesDefaultRBE2`, once per call) where an interface has no
  `'type'` of its own, as RBE2 makes each interface rigid and stiffens a free body or a body in soft seats, where RBE3
  or FlexibleIE fit; `computationMode=HCBstaticModeSelection.RBE2` keeps the results without the warning. The
  deprecated `FEMinterface` and `ComputeHurtyCraigBamptonModesNGsolve` stay RBE2 without a warning.
- **`ObjectFFRFreducedOrder` on Tait-Bryan angles moves correctly when its frame turns about more than one axis**
  (#4039): the quadratic velocity vector and its Jacobian contain the terms of $\dot{\mathbf{G}}\dot{\boldsymbol{\theta}}$ of the rotation parameters, which
  the description lists and the user functions `UFforceFFRFreducedOrder` have; a free rotor tilting while it spins
  was 0.25 m off the rigid body after 0.02 s. Results with Euler parameters, with the rotation vector of the Lie group
  nodes and with Tait-Bryan angles turning about $z$ only are unchanged.
- **`ObjectFFRF` on Tait-Bryan angles moves correctly when its frame turns about more than one axis** (#4045): the
  quadratic velocity vector and its Jacobian contain the terms of $\dot{\mathbf{G}}\dot{\boldsymbol{\theta}}$ of the
  rotation parameters, which the description lists; a free rotor of 115 mesh nodes tilting while it spins was 0.18 m
  off the rigid body after 0.02 s. `ObjectFFRFinterface.AddObjectFFRF` adds the frame on Euler parameters, whose
  results are unchanged; a frame node on Tait-Bryan angles is added by hand
  ([objectFFRFtaitBryanTest.py](../../python/TestModels/ffrf/objectFFRFtaitBryanTest.py)).
- **An item dictionary with a key that the item does not have is refused** (#4077): `mbs.AddNode`, `AddObject`,
  `AddMarker`, `AddLoad`, `AddSensor` and the `Modify...` functions raise an `exudyn.ExudynValueError` (a `ValueError`)
  that names the item type, the key and the closest names of the type, as the item classes of `exudyn.itemInterface`
  refuse an unknown keyword; before, the key was ignored, and a misspelled parameter kept its default. The keys of the
  item classes - the type key, `name`, the parameters, the visualization parameters `V...` - and the former names of
  the parameters are accepted
  ([itemDictionaryKeysTest.py](../../python/TestModels/system/itemDictionaryKeysTest.py)).
- **The eigenmodes of `exudyn.FEM` have a fixed sign** (#4079): `ComputeEigenmodes`,
  `ComputeEigenmodesWithBoundaryNodes` and the eigenmodes of `ComputeHurtyCraigBamptonModes` turn each mode so that its
  first entry of at least half the largest magnitude is positive; before, the sign came from the eigensolver and could
  differ between the dense and the sparse solver, the backends, versions and platforms, and with it every result built
  from modes in another basis than the body's (a stiffening matrix of a rotor moved by 1-2 percent). A mode may change
  its sign once, and so may the modal coordinates of a reduced body; the modes of a repeated eigenvalue can still turn
  within their space.
- **The static modes of RBE3 and FlexibleIE interfaces are scaled to the largest displacement magnitude 1** (#4157):
  `ComputeHurtyCraigBamptonModes` divided the static modes of an averaging interface by their largest positive
  displacement, so that a larger negative one gave a displacement above 1 - an interface of nodes uneven about its
  center in mm, whose unit rotations move nodes by more than 1 - and modes without positive displacements were left
  unscaled or turned. The modes keep their signs; where they are scaled differently, the modal coordinates of the
  reduced body scale with them, and the motion of the body is the same.
- **`ReadMatrixFromAnsysMMF` reads the header of the Matrix Market file** (#4160): a `general` file gives its entries as
  they are, a `symmetric` one, as Ansys writes it, its triangle and the mirrored off-diagonal entries, a
  `skew-symmetric` one those mirrored with the opposite sign, and a file without header line is read as symmetric;
  before, every file was mirrored, which added to every off-diagonal entry of a general file its transposed one. The array (dense) format
  is refused with a `ValueError` that names `FEMmodel.ReadMassMatrixFromMatrixMarket`, which reads it
  ([ansysMatrixMarketTest.py](../../python/TestModels/fem/ansysMatrixMarketTest.py)).
- **New mass or stiffness matrices of a `FEMmodel` clear what was computed from the former ones** (#4198):
  `ComputeMassAndStiffnessMatrices`, the readers of matrices and an assigned `fem.massMatrix` or `fem.stiffnessMatrix`
  (also `ScaleMassMatrix`, `ScaleStiffnessMatrix`, `AddElasticSupportAtNode`, `AddNodeMass`) clear `modeBasis`,
  `eigenValues`, `postProcessingModes`, the geometric and parametric stiffening and the hyper-reduction, which no
  longer belonged to the matrices; compute the modes after the matrices are final
  ([femParametricStiffeningTest.py](../../python/TestModels/fem/femParametricStiffeningTest.py)).
  `ComputeParametricStiffeningMatrices` with `basisFunction` keeps `eigenValues` of the stiffness matrix; before, they
  were those of the tangent stiffness of the largest speed (#4203).
- **The elements of an Ansys text export connect to the nodes of their numbers** (#4172): `FEMmodel.ReadElementsFromAnsys`
  finds the node numbers of the elements among those read by `ReadNodalCoordinatesFromAnsys` (stored in
  `metaData['nodeLabels']`), and `ReadElementsFromAnsysTxt` takes them as `nodeNumbers`; before, node number $n$ was
  the node at index $n-1$, while the nodes are sorted by their numbers, so that a node export whose numbers are not
  exactly 1 to $n$ connected the elements to wrong nodes. The same holds for the rows of the matrices,
  `FEMmodel.ReadMassMatrixFromAnsys` and `ReadStiffnessMatrixFromAnsys`, and `ReadMatrixDOFmappingVectorFromAnsysTxt`
  takes `nodeNumbers` (#4205). Exports numbered 1 to $n$ give the same mesh as before
  ([ansysTextMeshRotorTest.py](../../python/TestModels/fem/ansysTextMeshRotorTest.py)).
- **The argument `verbose` of `ReadNodalCoordinatesFromAnsysTxt` and `FEMmodel.ReadNodalCoordinatesFromAnsys` is
  deprecated** (#4173, removed in 2031): it has no effect; a call with it warns and is counted in
  `exudyn.diagnostics.deprecation`; leave it out.
- **The settings of the icon bar are `visualizationSettings.general.iconBar`, and the buttons, sliders and labels are
  in the images by default** (#4143, #4147): `general.iconBarScaling`, `iconBarFoldDistance`, `iconBarTimeout` and
  `iconBarStartTime` are `general.iconBar.scaling`, `foldDistance`, `timeout` and `startTime`, for all views; whether
  a view shows the bar stays `view0.window.showIconBar`. `general.iconBarAndControlsInImages` is split:
  `general.iconBar.showInImages` (default False) puts the icon bar into the saved images of the window,
  `interactive.controls.showInImages` (default True) the buttons, sliders and labels into the saved, recorded and
  raytraced images, which before had them only with the flag. The former names are removed in 2027; until then they
  forward with a `DeprecationWarning`, `general.iconBarAndControlsInImages` to `general.iconBar.showInImages`;
  `interactive.controls.showInImages = False` keeps the controls out of the images ({ref}`sec-gui-sec-iconbar`,
  {ref}`sec-gui-controls`).
- **`GeneralContact` between ANCFCable2D and circles with friction: the implicit solvers decide sliding or sticking
  per integration point, and `keepContactWhilePenetrating` acts** (#4207): generalized-alpha and `TrapezoidalIndex2`
  converge with a small `frictionProportionalZone`, e.g. 0.001 m/s, also where a circle starts to roll on the cable;
  before, a contact segment slid as a whole when one of its points did, so that the friction force of the point where
  the relative velocity passes zero reversed in every Newton iteration and the solvers stopped at the minimum step
  size. Results of the implicit solvers with friction differ slightly (in the 6th digit in the test). With
  `keepContactWhilePenetrating = True` a segment stays active as long as the cable and the circle penetrate, as with
  the explicit solvers, and the implicit results converge to the explicit ones with the step
  ({ref}`sec-overview-advanced-contact`,
  [generalContactImplicitFrictionTest.py](../../python/TestModels/contact/generalContactImplicitFrictionTest.py)).
- **`general.useBitmapText`, `openGL.advanced.textLineWidth` and `textLineSmooth` are deprecated and have no effect**
  (#4212, removed in 2028): the texts are always drawn from the bitmap font; the text of lines, which
  `useBitmapText = False` chose, is removed from both renderers. Setting them warns; leave them out.

### What is new to use

- **A new `SolutionViewer`** (#4345), a dialog of its own: a play bar with Play/Pause and single steps (also LEFT and
  RIGHT), a time typed to go to, increment (1 to 1000) and period (0.005 s to 60 s) on logarithmic scales of rounded
  values, a play range for playing and recording, the modes Loop, Once and Back and forth, and **Delete images**,
  also offered after **Make mp4**. The arguments are those of before; `runMode=2` opens it paused, as *Static* did.
  `InteractiveImages2Video` returns the path of the video written.
- **The settings dialog has fewer buttons** (#4346): **diff & store...** opens one window with the differences to
  the defaults, the changes since opening and the window positions, each with its store buttons; *store model view*
  is **store view**; the dialog is closed with ESCAPE or the close button of the window.
- **`ObjectConnectorHydraulicActuatorSimple`: `transitionPressureDifference`** (#4325, default 0.1 bar): below it
  the valve flow follows a cubic instead of the square root of the pressure difference, so that a cylinder stalled
  with an open valve converges; 0 gives the square root down to zero.
- **`ObjectConnectorHydraulicActuatorSimple`: single-acting and end stops** (#4341, #4342): `chamberCrossSection1 = 0`
  (now the default) is a single-acting cylinder, whose rod side gives no force. `limitStopsStiffness > 0` adds end
  stops at the stroke 0 and `strokeLength`, with `limitStopsDamping` and the impact models of the contacts
  (`impactModel`, `restitutionCoefficient`, `minimumImpactVelocity`); their state is in a `NodeGenericData`, the second
  node of `nodeNumbers`, switched after the Newton iterations, with the step to a switch recommended
  ([hydraulicActuatorEndStopsTest.py](../../python/TestModels/connectors/hydraulicActuatorEndStopsTest.py)). A chamber
  volume that is zero or negative with `useChamberVolumeChange` raises an error.
- **`OutputVariableType.Pressure` and `Flow`** (#4340): the pressures $[p_0, p_1]$ of the two chambers and the flows
  through the two valves of `ObjectConnectorHydraulicActuatorSimple`, the largest pressure and the side flow of
  `ObjectJournalBearing`.
- **CAD geometry: `exudyn.geometry`** (#4279-#4285, #4288-#4291, #4300-#4302), see {ref}`sec-geometry`: parts read from STEP (IGES, BREP) or
  built in a script (`Box`, `Cylinder`, `Sphere`, `Cone`, `Torus`, `ExtrudePolygon`, `RevolvePolygon`, booleans,
  `Fillet`, `Chamfer`, `Move`, `Rotate`), with a table of their solids, faces and edges (surface and curve types,
  normals, axes, radii), queries that select and name them (`geo.Faces(surfaceType='cylinder', radius=0.006).Expect(2)`),
  `Describe` and `Summary`, the parts of STEP assemblies with their product names and placements (`Parts`),
  assemblies built in a script (`Assembly`), the touching faces of their parts with a suggested coupling
  (`ContactPairs`: tie, revolute, spherical; switches such as `couplings='machine'` for shafts in bearings drawn
  as one solid and screws in clearance holes) and the multibody model of an assembly with a rigid body per group of
  tied parts and joints from the pairs (`CreateMultibodyModel`), exact
  mass properties, `RigidBodyParameters` for `mbs.CreateRigidBody`, `GraphicsData` with
  the normals of the exact surface, `SaveSTEP` and `ToDict` with the names; `GeometryViewer` shows the parts with a
  Qt dialog (PySide6, PyQt6 or PyQt5; its font scaled by `dialogs.fontScaling`): a tree of the parts with their
  faces (show, transparent - the default - and color per part, passed to its faces, and per face, several rows at once; names, explosion view by part or by face, the view options), body type and
  material per part (the standard materials of `exudyn.materials` and those added by `AddMaterial`, in a subdialog),
  the options of a flexible part in a subdialog (modes, mesh size, element order), names and FEM roles of faces (RBE2, RBE3, FlexibleIE, fixed, load), a face picked by a double
  click in the render window selecting its row, and the couplings of the pairs by part pair; what is chosen is a
  `ModelDescription`, saved as JSON beside the script, printed as script lines and taken by
  `CreateMultibodyModel(description=...)`; `FaceRoles` gives the roles as script lines, `RenderImage`
  raytraces the parts without a window. Every function is in meters; the shapes of netgen.occ are kept in millimeters,
  for which its tolerances are made. The chapter goes by task, with complete examples and rules for scripts written
  by people and AI tools. It needs
  netgen.occ (`pip install netgen-mesher`). The test models of it are in the new folder `python/TestModels/geometry`.
- **The journal bearing for teaching and machines** (#4115-#4118, #4128): `ObjectJournalBearing` (the changes of its
  results under *What can break a script*) has
  - *Mixed friction*: the asperities of journal and bearing touch where the smallest film thickness is below
    `transitionGap` (default 0, the contact beyond the clearance), with the contact law of the contact primitives
    (`contactStiffness`, `contactDamping`, `contactStiffnessExponent`) and the regularized Coulomb friction
    (`dynamicFriction`, `frictionProportionalZone`) at the sliding velocity of the journal surface, its force and its
    torque on both markers. The load is shared between the film and the asperities, so that a run-up gives the
    Stribeck curve without a Stribeck function. A journal sliding on the asperities climbs the bore against the
    direction of rotation only to the attitude angle arctan(`dynamicFriction`), 4.6° for 0.08, while the film moves it
    the other way; the item page says what to expect (#4152)
    ([journalBearingMixedFrictionTest.py](../../python/TestModels/connectors/journalBearingMixedFrictionTest.py)).
  - *A temperature*: `viscosityTemperature` [A, B, C] gives the viscosity of Vogel at the `temperature` [K], or at the
    coordinate of an optional `temperatureNode` (a `NodeGenericODE1`) with the lumped thermal model of the bearing -
    `heatCapacity`, `heatTransfer`, `ambientTemperature`, `oilInletTemperature`, `oilDensity`, `oilHeatCapacity`, the
    side flow of the short bearing carrying heat away; the output `Temperature`
    ([journalBearingTemperatureTest.py](../../python/TestModels/connectors/journalBearingTemperatureTest.py)).
  - *Its values*: the new `OutputVariableType.Info` gives the values special to an item, with default names of its
    components for the legends of PlotSensor and of the scopes, which `componentNames` of the sensor replaces; for the
    bearing the eccentricity ratio and its rate, the angular velocity and the wedge velocity, the attitude angle, the
    Sommerfeld number, the smallest film thickness, the angle of the largest pressure, the power loss, the normal
    force and the power loss of the asperities and the viscosity. Further outputs are `Pressure` (the largest
    pressure), `Flow` (the side flow), `DisplacementLocal`, `ForceLocal` (the radial and the tangential force) and `Torque`
    ([journalBearingTorqueTest.py](../../python/TestModels/connectors/journalBearingTorqueTest.py)).
  - *A drawing in 3D*: `visualizationSettings.connectors.journalBearings` draws the clearance and the eccentricity
    magnified (`gapMagnification`), the oil film as a ring colored by the pressure and white where it is cavitated
    (`showFilm`), and the pressure as a hill outside the bearing (`showPressure`, `pressureScale`, `pressureTiling`), in
    the colors and the range of `contour` - automatic per bearing, or `minValue` to `maxValue` without `automaticRange`
    (#4146) - with the color bar of the pressure; seen
    along the axis, a short bearing shows the section of the film with the profile of its pressure. The film, its white
    part included, and the hill have the opacity `alphaTransparency`, and `surfaceGap` keeps them apart from the
    surfaces of the drawn tube, which would flicker where they coincide (#4145). `showBasisJournal` and
    `showBasisBearing` draw the bases of the drawn journal and of the bearing at their drawn centers, of the length
    `basisSize` (#4153). The defaults draw as before; the body graphics and the node basis of the journal stay at its
    real position
    ([journalBearingDrawingTest.py](../../python/TestModels/connectors/journalBearingDrawingTest.py)).

  `exudyn.machines` computes the steady closed forms - `SommerfeldNumber`, `EccentricityFromSommerfeld`,
  `AttitudeAngle` (short, long, Gümbel) - and `JournalBearingState` collects the state of a bearing with the pressure
  over the circumference, which `exudyn.cUtilities.JournalBearingPressure` computes with the function of the item;
  `VogelParameters` gives A, B, C of an oil from its kinematic viscosities at 40 °C and 100 °C (Ubbelohde-Walther,
  ASTM D341), `WaltherViscosity` and `VogelViscosity` evaluate them. The demo
  [journalBearingDemo.py](../../python/Examples/demos/journalBearingDemo.py) runs a journal bearing in the render
  window: sliders for the speed and the load, a run-up, an extra damper, the pressure hill on and off; the bearing
  drawn with the gap magnified, the film and the pressure; the scopes show the locus of the journal center against
  Gümbel's half circle and the short and the long bearing, the eccentricity ratio over the Sommerfeld number and the
  attitude angle, or the Stribeck curve. In `demos/contactPrimitivesShowcase.py` the rotor in the journal bearing is
  driven by a torque equal to the friction torque of the film, so that it keeps its speed.
- **Item handles and parameter IDs** (#3878): the index that the system returns - from `mbs.Add...`, the
  `mbs.Create...` functions, `mbs.Get...Number` and the parameters holding indices - gives access to its item:
  `oMass.mass = 2`, `oSpring.markerNumbers[1].bodyNumber`, `oSpring.visualization.show = False`, `oMass.typeName`,
  `dict(oMass)`, `oMass.GetItemDict()`, `oMass.GetOutputBody(...)`, `sensor.GetValues()`, `sensor.GetStoredData()`. It is still the
  number of the item; an index made by the user (`exu.ObjectIndex(3)`) is a number only, and the handles of a reset
  system raise an error. `mbs.Get/Set...Parameter` take the parameter by its name or by its ID,
  `ObjectMassPoint.parameterIDs.mass` of `exudyn.itemInterface`, which saves the search of the name
  ({ref}`sec-itemindex`, [itemHandlesTest.py](../../python/TestModels/system/itemHandlesTest.py)).
- **Material handles** (#3883): the index of a material is a handle as well, `mSteel.youngsModulus = 2e11`,
  `mSteel.damping.beta = 2e-4`, `dict(mSteel)`; `Get/SetMaterialParameter` take a path or its ID,
  `MaterialSolidBasic.parameterIDs.damping.beta` ({ref}`sec-materialhandles`). `'materialType'` is no parameter path
  any more, as `'objectType'` is none of an object.
- **`==` of two indices** (#3885) compares their numbers and systems, `oMass == mbs.GetObjectNumber('mass')`, and an
  index with an `int` by its number; it compared the identity of the index objects before. A comparison with an index
  of another kind, a float or a string raises a `TypeError` ({ref}`sec-itemindex`).
- **createInfo** (#3882): the handle that a `mbs.Create...` function returns gives the items it added besides its main
  item, `oBody.createInfo.loadNumber`, `oJoint.createInfo['markerNumber0']` ({ref}`sec-createinfo`). The contact
  Create functions name the contact by `name`, as the joints, so that `mbs.GetObjectNumber(name)` finds it.
- **Five demos in `python/Examples/demos`** (#3843), each a larger model that combines new features with established
  ones and prints the quantity it checks: `hydraulicTipper.py` (a hydraulic cylinder tips crates, convex polytopes
  with friction, into a pit), `marbleSpiral.py` (marbles on a spiral of curves of `curves.CurveBuilder` drop into a
  bowl of a sphere patch), `robotsDrawing.py` (two UR5 robots draw a figure with static and with dynamic
  compensation), `ballOnRubberMat.py` (a ball rolls over a Neo-Hooke mat of `ObjectSolidFEM`, the contact
  distributed by `ObjectContactSurfaceSurface`) and `flexibleBoomNGsolve.py` (a crane boom meshed by NGsolve, reduced
  by Hurty-Craig-Bampton modes, lifted by a hydraulic cylinder with a swinging payload).
- **A report per processor and platform of the performance tests of the Exudyn paper** (#4292): `paperReport.py` in
  `python/Examples/publications/MSD2024Gerstmayr` writes the multithreaded performance of a run of `runAll.py` as a
  page of {ref}`sec-overview-basics-performancereports`, the first one of 1.13 on a Ryzen 9 9950X under Windows;
  `runAll.py --module fast` runs every model with the fast module.
- **A renderer diagnosis by CTRL+F2** (#4295, #4296): the status line shows the renderer and its graphics device,
  the frames and graphics updates per second with their times and the triangles, lines, texts and instances drawn
  ({ref}`sec-gui-rendererdiagnosis`); `SC.renderer.GetDiagnosis()` gives them as a dictionary, the counts also without
  a window. The keyboard input of {ref}`sec-graphicsvisualization` lists the function keys macOS takes and how to reach their functions there (the icon bar).
  The diagnosis is the visualization setting `window.showRendererDiagnosis` of each view (#4304), set also from a
  script, the settings dialog or a stored configuration; CTRL+F2 switches it for its view.
- New demo `demos/gearboxFlexibleFromCAD.py`: a two-stage gearbox from a STEP assembly with stepped shafts and wheels
  with hub, web and rim as reduced flexible bodies chosen in the GeometryViewer, the motor on a speed profile, a load
  torque profile at the output, the twist of the shafts as contour and against the torsion of a stepped bar; the tooth
  forces act on the axes of the gears, bend the shafts and load the bearings, compared with a stepped beam and the
  statics.
- New demo `demos/excavatorFromCAD.py`: a compact excavator from a STEP assembly - upper carriage, boom, stick,
  bucket with its linkage and three hydraulic cylinders of barrel and rod - whose pins become revolute joints by the
  model description; the planar loops are closed without redundant constraints and the hydraulic actuators follow a
  digging cycle with a soil force on the cutting edge.
- New demo `demos/driveTrainFromCAD.py`: a drive train from a STEP assembly, with the body types (rigid, ground, ffrf,
  fem) and the faces chosen in the GeometryViewer and kept in a JSON description; `CreateMultibodyModel` gives the
  faces with a role a marker also on rigid bodies and the ground (`body['markers']`, `model['ground']['markers']`), so
  loads on face names hold for every body type, draws each part in its color, and ignores `nModes` on a 'fem' part
  (#4293).
- **Flexible bodies from CAD geometry** (#4303): a part of the body type `'ffrf'` or `'fem'` in a `ModelDescription`
  becomes a reduced FFRF body or an `ObjectSolidFEM` in `CreateMultibodyModel`, meshed by netgen
  (`FEMmodel.MeshFromGeometry`, with node and surface sets by face name), its faces with a role and its joint faces
  the interfaces with markers for the joints; a reduced body carries the stress modes of its modes for the contour
  of its stresses.
- `ModelDescription.Save` stores the source of the geometry relative to the JSON file, and `ModelDescription.Load(file)`
  without a geometry reads the geometry from there.
- `CreateMultibodyModel` draws the faces in the colors set in the `ModelDescription`, also on the mesh of flexible bodies.
- `Geometry.Fillet` and `Chamfer` refuse only roundings of two selected edges that would meet on a face (the case that
  crashes OpenCASCADE); a rounding that OpenCASCADE cannot make raises a ValueError.
- `FEMmodel.MeshFromGeometry` checks the Tet10 after the second order: an element that netgen's mid nodes on a curved
  face invert (thin shoulders of stepped shafts) gets straight edges, with the warning `FEM.meshElementsStraightened`
  naming the solids; an element still invalid raises a ValueError naming them.
  `FEMmodel.ImportMeshFromNGsolve` with `meshOrder=2` does the same in the NGsolve mesh, naming the materials.
- **The point of a selection** (#4301): `SC.renderer.GetSelectionPosition()` gives the point in global coordinates
  on the surface of the item selected in the render window, under the mouse; exact in the modern renderer.
- **Help in the dialogs** (#4300): the settings dialog, `AnimateModes` and `SolutionViewer` have a '?' button that
  explains them. `exudyn.misc.qtCompat` gives the Qt binding in use - PySide6, PyQt6 or PyQt5, the one already
  imported first - for dialogs on Qt.
- **The forces on bodies and in the joints of a kinematic tree by sensors** (#1989): with the output `Force`, a `SensorBody` on
  `ObjectMassPoint`, `ObjectMassPoint2D`, `ObjectMass1D`, `ObjectRigidBody` or `ObjectRigidBody2D` gives the force that
  acts on the body, from the connectors, the constraints (their reaction forces), the loads and a `GeneralContact`
  acting on its coordinates, selected by `forceSources`; of a rigid body also `Torque` about its reference point, and
  `ForceLocal`, `TorqueLocal` in its frame, the same for the reference frame of `ObjectFFRF` and
  `ObjectFFRFreducedOrder`; the new output variable `ForceCoordinates` is the vector of the generalized forces on all
  coordinates of these bodies and of every superelement; computed only when the sensor is evaluated.
  `SensorKinematicTree` gives with `Force`, `Torque`, `ForceLocal` and `TorqueLocal` the force and torque on a link of
  `ObjectKinematicTree`: by default (`jointReaction=True`) what its parent transmits through the joint, as a force sensor
  in the joint measures it, else the external force of the loads, connectors and constraints on its markers, its
  `linkForces`, `linkTorques` and weight. An overview is in {ref}`sec-overview-sensors-forces`;
  `Examples/robotics/serialRobotJointForces.py` measures the drive torques and the bearing loads of a serial robot.
- **A fastmath module for a build from the sources** (#3845): `EXUDYN_COMPILE_EXUDYN_FASTMATH=1` (`setup.py
  --fastmath`, `exudev build --fastmath`) builds `exudynCPPfastmath`, the fast module with fast floating point and the
  math functions of the C++ library, loaded with `EXUDYN_MODULE=fastmath`; its results differ from the other modules
  and have to be checked by the user ({ref}`sec-overview-basics-speedup`). The implicit solvers stop at nan values in it
  as in the other modules (#3848).
- **A fast module on macOS for a build from the sources** (#3813): `EXUDYN_COMPILE_EXUDYN_FAST=1` (`setup.py --fast`,
  `exudev build --fast`) builds `exudynCPPfast` on macOS as well, without range checks and without vector extensions;
  it gives the same results as the regular module and is about 1.25 times faster on Apple silicon. The macOS wheels do
  not contain it.
- **Modified Newton in the local frame** (#2110): `newton.modifiedNewtonInLocalFrame = True` (of
  `simulationSettings.timeIntegration` or `staticSolver`) keeps the Jacobian of the modified Newton turned with the
  nodes, so that a rotating structure - a spinning or tumbling chain, a robot, a flexible pendulum - needs far fewer
  Jacobians and somewhat fewer iterations: 0.25 -> 0.006 Jacobians per step for a redundant robot spinning at 5
  rev/s, 0.67 -> 0.005 for an ANCF pendulum over the top. The frames come from the rigid-body nodes, the ANCF slope
  nodes, the point nodes of `ObjectSolidFEM` (the rotation of the elements at the node; 500 -> 1 Jacobians for a
  spinning Hex8 bar, also when held by a joint, #4297) and the global vector equations of ObjectJointRevoluteZ,
  ObjectJointSpherical, ObjectJointGeneric and ObjectJointRevolute2D, and of ObjectJointCurve and ObjectJointCurve2D,
  whose mass point turns with the frame of the curve (a point along a helix: 1723 -> 7 Jacobians in 2000 steps); beams, plates and spring-dampers keep the gain,
  a part of the Jacobian fixed in space while it is small against the mass (#4298); {ref}`sec-solver-newton-iteration`
  lists the items it acts on. It acts where modified Newton is used (`useModifiedNewton`); with
  `maxModifiedNewtonIterations = 6` it needs fewer iterations ({ref}`sec-solver-newton-iteration`, item 6, with
  the timings). The implicit Runge-Kutta solvers use it as well (#4266): the stage Jacobian is kept over the steps and
  turned, also when the automatic step size changes the step, 1000 -> 15 Jacobians for a spinning robot with `Radau5`
  at a constant step, 1009 -> 47 for a spinning chain with automatic step size, 1.5 to 3 times faster on rotating
  models ({ref}`sec-solver-irk-newton`). Their modified Newton computes the stage Jacobian again when the
  residual grows within a step, which made the step fail before (#4271). It is the default (#4305); the nodes of
  rolling discs and journal bearings keep the fixed frame; `False` gives the previous behaviour, the results move
  within the Newton tolerance.
- **Sensors that measure a rotation over several turns** (#3824): the output variable
  `exu.OutputVariableType.RotationVector` of `SensorNode`, `SensorObject` (a joint: the rotation of its frame J1
  relative to J0), `SensorBody`, `SensorKinematicTree` and `SensorMarker` is the rotation vector of the item,
  continued from the last stored row, so that a joint or a body is followed over several turns; it needs
  `storeInternal=True`, and the item must turn less than half a turn between two writes. `mbs.SetSensorStoredData`
  sets or appends a row of the stored data, e.g. the start of a joint after two turns, also through the sensor index,
  `sensor.SetStoredData(index, row)` (#3902). How to measure, drive and
  control the rotation of a joint over several turns, with `MarkerBodiesRelativeRotationCoordinate` and
  `ObjectConnectorTorsionalSpringDamper` with a data node: {ref}`sec-joint-rotations`
  ([sensorRotationVectorTest.py](../../python/TestModels/system/sensorRotationVectorTest.py)).
- **The eigenvalues of a steady motion** (#3811): `mbs.ComputeLinearizedMotion` linearizes about the motion of the
  initial state, e.g. a vehicle or a bicycle at constant speed, also with constraints on velocity level, and leaves
  out the cyclic coordinates and the neighbouring steady motions, see {ref}`sec-solver-linearizedmotion`
  ([bicycleLinearizationTest.py](../../python/TestModels/analysis/bicycleLinearizationTest.py)). It decides the ranks on the
  matrices scaled by blocks, so that a stiff system, e.g. a reduced flexible body, keeps its constraints, and it leaves
  out the multipliers that act on no coordinate, e.g. that of a free axis of a joint (#3937).
- **A single click selects** with `visualizationSettings.interactive.advanced.selectionDoubleClick = False` (#3812).
- **`MarkerSuperElementInterface` on `ObjectGenericODE2`** (#3827), as on `ObjectSolidFEM` with `rotationMode` BestFit:
  linear FE bodies are joined by `ObjectJointInterface` and `ObjectConnectorInterfaceSpringDamper`.
- **Smooth surfaces over a triangle mesh** (#3831): `surfaces.SmoothTriangleMesh(points, triangles, normals=None)`
  gives a Gregory triangle per triangle, through the points with the normals there and tangent plane continuous across
  the edges, for `MarkerRigidSurface`: a ball on a meshed body no longer feels the edges of the faces, see
  {ref}`sec-theory-surfaces`. One triangle: `surfaces.GregoryTrianglePatch`, patch type 5 of
  `exudyn.cUtilities.Surface`. On a deformable mesh: `MarkerSuperElementSurface(patchType=1)`, the smooth triangles
  over the faces with the normals at the mesh nodes from the current positions (#3832). The normals of
  `surfaces.TriangleMeshNormals` are weighted by the angles of the triangles at a point.
- **Line and area contacts with surfaces** (#3833, #3834): `ObjectContactCurveSurface` puts a tube along a curve marker
  against a surface marker - a rope over a sheave, a cable on a drum, a beam on a meshed floor -, and
  `ObjectContactSurfaceSurface` the points of the patches of one surface marker against another - a body resting or
  sliding on a surface, also on the faces of a solid. Both integrate the contact by Gauss points, each with its own
  patch of the surface, with the law and the friction of the primitive contacts, see {ref}`sec-theory-surfaces`
  ([contactCurveSurfaceTest.py](../../python/TestModels/contact/contactCurveSurfaceTest.py),
  [contactSurfaceSurfaceTest.py](../../python/TestModels/contact/contactSurfaceSurfaceTest.py)). The search of the closest
  patch over a surface stops at the boxes beyond the closest point found.
- **The surface contacts slide across the edges of the patches** (#3835): the closest point of
  `ObjectContactSphereSurface`, `ObjectContactCurveSurface` and `ObjectContactSurfaceSurface` continues onto the
  neighbouring patch across an edge also during the Newton iteration of a step, instead of only after the step: a ball
  on a smooth mesh with large steps has no force peaks at the edges, and the results with large steps change a little.
  The search over the patches after a step reaches twice the contact radius, and a rope over a meshed drum is about
  three times faster. `mbs.GetMarkerSurfaceOutput` returns the `neighbours` of a patch.
- **Named sets and materials of a `FEMmodel`** (#3930): `AddNodeSet`, `AddElementSet` and `AddSurfaceSet` (element
  faces as `[element, face]`, the form of `GetSolidElementFaces`), `GetNodeSet`, `GetElementSet`,
  `GetSurfaceSet`, and `CombineSets` for their union, intersection or difference; the surface sets are saved with the
  file. `SetMaterial(material, elementSet)` stores the material of the mesh or of an element set in `metaData`, and
  `ComputeMassAndStiffnessMatrices()` and `CreateSolidFEM(mbs, fem)` take it when they are given none.
  `SetMaterial(..., color=...)` gives the material a color: the bodies of a mesh of several materials draw each face
  in the color of its material (`faceColors` of `ObjectFFRFreducedOrder`, `ObjectFFRF`, `ObjectGenericODE2` and
  `ObjectSolidFEM`, from `FEMmodel.GetSurfaceFaceColors`), and `CreateSolidFEM` without `color` takes the color of
  the material of its element set (#4027).
  `CMSObjectComputeNorm` also takes an `ObjectSolidFEM`. `mbs.CreateFFRFReducedOrderObject` adds markers for the
  boundary node sets only, so that further node sets no longer mix up the names of its markers
  ([femModelSetsTest.py](../../python/TestModels/fem/femModelSetsTest.py)).
- **Faster node selection** (#3932): `GetNodesInPlane`, `GetNodesInBox`, `GetNodesOnCylinder`, `GetNodesOnLine`,
  `GetNodesOnCircle`, `GetNodeAtPoint` and `GetNodeWeightsFromSurfaceAreas` of a `FEMmodel` compute for all nodes at
  once - on 10^6 nodes a plane in 0.02 s instead of 1.5 s -, with the same nodes and weights;
  `GetNodesOnLine` takes its `tolerance`, which it ignored. `GetSolidElementFaceNodes` computes all faces at once as
  well (#4013), on 10^4 faces 30 times faster, with the same rows.
- **Rotordynamics and modal tools in `exudyn.analysis`** (#3936): `ComputeCampbellDiagram` gives the eigenfrequencies,
  damping ratios and whirl directions of a rotor modelled in an `mbs` over its speed, the modes tracked across
  crossings; `ComputeCriticalSpeeds` finds where they cross the order lines and `ComputeStabilityThreshold` the speed
  where the steady rotation becomes unstable, e.g. by internal damping; `exudyn.plot.PlotCampbellDiagram` draws the
  diagram ([rotordynamicsTest.py](../../python/TestModels/analysis/rotordynamicsTest.py)). `exudyn.analysis.modal` has
  `ComputeMAC`, `ComputeModalMasses` (participation factors, effective masses), `CheckMassOrthogonality`,
  `ComputeModalDampingMatrix` and `TrackModes`. Both modules need SciPy. `mbs.ComputeLinearizedMotion` returns the
  eigenvectors with `computeEigenvectors=True`.
- **Hurty-Craig-Bampton modes with large RBE3 and FlexibleIE interfaces** (#3934): the constraints of the interfaces
  are sparse, and one solve of the stiffness with them gives the static modes and the eigenmodes, without the dense
  null space of each interface - an interface of 441 nodes takes 0.3 s and 10 MB instead of 6.7 s and 1 GB, one of
  5041 nodes 9.4 s, where the earlier code ran out of memory from about 1500 nodes. The eigenvalues are those of
  before to 1e-12; the static modes fulfill their interface conditions to 1e-15 instead of 1e-8, which moves results
  in about the 9th digit. RBE2 gives the same eigenmodes as before. `ComputeEigenmodesWithBoundaryNodes` takes
  `useSparseSolver=True`, its default, which it refused, prints nothing and stores the eigenvalues of its modes (#3931).
- **Stress and strain modes in C++** (#3939): `FEMmodel.ComputePostProcessingModes` computes with the element
  formulas of `ObjectSolidFEM`, parallel over the modes, through `exudyn.cFEM.MeshNodalOutputs`, which gives
  the nodal strains or stresses of any displacement fields of a tetrahedral mesh; `material=None` (the new default)
  takes the materials stored per element set, a dict `{elementSet: material}` gives them per element set (#4269), and `numberOfThreads=0` (the new default) all cores, on threads instead
  of a multiprocessing pool, so the `if __name__ == '__main__'` guard is no longer needed. The values agree with the
  earlier Python code to 1e-15 ([postProcessingModesTest.py](../../python/TestModels/ffrf/postProcessingModesTest.py)).
- **NGsolve as a backend of the FEMmodel functions** (#3988): `ComputeEigenmodes`, `ComputeHurtyCraigBamptonModes` and
  `ComputePostProcessingModes` take `backend='native'` (default) or `backend='ngsolve'`, so that a script switches to
  NGsolve without changing the function. The eigenmodes and Hurty-Craig-Bampton modes then factorize with the sparse
  Cholesky factorization of NGsolve - for every interface type (RBE2, RBE3, FlexibleIE, PolynomialIE, mixed, ties) and
  for any mesh, 4 to 5 times faster on 70000 coordinates, the same modes as `'native'`; the stress and strain modes are
  set in the space of a mesh of `ImportMeshFromNGsolve`, equal to those of the C++ code to rounding.
  `ImportMeshFromNGsolve` stores its materials per element set (`GetMaterial`), so that `material=None` serves both
  backends and `ComputeMassAndStiffnessMatrices`; several regions of one material are one element set; the same NGsolve mesh can be imported
  again with `meshOrder=2`, which made it second order a second time (#4267). `ComputeEigenmodesNGsolve`, `ComputeHurtyCraigBamptonModesNGsolve`
  and `ComputePostProcessingModesNGsolve` call the backend: the eigenmodes are converged by ARPACK instead of 40
  iterations of PINVIT from a random start (on a coarse mesh 8 percent off, and different in every run),
  the Hurty-Craig-Bampton modes are those of `ComputeHurtyCraigBamptonModes` with RBE2, and `bfM`, `bfK` and
  `maxEigensolveIterations` are no longer used ([NGsolveBackendTest.py](../../python/TestModels/fem/NGsolveBackendTest.py)).
- **Modal tools of the FEMmodel** (#3941): `ComputeModalMasses` (effective masses for the rigid-body directions of
  `GetRigidBodyDirections`), `CheckMassOrthogonality`, `ComputeMAC` and `CheckStaticResponse`, the static response of
  the modes against the full mesh; `dampingRatios` of `AddObjectFFRFreducedOrder` and
  `mbs.CreateFFRFReducedOrderObject` give each mode of the reduced body its damping ratio exactly, correcting the
  Rayleigh damping of `massProportionalDamping` and `stiffnessProportionalDamping` (#3958) - by default in the
  free-free modes of the body (`dampingModes='freeFree'`, #3972), with `dampingModes='reduced'` in the eigenmodes of
  the reduced matrices, for Hurty-Craig-Bampton modes those of the body held at its first interface; a mode with
  `None` keeps the Rayleigh damping. `exudyn.analysis.ComputeModalDampingMatrix` takes `massProportionalDamping` and
  `stiffnessProportionalDamping` for this, see {ref}`sec-theory-cms-modaltools`
  ([femModalToolsTest.py](../../python/TestModels/fem/femModalToolsTest.py),
  [modalDampingTest.py](../../python/TestModels/ffrf/modalDampingTest.py)).
- **Measured damping of the free body on reduced bodies** (#3964): `FEMmodel.ComputeFreeFreeDampingRatios` pairs
  damping ratios measured on the free body with the free-free modes of the reduced body - its rigid-body motions with
  the modes of the basis, e.g. Hurty-Craig-Bampton modes - by the frequency or by the MAC of measured mode shapes
  (`exudyn.analysis.PairModes`), gives the table of computed against measured frequencies and warns above the accurate
  range of the basis - for a basis of static modes only, estimated from the residuals of the free-free modes in the
  full matrices, which it returns as `'residuals'` (#3972), up to the frequency error `accuracyTolerance`, 5 percent by
  default (#3983); `dampingModes='freeFree'`, the default of
  `AddObjectFFRFreducedOrder` and `mbs.CreateFFRFReducedOrderObject`, applies them to the free-free modes, the Rayleigh
  ratio to the others, see {ref}`sec-theory-cms-modaltools`
  ([freeFreeDampingTest.py](../../python/TestModels/ffrf/freeFreeDampingTest.py)).
- **Inertia relief and free-interface modes in the mean-axis frame** (#3987): `FEMmodel.ComputeInertiaReliefModes`
  gives the static deformation of the free body under load vectors, balanced by the inertia of its rigid body motion,
  e.g. of a centrifugal field; `ComputeFreeInterfaceModes` the free-interface bases of Herting and Rubin, the
  free-free eigenmodes and the residual modes of RBE3 or FlexibleIE interfaces, for a reduced body whose frame is not
  attached to an interface; `CheckMeanAxisConditions` checks the mean-axis conditions of any modes, see
  {ref}`sec-theory-cms-referenceconditions`
  ([freeInterfaceModesTest.py](../../python/TestModels/ffrf/freeInterfaceModesTest.py)).
- **The frame of Hurty-Craig-Bampton modes** (#3971): `frame` of `FEMmodel.ComputeHurtyCraigBamptonModes`, a
  `HCBframe` or its name, chooses the frame of the reduced body: `firstInterface` (the default) attached to the first
  interface, `meanAxis` the same modes without their rigid body part, which fulfill the mean-axis conditions and give
  the same linear results, or `none` with the rigid body motion in the modes. `excludeRigidBodyMotion`, deprecated,
  gives `firstInterface` (True) and `none` (False); results of existing models are unchanged.
- **Campbell diagram of a FEMmodel** (#3941, #3942): `FEMmodel.ComputeCampbellDiagram` computes through
  `exudyn.analysis.ComputeCampbellDiagramFromMatrices` (also with whirl, damping ratios and mode tracking, for any
  matrices M, K, G) and takes `trackModes`; it gives one frequency per eigenvalue pair without the zero ones of rigid
  body motions - the distinct values were listed before, rigid body modes included, so equal frequencies were merged
  and the rows differed in length - and its sparse solver converges for a free mesh at speed 0. Its equations are
  those of the frame turning with the mesh, with the spin softening (#4011); `useCorotationalFrame=False`, the default,
  maps them to the fixed frame by the circumferential harmonic of each mode (`FEMmodel.GetCircumferentialHarmonics`),
  for meshes of revolution, so that the free translations normal to the axis no longer whirl at the speed, and
  `useCorotationalFrame=True` gives the frequencies of the turning frame. `ComputeCampbellDiagramFromMatrices` takes a
  stiffness that grows with the square of the speed, `speedSquaredStiffnessMatrix`.
- **Geometric stiffening of reduced bodies** (#4029): `FEMmodel.GetInertiaLoadVectors` gives the nodal loads of the
  unit inertia loads of a moving frame, and `ComputeGeometricStiffeningMatrices` the stiffness of their prestress
  projected on the mode basis, for all element types, stored in `geometricStiffening`; the Hurty-Craig-Bampton basis
  keeps its frame and its interface nodes in `modeBasis`, which the support follows.
  `ComputeStaticResponseModes` adds the static responses of loads with nodes clamped, e.g. the stretch of a blade;
  [ffrfGeometricStiffeningTest.py](../../python/TestModels/ffrf/ffrfGeometricStiffeningTest.py) shows the stiffening
  of a spinning beam and a rotor in the simulation (#4032).
- **Bodies in a moving frame** (#4033): the field `FrameMotion` of `LoadDistributed` gives the inertia forces of a
  solid described in a moving frame - the acceleration of a point of the frame, the Euler, the centrifugal and the
  Coriolis force - with their analytic derivatives by the position and the velocity, the gyroscopic matrix of the
  Coriolis force included; a mesh of `ObjectSolidFEM` in the frame of a rotor or a blade gives the centrifugal
  prestress, the eigenvalues of the rotating structure with `ComputeODE2Eigenvalues(computeAtStaticEquilibrium=True,
  computeComplexEigenvalues=True)` and the motion during a spin-up
  ([solidFEMFrameMotionTest.py](../../python/TestModels/solids/solidFEMFrameMotionTest.py)).
- **The stiffness at a prestressed state** (#4036): `prestressState` of `FEMmodel.ComputeMassAndStiffnessMatrices`, the
  displacements of the mesh nodes, e.g. of a static solve, gives the tangent stiffness of the nonlinear kinematics at
  that state, with the geometric stiffness of its stress, for all element types; stored as `stiffnessMatrix`, so that
  the eigenmodes and the reduced bodies follow, e.g. the bending frequencies of a plate raised by a membrane tension
  ([femPrestressedStiffnessTest.py](../../python/TestModels/fem/femPrestressedStiffnessTest.py)).
- **Geometric stiffening in `ObjectFFRFreducedOrder`** (#4034): the new parameter `geometricStiffnessMatrices` (the
  six matrices of the products $\omega_i\omega_j$ of the angular velocity of the frame, $6m\times m$) adds the stress
  stiffening of the centrifugal prestress to the reduced body, with its analytic Jacobian;
  `mbs.CreateFFRFReducedOrderObject` and `ObjectFFRFreducedOrderInterface.AddObjectFFRFreducedOrder` take the
  matrices of `FEMmodel.ComputeGeometricStiffeningMatrices` with `geometricStiffening=True`. Empty, the default,
  leaves the body as before.
- **The Campbell diagram of a reduced body** (#4044): `FEMmodel.ComputeCampbellDiagram(reduced=True)` solves the
  equations of the turning frame projected on the mode basis, and `geometricStiffening=True` adds the geometric
  stiffening of the speed; it follows the full mesh with the tangent at its centrifugal state
  ([femReducedCampbellTest.py](../../python/TestModels/fem/femReducedCampbellTest.py)).
- **Which Hurty-Craig-Bampton interfaces for a free body** (#4047): the manual and `ComputeHurtyCraigBamptonModes`
  say what the basis converges to - with RBE3 interfaces the free mesh, with RBE2, the default, the mesh with rigid
  interfaces, on the coarse rotor of the test 2.8 percent stiff in the conical mode with any number of eigenmodes.
- **The Campbell diagram of a reduced rotor in the fixed frame** (#4009): `exudyn.analysis.ComputeCampbellDiagram`
  takes `rotatingFrameBody`, an `ObjectFFRFreducedOrder` of a mesh of revolution whose frame turns with the rotor,
  and maps each mode from the turning frame to the fixed frame by the circumferential harmonic of its mesh
  displacements, with the whirl of the fixed frame and the harmonics in the entry `'harmonics'`
  ([ffrfRotorCampbellTest.py](../../python/TestModels/analysis/ffrfRotorCampbellTest.py)).
- **The spin-up of a reduced body against the full mesh** (#4041): the beam of Kane, Ryan and Banerjee as
  `ObjectFFRFreducedOrder` with `geometricStiffnessMatrices` follows `ObjectSolidFEM` of the same mesh in the frame
  of the hub, with `LoadDistributed` of type `FrameMotion`, within 0.5 percent
  ([ffrfSpinUpSolidTest.py](../../python/TestModels/ffrf/ffrfSpinUpSolidTest.py)).
- **The element formulas of a mesh without a system** (#4052): `exudyn.FEM.nonlinear.MeshEvaluator(fem, material)`
  gives the internal forces, the strain energy, the tangent stiffness and its directional derivative, the stresses at
  the integration points and the geometric stiffness of a given stress, and the element forces projected on a basis,
  of the elements of `ObjectSolidFEM` and `ObjectSolidElement` of all types at a displacement of the mesh nodes,
  geometrically nonlinear and elastic, in C++ (`exudyn.cFEM.MeshEvaluator`) and in parallel; the tangent of
  a mesh of 70000 coordinates 15 to 20 times faster than through a system of `CreateSolidFEM`
  ([femMeshEvaluatorTest.py](../../python/TestModels/fem/femMeshEvaluatorTest.py)).
- **Reduced bodies of a large centrifugal prestress** (#4053, #4054): `FEMmodel.ComputeParametricStiffeningMatrices`
  fits the reduced stiffness over the speed as a polynomial of `degree` in $p = (\Omega/\Omega_{\rm ref})^2$,
  $\bar{\Km}_0 + p\,\bar{\Km}_1 + \ldots + p^d\,\bar{\Km}_d$, and the static offset of the reduced elastic force, from
  the nonlinear static centrifugal states of the mesh and its tangents there, for soft or thin blades and disks; with
  `basisFunction` the basis joins the modes of the tangents of all speeds, and one speed gives the secant of Holzinger
  et al.; `ComputeCampbellDiagram(reduced=True, parametricStiffening=True)` takes the fit
  ([femParametricStiffeningTest.py](../../python/TestModels/fem/femParametricStiffeningTest.py)).
- **Parametric stiffening in `ObjectFFRFreducedOrder`** (#4054): the new parameters `parametricStiffnessMatrices`,
  `parametricStiffnessOffsets`, `parametricStiffnessReferenceSpeed` and `parametricStiffnessAxis` give the reduced
  body the fit of `ComputeParametricStiffeningMatrices`, the elastic force $\bar{\Km}(p)\,\qv - \fv(p)$ with $p$ of the
  spin about the body axis, with its analytic Jacobian; `mbs.CreateFFRFReducedOrderObject` and
  `ObjectFFRFreducedOrderInterface.AddObjectFFRFreducedOrder` take the fit with `parametricStiffening=True`. Empty,
  the default, leaves the body as before. The manual describes the effects of the geometric and the parametric
  stiffening and when to use which, section {ref}`sec-theory-cms-stiffening`
  ([ffrfParametricStiffeningRotorTest.py](../../python/TestModels/ffrf/ffrfParametricStiffeningRotorTest.py)).
- **The rotors of Holzinger et al. as examples** (#4041, #4078): the two-disk rotor, the rotor with a thick disk
  ([ffrfRotorWithDisks.py](../../python/Examples/ffrfRotorWithDisks.py)) and the three-bladed rotor with a damaged
  bearing ([ffrfBladedRotor.py](../../python/Examples/ffrfBladedRotor.py)) of the paper, on the Ansys meshes of the
  paper with the bearings, unbalances, sensors and reference speeds of its scripts: the reduced body with and without
  the secant stiffening against the full mesh in the frame turning with the speed, the eigenfrequencies, the time
  histories and the steady deflection over the speed as in the paper, compared with the results of the paper's
  scripts and Ansys data, computed with a newer Exudyn on the original files. The mesh of the two-disk rotor is in
  `TestModels/testData/ansys`, the other two in the repository CommonData_git beside Exudyn, without which the
  examples build a mesh of the same geometry
  ([ffrfRotorTwoDisksTest.py](../../python/TestModels/ffrf/ffrfRotorTwoDisksTest.py),
  [ansysTextMeshRotorTest.py](../../python/TestModels/fem/ansysTextMeshRotorTest.py)).
- **The transient of the full mesh of a rotor in the turning frame** (#4076): `ObjectSolidFEM` with
  `LoadDistributed` of type `FrameMotion` follows the same mesh turning in the fixed frame in time, when its angle
  about the axis is held by two opposite nodes; held by a single node fixed in the turning frame, the rotor is
  anisotropic and its transient grows above the rigid-body critical speeds, while its static solution is right. The
  rotor examples ffrfRotorWithDisks.py and ffrfBladedRotor.py hold it by two nodes, ffrfRotorWithDisks.py with the
  full mesh in the time histories
  ([solidFEMRotorTurningFrameTest.py](../../python/TestModels/solids/solidFEMRotorTurningFrameTest.py)).
- **A stiffened reduced body does not depend on the signs of its modes** (#4083): the geometric and the parametric
  stiffening matrices are computed in the basis of the body, which moves the same with its modes of any sign, to
  1e-13; stiffening matrices of another basis, even of a second eigensolution of the same mesh, change the motion by
  percents, which made the results of the scripts of Holzinger et al. depend on the eigensolver. The two-disk rotor of
  ffrfRotorWithDisks.py takes Young's modulus of the paper unscaled
  ([ffrfParametricStiffeningRotorTest.py](../../python/TestModels/ffrf/ffrfParametricStiffeningRotorTest.py)).
- **The tangents of a prestress by the MeshEvaluator** (#4055): `ComputeMassAndStiffnessMatrices(prestressState=...)`,
  `ComputeGeometricStiffeningMatrices` and `ComputeParametricStiffeningMatrices` take the tangent of the mesh, its
  derivative and the forces of the static states from `MeshEvaluator` instead of a system of `CreateSolidFEM`: the
  same results to round-off, the geometric stiffening matrices of a mesh of 12000 to 16000 coordinates 6 to 10 times
  faster; elastic materials only, as the evaluator.
- **The matrices of a mesh of several materials as in CreateSolidFEM** (#4056): `ComputeMassAndStiffnessMatrices`
  computes the matrices of `CreateSolidFEM` with the materials it stores, so that an element in several element sets
  has the material of the last set, as in `MeshEvaluator`, and is counted once - before it was added once per set -,
  and an element of no set is refused; `meanDilatation` gives the tangent of `prestressState` with the mean dilatation
  of `MaterialSolidMooneyRivlin`.
- **The solid elements on meshes in C++: `exudyn.cFEM`** ({ref}`sec-exudyn-cfem`, #4060): the shape functions of the
  solid elements and of their faces with their inverse maps (`ShapeFunctions`, `FaceShapeFunctions`, `LocalPosition`,
  `FaceClosestPoint`), the Jacobians of the elements (`MeshJacobians`), the nodal strains and stresses
  (`MeshNodalOutputs`) and the element formulas of a mesh (`MeshEvaluator`), without a system; `exudyn.FEM` computes
  with them.
- **The enriched basis of a geometrically nonlinear reduced body** (#4087): `FEMmodel.ComputeModalDerivatives` gives
  the static modal derivatives of the modes of the basis with its support (the interfaces clamped, or inertia relief),
  `ComputeNonlinearSnapshots` the nonlinear static states of the interfaces turned with their second-order rigid
  motion and of given loads, and `EnrichBasis` appends them to `modeBasis`, mass-orthonormal and with the existing
  columns unchanged (`exudyn.FEM.reducedNonlinear`). With the force of the mesh projected on the basis, the error of
  a cantilever at large deflection is 84 percent with six eigenmodes, 0.55 percent with the modal derivatives of four
  of them and 0.05 percent with the snapshots of three tip loads as well
  ([femEnrichedBasisTest.py](../../python/TestModels/fem/femEnrichedBasisTest.py)).
- **The hyper-reduced elastic force of a geometrically nonlinear reduced body** ({ref}`sec-theory-cms-hyperreduction`,
  #4089): `FEMmodel.TrainECSW` samples a few elements of the mesh with positive weights (ECSW) whose projected forces
  give the whole elastic force on the basis, trained by non-negative least squares on the nonlinear states of the
  application with the entries of the reduced linear stiffness, in blocks of elements under a memory limit, stored in
  `fem.hyperReduction`; `MeshEvaluator.ProjectedElementForces` takes the sampled elements (`elementNumbers`), and
  `ComputeReducedSVKTensors` gives the exact cubic force of St. Venant-Kirchhoff material as the reference. A
  cantilever at large deflection with 23 of its 60 elements is as accurate as with all, statically
  ([femHyperReducedForceTest.py](../../python/TestModels/fem/femHyperReducedForceTest.py)) and in free vibration
  against `ObjectSolidFEM` ([femReducedSolidForcesTest.py](../../python/TestModels/fem/femReducedSolidForcesTest.py)).
- **`ObjectReducedSolidForces`, the hyper-reduced elastic force in a system** ({ref}`sec-theory-cms-hyperreduction`,
  #4104): the new item evaluates the sampled elements of `fem.hyperReduction` with their weights in C++ on the modal
  coordinates of `ObjectFFRFreducedOrder`, the whole elastic force with its analytic Jacobian and the strain energy,
  for St. Venant-Kirchhoff and hyperelastic materials; `CreateFFRFReducedOrderObject(..., hyperReduction=True)` adds it
  with `stiffnessMatrixReduced` zero and the interface markers in `MarkerRotationMode.BestFit`. The spin-up beam with
  the sampled force follows the full mesh as closely as with geometric stiffening, and a link between two joints,
  bent by 1 rad and twisted by 0.5 rad, within 0.7 percent of its length (#4105); bent up to 3 rad with the same basis,
  within 2.5 percent, where `MarkerRotationMode.Alternative` holds only to about 0.25 rad (#4148)
  ([femReducedSolidForcesTest.py](../../python/TestModels/fem/femReducedSolidForcesTest.py),
  [ffrfSpinUpSolidTest.py](../../python/TestModels/ffrf/ffrfSpinUpSolidTest.py),
  [ffrfHyperReducedLinkTest.py](../../python/TestModels/ffrf/ffrfHyperReducedLinkTest.py)).
- **`ObjectReducedSolidForces` computes its Jacobian 2 to 3 times and its force 1.4 times faster** (#4202), with the
  same results to the last digit: the link of `ffrfHyperReducedLinkTest.py` ($m = 67$, 53 elements) runs in 0.24 s
  instead of 0.55 s, a cantilever of $m = 71$ and 227 sampled elements in 1.3 s instead of 2.2 s. The solid elements
  skip the damping part of their tangent without Rayleigh damping.
- **Linear analysis in `exudyn.analysis`** (#3959): `ComputeLinearStateSpace` gives the state-space model
  A, B, C, D of a model from loads (inputs) to sensors or marker outputs (outputs), linearized at the initial state or
  at the static equilibrium, the constraints eliminated by their null space, in the coordinates or in the lowest
  modes; an output with `'derivative'` 1 or 2 is its velocity or acceleration. `ComputeFrequencyResponse` gives the
  transfer functions over the frequency, drawn as a Bode plot by `exudyn.plot.PlotFrequencyResponse`, and
  `ComputePSDResponse` the PSD and RMS values of the outputs under stationary random inputs
  ([linearStateSpaceTest.py](../../python/TestModels/analysis/linearStateSpaceTest.py)). `mbs.ComputeActuatorLoads` also takes
  the actuators as dicts `{'load': n}`.
- **Ride comfort by ISO 2631-1** (#3960): `exudyn.analysis.ComputeISO2631Comfort` evaluates the accelerations at a seat,
  e.g. the stored data of a sensor, for the health, the comfort or motion sickness: the frequency-weighted RMS values
  per axis and their total value, the vibration dose value, the maximum transient vibration value and the crest
  factor; `ISO2631Weighting` gives the weightings Wk, Wd, Wf, Wc, We and Wj, also for the PSD of
  `ComputePSDResponse` ([iso2631ComfortTest.py](../../python/TestModels/analysis/iso2631ComfortTest.py)).
- **Steady motion of flexible rotors** (#3942): `exudyn.analysis.ComputeSteadyMotion` finds the state of a spinning
  rotor deformed by its centrifugal loads, and `ComputeCampbellDiagram(steadyMotion=True)` linearizes each speed about
  it, e.g. for a reduced flexible body ([flexibleRotorSteadyMotionTest.py](../../python/TestModels/analysis/flexibleRotorSteadyMotionTest.py)).
- **Campbell diagram of a reduced rotor** (#4008): a rotor of `CreateRotorMesh` as one reduced body on spring bearings,
  its frame turning with it, gives the Campbell diagram of the full mesh in the rotating frame to 1e-3 with 8
  eigenmodes; the frequencies of the fixed frame follow from the circumferential harmonic and the whirl of each mode,
  and the critical speed is that of the full mesh to 2e-5. Without the stress stiffening of the centrifugal prestress
  the whirl falls below that of a Timoshenko beam with the speed, and the umbrella mode of a thin disk stays constant
  ([ffrfRotorCampbellTest.py](../../python/TestModels/analysis/ffrfRotorCampbellTest.py)).
- **A faster sparse Campbell diagram** (#4010): `ComputeCampbellDiagramFromMatrices(useSparseSolver=True)`, also
  used by `FEMmodel.ComputeCampbellDiagram`, factorizes the quadratic pencil of size n instead of the first-order system
  of size 2n: 0.1 s per speed for a rotor mesh of 2535 coordinates, 1.8 s before and 23 s dense, with the same
  eigenvalues.
- **Meshes placed by an HT** (#3947): `FEMmodel.CreateBlockMesh(size, divisions, elementType, transformation)`
  makes the mesh of a block without a mesher, moved and rotated by an `exu.HT` or a 4x4 matrix, and
  `FEMmodel.Transform(HT)` moves and rotates a mesh with its mass and stiffness matrices, e.g. a part before `Merge`
  ([femMeshGeneratorsTest.py](../../python/TestModels/fem/femMeshGeneratorsTest.py)).
- **2D quad meshes of profiles** (#3948): `exudyn.FEM.QuadMeshStrip` (a strip of constant thickness about a
  polyline), `QuadMeshBetweenLines` (the quads between two polylines) and `QuadMeshAxisAlignedPolygon` (an L, T, U or
  C cross-section) return the points, the quads and the named boundary edges of a 2D mesh, with `quadratic=True` of
  9-node quads, curved through three adjacent points
  ([femMeshGeneratorsTest.py](../../python/TestModels/fem/femMeshGeneratorsTest.py)).
- **Extruded meshes** (#3949): `FEMmodel.CreateExtrudedMesh(quadMesh, layers, height=..., elementType='Hex8')`
  extrudes a 2D quad mesh in layers, straight along its normal or, with `endTransformation`, along the screw motion
  between two frames (`exu.HT.InterpolateSE3`) - a bent profile or a helix -, into Hex8 or Hex20 elements with the
  node sets `bottom`, `top` and one per edge of the profile; `CreateBlockMesh` gives blocks of Hex8 and Hex20 as well
  ([femMeshGeneratorsTest.py](../../python/TestModels/fem/femMeshGeneratorsTest.py)). With `elementType='Tet4'` or
  `'Tet10'` the hexahedra are split into tetrahedra whose faces match for any quad mesh (#3950), with surface sets of
  the same names, so that an extruded body gets its matrices by `ComputeMassAndStiffnessMatrices`; `'Wedge6'`,
  `'Wedge15'` and `'Pyramid5'` give the wedges and pyramids of the hexahedra, as `CreateBlockMesh` does.
- **The CMS tutorials without NGsolve** (#4001): [CMStutorial.py](../../python/Examples/CMStutorial.py) and
  [CMSexampleCourseNative.py](../../python/Examples/CMSexampleCourseNative.py) are the models of
  `NGsolveCMStutorial.py` and `CMSexampleCourse.py` meshed by `QuadMeshBetweenLines` and `CreateExtrudedMesh` with
  Tet10 elements and merged by `Merge`, with the matrices of `ComputeMassAndStiffnessMatrices`, the same modes, joint
  and simulation; their eigenfrequencies are within a few percent of those of the NGsolve meshes of second order.
- **Abaqus import with sets** (#3943): `FEMmodel.ImportFromAbaqusInputFile` reads all element blocks of a part or
  instance, also of different types, each as one entry of `elements`, and nodes and elements with labels in any order;
  `*Nset`, `*Elset` (also `generate`) and `*Surface` (of type ELEMENT) of the part and of the assembly become node,
  element and surface sets (`GetNodeSet`, `GetElementSet`, `GetSurfaceSet`). It read one element block and assumed
  the labels 1, 2, ... before; it replaces the elements of the `FEMmodel` instead of appending to them, and reads a
  part by its `name`, the first one only if no part has that name
  ([abaqusSetsImportTest.py](../../python/TestModels/fem/abaqusSetsImportTest.py)).
- **Abaqus assemblies** (#3946): `ImportFromAbaqusInputFile(fileName, typeName='Assembly')` reads the meshes of all
  instances of the assembly, each placed by its translation and rotation, their sets named `instance.set`, and the
  sets of the assembly; `MergeCoincidentNodes` or `TieSurfaces` join them. The files of `*Include` are read, and the
  wedges C3D6 and C3D15 are imported as `Wedge6` and `Wedge15` and drawn by their surface
  ([abaqusAssemblyImportTest.py](../../python/TestModels/fem/abaqusAssemblyImportTest.py)). `typeName='Instance'` places
  the instance by its transformation, which it ignored before, and reads the mesh of its part if the instance has
  none of its own.
- **Abaqus materials and matrices** (#3951): `ImportFromAbaqusInputFile` stores the materials of the sections
  (`*Material` with isotropic `*Elastic` and `*Density`) as `MaterialSolidBasic` per element set, so that
  `ComputeMassAndStiffnessMatrices()` needs no material, and the node labels in `metaData['nodeLabels']`;
  `ReadMassMatrixFromAbaqus` and `ReadStiffnessMatrixFromAbaqus` read `*MATRIX OUTPUT` also in `FORMAT=MATRIX INPUT`,
  mapped to the nodes by their labels, which fits meshes with constrained nodes, or in `FORMAT=COORDINATE` with a
  `dofMapping`, and complete a matrix written as one triangle
  ([abaqusMaterialsMatrixTest.py](../../python/TestModels/fem/abaqusMaterialsMatrixTest.py)).
- **Abaqus export** (#3952): `FEMmodel.ExportToAbaqusInputFile(fileName, numberOfFrequencies, matrixOutput)` writes
  the mesh (Tet4, Tet10, Hex8, Hex20, Wedge6, Wedge15, Pyramid5 as C3D4 ... C3D5), its node, element and surface
  sets and its materials as an Abaqus input file, optionally with a step of the eigenfrequencies and one that writes
  the mass and stiffness matrices - to compute or check a mesh of Exudyn in Abaqus; the import reads C3D5 as well
  ([abaqusExportTest.py](../../python/TestModels/fem/abaqusExportTest.py)).
- **gmsh import** (#3953): `FEMmodel.ImportFromGmsh(fileName)` reads meshes of gmsh (.msh version 4 ASCII) of
  tetrahedra, hexahedra, wedges and pyramids, linear and quadratic, the mid nodes in the order of Abaqus, and the
  physical groups as element, surface and node sets by their names
  ([gmshImportTest.py](../../python/TestModels/fem/gmshImportTest.py)).
- **Imported meshes of hexahedra, wedges and pyramids computed as they are** (#4035): an Abaqus part of C3D8, C3D6
  and C3D5 or a gmsh mesh of the same types gives its matrices by `ComputeMassAndStiffnessMatrices` and its solid
  elements by `CreateSolidFEM`, without a split into tetrahedra; the types conform at their common faces. A block of
  hexahedra with a slice of wedges and one of pyramids passes the patch test across the types and converges as the
  same cells of Hex8, with up to twice their error in the modes that strain the triangles of the wedges in their plane
  ([femMixedMeshImportTest.py](../../python/TestModels/fem/femMixedMeshImportTest.py)).
- **Ansys import** (#3957): `FEMmodel.ImportFromAnsysArchive(fileName)` reads Ansys archive files (.cdb of
  CDWRITE): the nodes, the solid elements SOLID185, SOLID186, SOLID187 and SOLID285 (and the older SOLID45, 92,
  95) with their degenerate forms as wedges, pyramids and tetrahedra in the node order of Abaqus, the components
  as node and element sets and the isotropic materials; the readers of the Ansys text exports are in the module
  `exudyn.FEM.importAnsys`, unchanged
  ([ansysArchiveImportTest.py](../../python/TestModels/fem/ansysArchiveImportTest.py)).
- **Matrix Market** (#3954): `FEMmodel.ReadMassMatrixFromMatrixMarket(fileName, dofMapping)` and
  `ReadStiffnessMatrixFromMatrixMarket` read the matrices of `.mtx` files, symmetric or general, as many FEM programs
  write them, with an optional mapping of their rows to the coordinates of the nodes
  ([matrixMarketImportTest.py](../../python/TestModels/fem/matrixMarketImportTest.py)).
- **Mesh checks** (#3996): `FEMmodel.CheckMesh(verbose, returnDetails)` finds inverted and degenerate elements of
  all seven element types, also in a mesh of several types, by the scaled Jacobian at the corners and the centroid
  (`exudyn.cFEM.MeshJacobians`, with the shape functions of `ObjectSolidFEM`), nodes of no element,
  coincident nodes and the parts of the mesh that are not connected; it returns True for a mesh without findings, or
  the dict of the findings ([femCheckMeshTest.py](../../python/TestModels/fem/femCheckMeshTest.py)).
- **Meshes in mm** (#3997): `FEMmodel.ScaleGeometry(factor)` scales the node positions, e.g. by 1e-3 for a mesh of a
  model in mm-t-s, and deletes the modes; the materials are not changed, and a mesh with mass or stiffness matrices
  is refused unless `keepMatrices=True`, as their units of mass and force need `ScaleMassMatrix` and
  `ScaleStiffnessMatrix` ([femScaleGeometryTest.py](../../python/TestModels/fem/femScaleGeometryTest.py)).
- **Meshes of cylinders and rotors** (#4000): `FEMmodel.CreateCylinderMesh(length, radius, innerRadius, divisions)`
  makes the structured mesh of a cylinder or a tube, and `FEMmodel.CreateRotorMesh(contour, circumferentialDivisions,
  elementSize)` that of an axisymmetric rotor from a contour of segments along the axis, each with an outer and an
  inner radius - shafts, shoulders, disks, hollow shafts -, of Hex8, Hex20, Tet4 or Tet10 elements, a full section
  with a square core so that no element degenerates at the axis; each segment gets an element set and the node and
  surface sets of its cylindrical faces, e.g. a bearing seat for `GetInterface`, and the end faces the sets `start`
  and `end` ([femRotorMeshTest.py](../../python/TestModels/fem/femRotorMeshTest.py)).
- **Pressure and traction loads on surface sets** (#4006): `FEMmodel.GetSurfaceLoadVector(surfaceSet, pressure,
  traction)` gives the consistent nodal loads of a pressure (positive into the body) and of a traction (a force per
  area) on the faces of a surface set, for the triangles and quadrilaterals of 3, 4, 6 and 8 nodes of every element
  type, integrated with the points of `LoadSurfacePressure`; the vector is the load of a model of the full mesh, a
  load vector of `ComputeInertiaReliefModes` and `CheckStaticResponse`, or, projected on the modes, a modal load of
  the reduced body ([femSurfaceLoadTest.py](../../python/TestModels/fem/femSurfaceLoadTest.py)).
- **Hexahedral meshes drawn with the edges of the mesh, Hex20 curved** (#4014): the `triangleMesh` of
  `ObjectFFRFreducedOrder`, `ObjectFFRF`, `ObjectGenericODE2` and `ObjectSolidFEM` takes rows of 3, 4, 6 or 8 nodes -
  flat and 6-node triangles, quadrilaterals of 4 and 8 nodes -, a shorter row ending with -1, and
  `FEMmodel.GetSurfaceFaceNodes()` gives the faces of a mesh in this form; the reduced and full bodies of
  `exudyn.FEM` and the `ObjectSolidElement` of `CreateSolidFEM` draw a quadrilateral as two triangles whose diagonal
  is not drawn with `view0.scene.showMeshEdges`, and the faces of Hex20 and Wedge15 (and of a single Tet10) curved
  through their mid nodes; a mesh of Tet4 or Tet10 draws the same triangles as before. `ObjectSolidElement` and
  `ObjectSolidTetrahedron` draw their faces as those of a mesh, with `view0.scene.showMeshFaces` and
  `view0.scene.showMeshEdges` instead of `showFaces` and `showFaceEdges`. `SC.renderer.GetGraphicsData()`
  gives the edges that are not drawn as `hiddenEdges` of the triangles
  ([femMeshDrawingTest.py](../../python/TestModels/fem/femMeshDrawingTest.py)).
- **The single solid elements drawn with `bodies.deformationScaleFactor`** (#4037): `ObjectSolidElement` and
  `ObjectSolidTetrahedron` draw their faces through the nodes at the reference position plus the scaled displacement,
  as `ObjectSolidFEM` and the other superelements draw their mesh; the contour colors are those of the unscaled
  deformation ([solidDeformationScaleTest.py](../../python/TestModels/solids/solidDeformationScaleTest.py)).
- **Linear meshes converted to quadratic ones** (#4007): `FEMmodel.ConvertToQuadraticElements()` turns Tet4 into
  Tet10, Hex8 into Hex20 and Wedge6 into Wedge15 elements, with one mid node per edge on the straight edge, shared by
  all elements at the edge (also by quadratic elements of a mixed mesh); the element and surface sets stay, the node
  sets get the mid nodes of their edges, the matrices and modes are deleted; Pyramid5 has no quadratic type and is
  refused ([femQuadraticElementsTest.py](../../python/TestModels/fem/femQuadraticElementsTest.py)).
- **Meshes of hexahedra, wedges and pyramids converted to tetrahedra** (#4168): `FEMmodel.ConvertToTetrahedra()`
  splits Hex8, Wedge6 and Pyramid5 into Tet4 and Hex20 and Wedge15 into Tet10 elements, 6, 3 and 2 per element,
  conforming between neighbours by the diagonals of the quadrilaterals from their corner of the smallest node number;
  the new mid nodes of Tet10 are placed by the shape functions of the element; the element, node and surface sets and
  the materials of the element sets stay. It is the way to a material with a history (plasticity, viscoelasticity) for
  a mesh of other types ([femConvertToTetrahedraTest.py](../../python/TestModels/fem/femConvertToTetrahedraTest.py)).
- **Surface ties** (#3945): `FEMmodel.TieSurfaces(slaveSurfaceSet, masterSurfaceSet, tolerance)` ties the nodes of
  a slave surface to the faces of a master surface of a mesh whose parts do not match at their common face; the
  eigenmodes, the Hurty-Craig-Bampton modes and `CheckStaticResponse` fulfill the ties
  ([tieSurfacesTest.py](../../python/TestModels/fem/tieSurfacesTest.py)). The master faces are the triangles and the
  quadrilaterals of 4 and 8 nodes of every element type (#3990), e.g. a hexahedral part tied to a tetrahedral one,
  with the face shape functions `exudyn.cFEM.FaceShapeFunctions` and the closest point
  `FaceClosestPoint` ([tieSurfacesQuadTest.py](../../python/TestModels/fem/tieSurfacesQuadTest.py)).
- **Merged meshes** (#3944): `FEMmodel.Merge` adds the mesh of another `FEMmodel` (nodes, elements, sets,
  surface, the matrices block-diagonally) and `FEMmodel.MergeCoincidentNodes` joins the nodes at the same position,
  so that parts meshed separately with matching faces become one mesh
  ([femMergeMeshesTest.py](../../python/TestModels/fem/femMergeMeshesTest.py)).
- **Surface faces and patches** (#3999): `FEMmodel.GetSolidSurfaceFaces` gives the faces of the surface of a solid
  mesh (or of an element set) as rows `[element, face]`, for every element type and for meshes of several types, and
  `GetSolidSurfacePatches` its connected patches - faces sharing an edge whose normals differ by no more than
  `featureAngle`, 36 degrees by default -, the candidates for interfaces and surface sets, e.g. a cylindrical bore
  ([femSurfacePatchesTest.py](../../python/TestModels/fem/femSurfacePatchesTest.py)). `VolumeToSurfaceElements` and the
  surface of `CreateSolidFEM` are one extraction, about 10 times faster: 0.02 s instead of 0.21 s for a mesh of 212k
  coordinates; the triangles are the same.
- **Unbalance response of rotors** (#3940): `exudyn.analysis.ComputeUnbalanceResponse` follows the periodic response
  of a rotor to its unbalances over the speed by harmonic balance, also with nonlinear bearings, through the fold
  points where the amplitude jumps; it returns the amplitudes and peaks of output channels, their stability and the
  folds ([rotorUnbalanceTest.py](../../python/TestModels/analysis/rotorUnbalanceTest.py)).
- **Interface types mixed in one Hurty-Craig-Bampton basis** (#3938): an interface dict carries its own `'type'`
  (RBE2, RBE3, FlexibleIE or PolynomialIE), e.g. a rigid flange and an averaging cut of one body, see
  {ref}`sec-theory-cms-interfaceelements` ([hurtyCraigBamptonModesTest.py](../../python/TestModels/ffrf/hurtyCraigBamptonModesTest.py)).
- **`FEMmodel.GetEmbeddedPoint(point)`** (#2980) gives the nodes of the tetrahedron that contains a point of the
  mesh and the shape functions there, as `meshNodeNumbers` and `weightingFactors` of `MarkerSuperElementPosition`: a
  sensor, a load or a joint at a point inside a flexible body.
- **`graphics.Brick` with `roundness`** (#3830) rounds all edges and corners with the radius
  0.5 `roundness` times the shortest side: quarter cylinders along the edges and sphere octants at
  the corners, of curved triangles; `roundness` in 0 to 1 (clamped, with a warning) goes smoothly from the box to a
  sphere for a cube. `nTiles` counts the tiles along each rounded edge, default 3; the blend of box and ellipsoid
  before had no smooth transition from the box, and a rounded brick looks different.
- **Logarithmic axes of the scopes** (#4099): `logX` and `logY` of `view0.window.scope0` (and the other scopes) make
  an axis logarithmic, in OpenGL and the raytracer - a Stribeck curve over four decades of the speed, the
  eccentricity of a journal bearing over the Sommerfeld number. Ticks at the decades with labels as on a linear axis,
  sub-ticks at 2 to 9 times them; values <= 0 are left out; `minMaxX`, `minMaxY` and the static graphics of
  `SC.renderer.scopes` are values, and the fitted range, the zoom and the drag act on the logarithms
  ({ref}`sec-gui-scopes`, [scopeLogAxesTest.py](../../python/TestModels/graphics/scopeLogAxesTest.py)).
- **Sensor traces of user sensors** (#4135): a sensor listed in `sensors.traces.listOfPositionSensors` is drawn as a
  trace whatever its type, if it stores three values - a `SensorUserFunction` gives the path of a point magnified
  about a reference, such as the journal center in the magnified gap of journalBearingDemo.py; vectors and triads
  are paired with it as with a Position sensor. Without a list, the Position sensors are drawn, as before
  ([sensorTraceUserFunctionTest.py](../../python/TestModels/graphics/sensorTraceUserFunctionTest.py)).
- **Sensor traces in the graphics data** (#4142): the lines of `SC.renderer.GetGraphicsData()` include the sensor
  traces of `sensors.traces` of the main view - position traces, vectors and triads, as OpenGL and the raytracer draw
  them -, each with the item `[mbs, ItemType.Sensor, sensor]` of the sensor that drew it, so a test counts the lines of
  a trace instead of its pixels; with traces shown, a script counting all lines gets these in addition.
- **`mbs.CreateRigidBody(create2D=True)` with a center of mass** in the plane of motion, passed to
  `ObjectRigidBody2D.centerOfMass` (#3816).
- **Bodies without mass**: when mass 0 works with the implicit, the static and the explicit solvers,
  {ref}`sec-performanceerrors-massless` (#3820); a load that jumps, and the state that `PreStepUserFunction` sees,
  {ref}`sec-solver-stagetimes` (#3823).
- **`leggedRobot.py` balances and hops** (#3853): both robots on their round foot are balanced by an LQR of the planar
  model, with the angular momentum about the contact point as a state, and hop three times, placing the leg in the
  flight for a landing without angular momentum about the contact point.
- **The solver timers count the initialization** (#3854): the factorization and the solves of the initial
  accelerations and the constant mass matrix of the explicit solvers are in the timers and in `timer.total`, which is
  larger for models with constraints than before; `massMatrix` and `python` are no longer counted also in
  `totalJacobian`, so the sum of the timers stays below `timer.total`. The pivot threshold of the experimental
  parallel substitution, `exudyn.special.solver.eigenSparse.parallelSubstitutionPivotThreshold`, is $10^{-6}$ (was $10^{-3}$, which
  made nearly every factorization of ANCF cables fall back to the serial solve).
- **The Jacobian of `ObjectANCFThinPlate` is analytic** (#3836): 15 to 35 times faster per element than the automatic
  differentiation before, with damping at no extra cost; `contactFlexiblePlate.py` runs in less than half the time.
  The results are the same up to the round-off of the Newton iteration.
- **`visualizationSettings.contact.color.curves`** (#3869): the color of the curves that `contact.show.curves` draws,
  the segments of `ObjectContactCurveCircles` and the curves of the curve markers of the contact items, unless the
  item has its own color; by default the color drawn before, that of `connectors.defaultColor`. The segments in
  contact stay red, as they show the contact state.
- **The cable contacts draw their segments only with `contact.show.curves`** (#3880): `ObjectContactCircleCable2D`
  and `ObjectContactFrictionCircleCable2D` draw all segments of the cable, those in contact in the colors of the
  contact state and the others in `contact.color.curves`, unless the item has its own color; the friction contact
  draws a segment without contact in an undefined friction state cyan. `ObjectContactCircleCable2D` drew only the
  segments in contact, `ObjectContactFrictionCircleCable2D` drew the others with any of `contact.show.curves`,
  `circles`, `points` or `forces`.
- **The Jacobian of `ObjectContactSphereSurface` is computed from the derivatives of its force** (#3868), as for the
  line and the area contacts, instead of numerically over all coordinates of the sphere and the surface patch:
  `marbleSpiral.py` is about 20 % and `contactFlexiblePlate.py` about 15 % faster. The results are the same up to the
  round-off of the Newton iteration; with a `contactForceUserFunction` the Jacobian stays numerical.
- **The surface contacts against the patches of `MarkerSuperElementSurface` and `MarkerSuperElementCurve` allocate no
  memory per step** (#3871): `contactFlexibleHalfPipe.py` makes 49 instead of 42397 matrix allocations and runs
  about a third faster.
- **EigenSparse keeps the analysis of the pattern** (#3855): `linearSolver.reuseAnalyzedPattern` is True by default.
  The column ordering of SparseLU is kept while the pattern of the Jacobian is identical and computed again when it
  changes, so the results are the same to the bit; the factorizations are about 16 % shorter on average, up to a third
  for chains, beams and cables.
- **The html navigation shows the folders of the examples and the test models** (#3856): their pages are listed in a
  table, with the first sentence of their header, on the page of their folder, and no longer each in the navigation.
- **`ObjectSolidFEM` with `linearKinematics=True` computes its element matrices once** (#3857): with a material
  without plasticity, viscoelasticity or user law, the stiffness and damping matrices of the elements are computed at
  the start and after a change of a parameter or of the material; each iteration multiplies them with the
  displacements and velocities. Thermal expansion and initial stress are kept; `numericalJacobian=True`
  evaluates the integration points. The residual is 1.3 to 1.6 times faster on one thread.
- **Deprecated names are marked where they are documented** (#3860): a deprecated parameter, setting, function or
  argument starts its entry in the reference, the stubs and the docstrings with **DEPRECATED** (since ..., removed in
  ...) and what to use instead. `ObjectJointGeneric.alternativeConstraints` is deprecated (True is refused, as before).
- **`leggedRobot.py` hops forward**, about 5 cm per hop, on the rolling disc and on the cylinder foot: the LQR of the
  stance is scheduled along the postures of equilibrium and weights the body pitch; the cylinder
  (`ObjectContactCylinderTriangle`) is the recommended foot contact, the same gait for step sizes up to $10^{-3}$.
- **`mbs.Inspect` and `mbs.ComputeItem`** are documented with the general functions of `MainSystem`, after `Assemble`
  (#3859).
- **The docstrings and the reference pages cite no issue numbers** (#4066): about 480 were removed from the Python
  library and the descriptions of the items and functions; the issues are found in the issue list.
- **The implicit solvers scale the constraint equations by the stiffness of the coordinates** (#3863, #3867): the
  static solver, generalized-alpha, Newmark, the trapezoidal rule and the implicit Runge-Kutta solvers scale the
  algebraic equations and the Lagrange multipliers in their Jacobian by the power of 2 of its largest diagonal entry of
  the ODE2 rows, with every linear solver, on top of the scaling by the step size. The constraints of stiff models, as a
  clamped solid, hold to round-off instead of $10^{-8}$, and the displacements are no longer off by $10^{-5}$
  relative; results of other models change at the round-off level; the Jacobian of a stored solver contains the
  factors. A Jacobian that is singular with the scaling, as with redundant constraints, is computed again without it. `simulationSettings.linearSolver.scaleConstraints = False` switches it off.
- **`contactFlexibleHalfPipe.py`** computes its half-pipe as `ObjectSolidFEM` with `linearKinematics`, 2.6 times
  faster than as `ObjectGenericODE2`, and shows the von Mises stress under the ball and the cube.
- **Backlash in `ObjectConnectorCoordinateSpringDamperExt`** (#3872): `backlash` is the width of a play about the
  `offset`, `backlashStiffness` and `backlashDamping` act at its flanks in addition to `stiffness` and `damping`,
  which act everywhere - the remaining stiffness inside the play, 0 for a free play. The play moves with the offset,
  so a massless drive with a set value has its play between motor and load; between two shafts, `factor0` $= 1/n$
  gives a gear stage of ratio $n$ with the play in load angles. Limit stops and backlash act in one connector, whose
  data node has a 4th data coordinate for the flank state; the flanks recommend the step to their contact as the
  limit stops do. `Examples/gearBacklash.py` swings a pendulum through a gear stage with and without play.
- **A `postNewtonStepUserFunction` for `ObjectConnectorCoordinateSpringDamperExt`** (#3874), also as symbolic user
  function: it gets the relative coordinate and velocity, the offsets and the data coordinates, and returns the error
  of a switch, a recommended step size and the new data coordinates, for custom stops, play or switching laws; the
  springForceUserFunction reads the state by `mbs.GetNodeOutput`
  ([coordinateSpringDamperExtPostNewtonUserFunctionTest.py](../../python/TestModels/connectors/coordinateSpringDamperExtPostNewtonUserFunctionTest.py)).
- **Impact models for the limit stops and the backlash of `ObjectConnectorCoordinateSpringDamperExt`** (#3876):
  `impactModel`, `restitutionCoefficient` and `minimumImpactVelocity` select for the stops and the flanks the contact
  law of the contact items, `ContactImpactModel.Linear` (the default, unchanged), `HuntCrossley` or
  `GonthierCarvalhoMartins`, with the damping proportional to the penetration; a mass on a stop rebounds with the
  restitution coefficient. The data node then has 6 data coordinates, the impact velocities of the stops and of the
  flanks
  ([coordinateSpringDamperExtImpactModelTest.py](../../python/TestModels/connectors/coordinateSpringDamperExtImpactModelTest.py)).
- **Drives, limits, backlash and friction of a joint axis in the Create functions** (#3877): `axisFeatures` of
  `mbs.CreateRevoluteJoint`, `CreatePrismaticJoint` and `CreateGenericJoint` (a dict per free axis) takes a
  `JointAxisFeatures` (`exudyn.utilities`) with stiffness, damping and offset (a PD servo), limits, backlash, the
  impact model, friction and a servo constraint (`servoOffsetUserFunction`). The joint gets the joint coordinate as a
  relative coordinate marker, one `ObjectConnectorCoordinateSpringDamperExt` and the servo constraint, named after the
  joint (`AxisConnector:<joint name>`) and in `createInfo` of the joint; without `axisFeatures` nothing changes
  ([createJointAxisFeaturesTest.py](../../python/TestModels/rigidBodies/createJointAxisFeaturesTest.py)). A limit may be given on
  one side only; a universal joint (`CreateGenericJoint` with two free rotations) takes features on both angles;
  `AddJointAxisFeatures` of `exudyn.misc.mainSystemExtensions` adds them to a joint built otherwise (#3886).
  `Examples/jointAxisFeatures.py`: a door against a stop on one side, an arm on a PD servo with backlash and friction,
  a pendulum on a universal joint. A joint given by rigid markers in `itemNumbers` takes `axisFeatures` too, also on a
  marker of a superelement or of a node (#3887). `Examples/robotics/serialRobotBacklashFriction.py`: a four-axis robot
  with backlash, dry friction and PD servos through `JointAxisFeatures` on a blended trajectory, the desired and the
  real joint angles and velocities and the tracking errors in the renderer scopes (#3903).
- **ROS 2** (#3905, #3906, #3915): a robot of `CreateKinematicTree` publishes its joint states, tool pose, odometry, a
  laser scan and a raytraced camera image, and takes joint trajectories, joint commands, target poses and cmd_vel;
  Exudyn sends trajectories to a robot reached by ROS 2 and follows its joint states as a digital twin; a commanded
  robot is held against gravity at its commanded joint coordinates, as by the controller of a real robot
  (`gravityCompensation`); the stamps are the simulation time, `/clock` is optional. Examples
  `robotics/ROS2DifferentialDrive.py`, `ROS2MobileManipulator.py` and `ROS2CommandRobot.py`, with their nodes in
  `testData/ROS2` ({ref}`sec-robotics-ros`).
- **`MarkerRelativeRotationCoordinate` and `MarkerRelativeTranslationCoordinate`** (#3887): the rotation and the
  translation of one rigid marker relative to another as a coordinate marker, as `MarkerBodiesRelativeRotationCoordinate`
  and `MarkerBodiesRelativeTranslationCoordinate` give them between two bodies; on any rigid marker - of a body, a
  node, a superelement, a kinematic tree
  ([jointAxisFeaturesMarkersTest.py](../../python/TestModels/rigidBodies/jointAxisFeaturesMarkersTest.py)).
- **Robots**: the friction and the end stops of a joint are one `ObjectConnectorCoordinateSpringDamperExt` (#3884),
  in `jointConnectorList` of the model, mapped as `JointAxisFeatures`.
- **The explicit solvers** allocate no memory per step with rigid bodies on Euler parameters, the default node of
  `CreateRigidBody`; long runs no longer warn of memory allocations (#3890).
- **A control in a `PreStepUserFunction`** allocates no memory per step when it sets vector parameters of the items, the
  offsets and forces of an `ObjectKinematicTree` or of connectors, and `KinematicChain.StaticTorques` and
  `InverseDynamics` keep their work memory; robot controls no longer warn of memory allocations, and
  `exudyn.solver.solverCheckMemoryAllocations = False` switches that check off (#3910).
- **`renderer.EnableView` and `DisableView` without a window** (#3908): a view enabled as the first call of a renderer
  that has not been started stays enabled, e.g. for a camera image by the raytracer; `DisableView` disables it.
- **A view without a window next to an open render window** (#4015): `renderer.ZoomAll(viewID)` of a view enabled
  by `EnableView(viewID, createWindow=False)`, for the camera images of the raytracer, while the render window is open,
  stopped the render window and with it the simulation; the view is zoomed, and only a view with a window is drawn.
  The camera of `ROSInterface.AddCameraPublisher` with the render window open stopped it the same way, by a caught
  error ([ROS2MobileManipulator.py](../../python/Examples/robotics/ROS2MobileManipulator.py)).
- **An Exudyn error that the script catches leaves the render window open** (#4082, #4096): an error raised by a
  function the script calls - `SC.renderer.GetState(viewID)` of a view not enabled, an invalid item number - and caught
  by the script, also in a user function, stopped the render window and with it the simulation. The render window
  closes where an error ends a run: an exception that ends the solver, an error in a user function, or an Exudyn error
  that ends the script - also in Spyder and Jupyter, by a hook that `import exudyn` chains into `sys.excepthook` and
  into the `showtraceback` of an IPython shell; `exu.special.exceptions.stopRendererFlag` tells whether that happened
  ([caughtErrorRendererTest.py](../../python/TestModels/graphics/caughtErrorRendererTest.py),
  {ref}`sec-overview-basics-errors-renderer`).
- **Views 1-3 show large scenes unclipped before a `ZoomAll`** (#4017): a view enabled by `renderer.EnableView` takes
  the scene size of view 0, which sets its near and far planes, and the renderer computes the scene of the view at its
  next update.
- **`renderer.SetModelView` before the first image without a window** (#4022): the view set is kept by the first
  `RedrawAndGetImage(useRaytracer=True)` and by `exudyn.interactive.ShowImage(SC, zoomAll=False)`; no image is needed
  before `SetModelView` any more.
- **No dark pixels on a transparent surface seen at a skew angle in the raytracer** (#4026): a refracted or reflected
  ray starts off the surface on the side it leaves to; it hit the same surface again within the round-off of the hit,
  which darkened pixels scattered over a large transparent plane.
- **Lines shorter than a pixel are drawn by the raytracer** (#4091): a line is drawn in steps of at most one pixel, and
  a line shorter than a pixel as its two end points; such lines were left out, so a trajectory or a finely resolved
  curve of many short segments disappeared piecewise, and the pixels of longer lines could leave gaps between them.
  Small items, such as the crosses of the markers, are now seen in raytraced images as in OpenGL
  ([raytracerShortLinesTest.py](../../python/TestModels/graphics/raytracerShortLinesTest.py)).
- **The contour legend and the coordinate system in front of the scene in the raytracer** (#4272): in a close
  perspective view a body between them and the eye covered their colored boxes and arrows, of which only the texts
  stayed.
- **The first raytraced image without a window is not clipped** (#4273): `RedrawAndGetImage(useRaytracer=True)` with the
  view of the settings, without `renderer.Start()` and `SetModelView`, computes the size of the scene for the near and
  far planes, as `SetModelView` does; the scene was cut at a default size
  ([raytracerOverlayInFrontTest.py](../../python/TestModels/graphics/raytracerOverlayInFrontTest.py)).
- **An example of the sensor output between the steps** (#4276): a double pendulum with `LobattoIIIA4` at large steps,
  interpolated between them, against `GeneralizedAlpha` at two smaller steps
  ([solverOutputInterpolation.py](../../python/Examples/solverOutputInterpolation.py),
  {ref}`sec-solver-output`). The output of `LobattoIIIA4` between its steps has about three times the error at the steps
  where joints constrain the bodies (#4294); the manual and the example show the check with half the step size and
  `Radau5`, whose error between the steps is close to that at the steps.
- **The implicit Runge-Kutta solvers with automatic step size at the round-off of stiff forces** (#4277): a Newton
  iteration that stagnates at the round-off of the residual is accepted when the changes of the positions and
  velocities are below a tenth of the tolerances of the step size control; before, the step size fell until the
  changes were below the round-off of the coordinates, e.g. 25 times slower for `Radau3` on an ANCF cable of 32
  elements.
- **An error in a `graphicsDataUserFunction` reaches the script without a window** (#4092):
  `SC.renderer.RedrawAndGetImage(useRaytracer=True)`, `GetGraphicsData`, and `ZoomAll` and `SetModelView` where they
  build the graphics without an active renderer, raise an `exudyn.ModelError` with the error of the user function as
  its cause, at every call. The error was written to the output of the render window and the image returned without
  these graphics; the next call did not return
  ([raytracerUserFunctionErrorTest.py](../../python/TestModels/graphics/raytracerUserFunctionErrorTest.py)).
- **An error in the drawing of an item drawn in the main thread is shown** (#4108): the items that call user functions
  for their drawing - a load drawn with its user function, a user body, a `NodeUser` - were left out of the drawing
  without a message. With a render window the error is shown once, as a warning `renderer.drawingError` (counted in
  `exudyn.diagnostics.warnings`), and the item is not drawn; where the graphics are built without a window,
  `RedrawAndGetImage(useRaytracer=True)` and `GetGraphicsData` raise it, except an internal error of a drawing, which
  is shown there as well ([drawingErrorMainThreadTest.py](../../python/TestModels/graphics/drawingErrorMainThreadTest.py)).
- **`RedrawAndGetImage(useRaytracer=True)` while the render window runs** (#4109): the script draws the graphics of
  the user functions itself; the call waited for these graphics, which only the script itself could draw, 0.2 s per
  call, showed a timeout warning and left them out of the image.
- **A script that ends with the render window open ends with the exit code of Python** (#4094): 0 at its end, 1 for an
  uncaught error, the code of `sys.exit`; the render thread, still to be joined without `SC.renderer.Stop()`, aborted
  the process at its exit (exit code 0xC0000409 on Windows, 127 in a bash), so a batch run or a CI job saw a failure.
- **`renderer.DisableView(viewID)` closes only the window of its view** (#4169): closing the window of a view 1-3
  stopped the whole renderer, as closing the main window does. `openGL.multiSampling` passes to the window only the
  values it allows, 2, 3, 4, 8 and 16, and switches multisampling on in the context of the window (#4170); the renderer
  deletes its fonts and display lists while its windows still exist, so that a renderer started again in the same
  process begins clean (#4171). The windows of views 1-3 float above other windows only by their own
  `window.alwaysOnTop`, not by that of view 0 (#4204).
- **Render windows that are never shown** (#4177): `exudyn.special.userInterface.hiddenRenderWindow = True` starts the
  OpenGL renderer with hidden windows, which draw as visible ones do; `SC.renderer.RedrawAndGetImage()` reads their
  images, without the display scaling of the system. Such a renderer also starts under
  `EXUDYN_SUPPRESS_UI_WINDOW_OPEN`; it is for image tests of the OpenGL renderer, as `test_rendererImages.py` does.
- **`renderer.SetModelView(zoom=0, ...)` fits the scene** (#4042), as `ZoomAll` does, in the rotation given: zoom and
  center are computed from the scene; the zoom 0 was kept and the image showed nothing of the scene.
- **The `zoom` of `renderer.SetModelView` is half the visible height** (#4132), as the renderers have always drawn
  it: the view shows the model from `-zoom` to `+zoom` around the center point; the description said the visible
  height. Saved views are unchanged.
- **`exudyn.interactive.ShowImage(SC, modelRotation=...)` draws in the rotation given at every call** (#4043), also
  after an earlier image or `renderer.SetModelView`; the rotation stays the one of the view for the following images.
  It went into `openGL.advanced.initialModelRotation`, which sets the view only at the first image of a container.
- **Surface contacts**: a ball crossing the seam of a sphere patch close to its pole no longer falls through the
  surface; a bowl may have its pole at the bottom, as `Examples/demos/marbleSpiral.py` has now (#3889).
- **`AddURDFgraphics`** (`exudyn.robotics.urdfImport`) reads Collada (.dae) visual meshes with the colors of their
  materials, besides STL (#3891).
- **`exudyn.cMath.maxFloat` and `epsFloat`** (#3886): the largest number and the machine epsilon of Exudyn's `Real`,
  e.g. for a bound that is never reached.
- **The heat equation of `ObjectSolidFEM`** (#3916): with `temperatureNodeNumber`, a `NodeGenericODE1` with one
  coordinate per mesh node, the temperatures of the mesh are computed together with the motion - conduction, a heat
  source, convection on faces - and drive the thermal expansion; `CreateSolidFEM(..., initialTemperature=...)` adds
  the node, the static solver with `staticSolver.constrainODE1Coordinates=False` gives the steady state. The new
  material groups `thermalConduction` (`LawThermalConduction`) and `thermalCapacity` (`LawThermalCapacity`) hold the
  conductivity and the specific heat; `StandardMaterial` selects them with the group `'thermal'` and sets them, with
  the thermal expansion, by default ({ref}`sec-theory-solids-heat`,
  [solidHeatEquationTest.py](../../python/TestModels/solids/solidHeatEquationTest.py)).
- **`SolveStatic` with ODE1 coordinates** (#3917): with `staticSolver.constrainODE1Coordinates=True`, the default, the
  ODE1 coordinates keep their initial values also when their equations have a right-hand side, where the solver failed
  before; with `False` they are solved for the steady state. The warning that ODE1 equations are untested is gone
  ([staticSolverODE1Test.py](../../python/TestModels/solvers/staticSolverODE1Test.py)).
- **`ComputeHurtyCraigBamptonModes`**: `computationMode=HCBstaticModeSelection.noStaticModes` gives the eigen modes
  with the boundary nodes fixed, which raised an error (#3913); the interfaces of `FlexibleIE` and `PolynomialIE`,
  `fem.interfaces`, are saved and loaded with the `FEMmodel` (#3914)
  ([hurtyCraigBamptonModesTest.py](../../python/TestModels/ffrf/hurtyCraigBamptonModesTest.py)).
- **Repeatable eigen modes** (#3808): the sparse eigensolvers of `exudyn.FEM` and `ComputeODE2Eigenvalues` start from
  a fixed vector instead of a random one, so that the modes of close eigenvalues, and the reduced models built from
  them, are the same in every run.
- **`exudyn.analysis`** (#3918, #3920), a new package for the analysis methods of a model; its module
  `exudyn.analysis.nonlinear` analyses nonlinear dynamics by simulation, and its functions are also available as
  `from exudyn.analysis import ...`:
  `BifurcationDiagram` simulates a model over the values of a parameter and collects a sensor in a Poincare section -
  stroboscopic at a period, at the upward crossings of a component, or at the maxima -, optionally following a branch
  from one value to the next; `LargestLyapunovExponent` measures the divergence of two neighbouring copies of a model,
  also with constraints and with every solver for them; `ContinuationOfEquilibria` follows the static equilibria over
  a parameter by the pseudo arc length, through limit points such as a snap-through, with the stability and the limit
  and branch points (buckling) along the branch; `PeriodicSolution` finds a periodic solution by shooting, also the
  limit cycle of an autonomous system with its period, with its Floquet multipliers, and
  `ContinuationOfPeriodicSolutions` follows it over a parameter, e.g. a frequency response through its folds, with the
  fold, period-doubling and Neimark-Sacker points along it; `HarmonicBalance` and `ContinuationOfHarmonicBalance`
  find periodic solutions and frequency responses as Fourier series, for every item and with constraints, whose
  Lagrange multipliers are balanced with the motion; `ContinuationOfEquilibria` with `dynamicStability=True` judges an
  equilibrium by the eigenvalues of the linearized motion and finds Hopf points, where a self-excited vibration
  starts, and `FirstLyapunovCoefficient` tells from the exact third derivatives of a symbolic system whether it starts
  gently or jumps, with the amplitude of the limit cycle. `exudyn.signalProcessing.ZeroOneTestForChaos` tells chaotic from
  regular motion by one signal ([bifurcationDiagramTest.py](../../python/TestModels/analysis/bifurcationDiagramTest.py),
  [lyapunovExponentTest.py](../../python/TestModels/analysis/lyapunovExponentTest.py),
  [continuationEquilibriaTest.py](../../python/TestModels/analysis/continuationEquilibriaTest.py),
  [periodicSolutionsTest.py](../../python/TestModels/analysis/periodicSolutionsTest.py),
  [harmonicBalanceTest.py](../../python/TestModels/analysis/harmonicBalanceTest.py),
  [hopfBifurcationTest.py](../../python/TestModels/analysis/hopfBifurcationTest.py); the example
  [frictionBeltChaos.py](../../python/Examples/frictionBeltChaos.py) analyses a friction oscillator on a belt).
- **A kinematic solver** (#1821): `mbs.SolveKinematic` computes the motion that drives prescribe - constraints with a
  time function - at the time points of `simulationSettings.kinematicSolver`, without time integration: the positions
  by Newton, the velocities and the accelerations from the time derivatives of the constraints, and the forces of the
  joints and the drives with the inertia loads (inverse dynamics). Coordinates held by springs or flexible bodies
  follow their static equilibrium. The results go to the sensors, the solution file and the renderer, and as arrays
  for a list of `outputs`; redundant constraints, constraints at velocity level and a degree of freedom without a drive
  are refused with the reason ({ref}`sec-solver-kinematic`; the solver is `exudyn.MainSolverKinematic`). The
  examples [kinematicSolverRigidMechanism.py](../../python/Examples/kinematicSolverRigidMechanism.py) and
  [kinematicSolverFlexibleMechanism.py](../../python/Examples/kinematicSolverFlexibleMechanism.py) (#3921) run it in
  real time with sliders and scopes.
- **Actuator loads** (#1822): when the motion is prescribed where no actuator acts - the boom angle of a crane moved by
  a cylinder, the platform of a parallel robot moved by its legs -, `SolveKinematic(..., actuators, servoConstraints)`
  and `mbs.ComputeActuatorLoads` compute the magnitudes of the actuator loads that produce the motion
  ({ref}`sec-solver-kinematic`; the example
  [parallelMechanismActuatorLoads.py](../../python/Examples/parallelMechanismActuatorLoads.py)).
- **Transmission ratios** (#3924): `SolveKinematic(..., drives=[...])` returns the velocity of each output per unit
  rate of each drive, e.g. the columns of the Jacobian of a serial arm ({ref}`sec-solver-kinematic`).
- **The solid element `ObjectSolidElement`** (#3963): the hexahedra with 8 nodes (Hex8, Abaqus C3D8) and 20 nodes (Hex20,
  the serendipity element of C3D20, also as C3D20R with 2 x 2 x 2 points), the wedges with 6 and 15 nodes (Wedge6,
  Wedge15; C3D6, C3D15) and the pyramid with 5 nodes (Pyramid5, C3D5, the hexahedron collapsed into the apex), the type
  from the number of nodes, geometrically nonlinear on the material items of `ObjectSolidTetrahedron`, with Gauss points
  (of the triangle times the line for the wedges), lumped mass, linear kinematics, mean dilatation and the outputs,
  markers and drawing of the tetrahedron; a material with a history and the heat equation stay with the tetrahedra, a
  surface pressure on the nodes is `LoadSurfacePressure` on a `MarkerNodesSurface` ([solidElementHex8Test.py](../../python/TestModels/solids/solidElementHex8Test.py),
  [solidElementHex20Test.py](../../python/TestModels/solids/solidElementHex20Test.py),
  [solidElementWedgeTest.py](../../python/TestModels/solids/solidElementWedgeTest.py),
  [solidElementPyramidTest.py](../../python/TestModels/solids/solidElementPyramidTest.py)). The default rule of Hex20 is its
  reduced rule of 2 x 2 x 2 points (C3D20R), that of the other types their full rule, without spurious zero-energy
  modes; `enforceFullIntegration` chooses the full rule of every type, `numberOfIntegrationPoints` any rule of the type,
  e.g. the reduced rules of Wedge6 and Wedge15 (#3973, #3982,
  [solidElementReducedIntegrationTest.py](../../python/TestModels/solids/solidElementReducedIntegrationTest.py)). Every
  output of the element works for every type, at the nodes, at the apex of the pyramid and at the integration points,
  and `exudyn.cFEM.MeshNodalOutputs` takes meshes of each of the seven types (#3975,
  [solidElementOutputsTest.py](../../python/TestModels/solids/solidElementOutputsTest.py)). A `FEMmodel` of these types, also
  of several types in one mesh (#3984): `GetSolidElementsByType` gives the elements of each type with their element
  numbers, `GetSolidElements` those of a mesh of one type or of one type given, `GetSolidElementFaces` the faces of
  every type, the mesh generators the surface sets of their node sets for every type; `CreateSolidFEM` adds an
  `ObjectSolidElement` per element of the other types beside the `ObjectSolidFEM` of the tetrahedra, so that
  `ComputeMassAndStiffnessMatrices` and `ComputePostProcessingModes` take such meshes
  ([femModelElementTypesTest.py](../../python/TestModels/fem/femModelElementTypesTest.py)). `GetEmbeddedPoint` finds a
  point in the elements of every type (#3989), with the shape functions of the elements bound as
  `exudyn.cFEM.ShapeFunctions` and their Newton inverse map `LocalPosition`, also in distorted and
  curved elements ([femEmbeddedPointTypesTest.py](../../python/TestModels/fem/femEmbeddedPointTypesTest.py)).
- **`LoadSurfacePressure`** (#3976): a pressure on the faces of a `MarkerSuperElementSurface` of `ObjectSolidFEM` or
  `ObjectGenericODE2`, or of a `MarkerNodesSurface` of point nodes - the nodes of single `ObjectSolidTetrahedron` or
  `ObjectSolidElement` -, triangles of 3 or 6 nodes and quadrilaterals of 4 or 8 nodes, the faces of the hexahedra,
  wedges and pyramids (#3985), with `pressureMode` of `exu.PressureMode`: `Reference`, a constant load
  on the reference faces, or `Follower`, on the deformed faces with the analytic follower stiffness in the Jacobian
  (`computeLoadsJacobian`). The `loadUserFunction` returns the pressure, which the static solver does not scale by
  its load factor. `FEMmodel.GetSolidElementFaceNodes` turns the rows `[element, face]` of `GetSolidElementFaces` into
  the faces of the markers, of one size per marker, by `nodesPerFace` for a surface of triangles and quadrilaterals
  ([solidFEMPressureTest.py](../../python/TestModels/solids/solidFEMPressureTest.py),
  [solidPressureTest.py](../../python/TestModels/solids/solidPressureTest.py),
  [solidQuadPressureTest.py](../../python/TestModels/solids/solidQuadPressureTest.py)).
  On `ObjectFFRF` and `ObjectFFRFreducedOrder` the pressure takes `pressureMode = BodyFixed` only (#3986): the
  faces of the reference configuration turning and moving with the floating frame, for bodies of small deformation,
  with the frame part of the Jacobian by numerical differentiation of the load; `Reference` and `Follower` are
  refused there, as `BodyFixed` on the bodies without a floating frame
  ([loadSurfacePressureFFRFTest.py](../../python/TestModels/ffrf/loadSurfacePressureFFRFTest.py)).
- **A sparse factorization by PARDISO for `exudyn.FEM`** (#3998): `exudyn.solver.SparseFactorization(A, symmetric=...,
  positiveDefinite=...)` factorizes a sparse matrix once with Intel MKL PARDISO, which the user installs (`pip install
  mkl`), ordered by METIS, as symmetric positive definite (Cholesky), symmetric indefinite (with the inertia, for a
  shift-invert) or unsymmetric, and `Solve(B)` solves for many right-hand sides. `ComputeEigenmodes` and
  `ComputeHurtyCraigBamptonModes` take `backend='pardiso'` next to `'native'` (scipy), the default, and `'ngsolve'`, for
  the static modes and the eigensolver: for a Tet10 mesh of 53k coordinates the factorization takes 0.7 instead of 22
  s and 20 eigenmodes 2.6 instead of 37 s, for 209k coordinates 6 instead of 360 s and 18 instead of 410 s, and 466k
  coordinates take 61 s in 11 GB; the modes agree with those of scipy to rounding. The SuperLU factorization of
  `exudyn.FEM` orders by the minimum degree of $A^T + A$, 22 instead of 32 s at 53k coordinates, and reaches 209k
  coordinates in 10 GB, where it ran out of 16 GB; the modes change by rounding
  ([sparseFactorizationTest.py](../../python/TestModels/solvers/sparseFactorizationTest.py)).
- **The chapter {ref}`Finite elements <sec-fem>` of the user manual** (#4002): `exudyn.FEM` has a chapter of its own,
  as robotics has - the `FEMmodel` with its generated and imported meshes, sets, checks, merged and tied meshes and
  exports, the matrices and their solvers, and the bodies of a mesh -, with the pages
  {ref}`Modes and model order reduction <sec-theory-cms>` and {ref}`Solid finite elements <sec-theory-solids>`, which
  were the pages `theoryModal`, `theorySolids` and `theoryFEM` of the chapter Theory and formulations; their
  section labels are kept, the addresses of the pages changed.
- **`LinearSolverType.PardisoMKL` without the refinement of every solve** (#4003): PARDISO refines a solve of the
  static and dynamic solvers (two steps) only after a factorization with perturbed pivots, not in every solve; a solve
  takes a quarter to a half of the time, e.g. 20 steps of a Tet10 cantilever of 61,854 coordinates 7 instead of 26 s,
  500 steps of a chain of 1000 rigid bodies 2.8 instead of 4.9 s; the results change by round-off.
  `simulationSettings.linearSolver.pardiso.parameters = {7: 2}` refines every solve twice, as before.
- **`ObjectSolidFEM` of every element type** (#4068): a mesh of Hex8, Hex20, Wedge6, Wedge15 or Pyramid5 elements is
  one `ObjectSolidFEM` as a mesh of tetrahedra is, the type given by the number of columns of `elementNodes`, with
  `enforceFullIntegration` as in `ObjectSolidElement` and `numberOfIntegrationPoints` any rule of the type; a material
  with a history and the heat equation stay with the tetrahedra and are refused for the other types.
  `CreateSolidFEM` creates one `ObjectSolidFEM` for a mesh of one type - its markers, loads, gravity, nodal outputs
  and surface drawing span the whole mesh - and returns its object number instead of a list of `ObjectSolidElement`.
  The results equal those of
  the single elements to round-off; the Jacobian of a Hex8 block of 2560 elements takes 0.84 of the time of the
  single elements, of a Hex20 block of 320 elements the same, and with `linearKinematics`, whose element matrices the
  mesh computes once, a quarter of it
  ([solidFEMElementTypesTest.py](../../python/TestModels/fem/solidFEMElementTypesTest.py)).
- **The type stubs of `exudyn.cMath`, `exudyn.cUtilities` and `exudyn.cFEM` are in the wheel** (#4069), next to
  those of `exudyn` and `exudyn.symbolic`, so editors and type checkers of an installed Exudyn know their functions.
- **`ObjectFFRFreducedOrderInterface.SaveToFile` and `LoadFromFile` keep the geometric and the parametric stiffening
  and the hyper-reduction** (#4073, #4200), so that a reduced body of a loaded interface takes
  `geometricStiffening=True`, `parametricStiffening=True` or `hyperReduction=True`; files without them load as before
  ([femParametricStiffeningTest.py](../../python/TestModels/fem/femParametricStiffeningTest.py),
  [femReducedSolidForcesTest.py](../../python/TestModels/fem/femReducedSolidForcesTest.py)).
- **`ObjectSolidFEM` of several element types** (#4075): one `ObjectSolidFEM` takes a mesh of elements of several
  types, the rows of `elementNodes` padded with -1 after the nodes of the smaller elements, the type of each element
  given by the number of its nodes; the initial stress and the outputs at the integration points have the points of
  each element in the order of the elements, `numberOfIntegrationPoints` other than 0 must be a rule of every type of
  the mesh, a material with a history is allowed for its tetrahedra.
  The parallel tasks hold elements of about equal cost (integration points times nodes squared); a mesh of one type
  keeps its tasks and its results to the bit. The results of a mesh of Hex8, Wedge6, Pyramid5 and Tet4 and of one of
  Hex20, Wedge15 and Tet10 equal those of one single element per element to round-off
  ([solidFEMMixedMeshTest.py](../../python/TestModels/fem/solidFEMMixedMeshTest.py)).
- **The heat equation of `ObjectSolidFEM` for every element type** (#4080): `temperatureNodeNumber` is taken by a
  mesh of hexahedra, wedges and pyramids and by a mesh of several types, with `convectionFaces` on the faces of each
  type, and `CreateSolidFEM` takes `initialTemperature` for a mesh of any types. One object of seven types gives
  the temperatures, the motion, the initial stress, the data nodes of plastic tetrahedra and the outputs at the points
  and the nodes of one object per type exactly, and the steady conduction through a bar of several types is the exact
  linear profile
  ([solidFEMMixedMeshDataTest.py](../../python/TestModels/fem/solidFEMMixedMeshDataTest.py)).
- **`CreateSolidFEM` creates one `ObjectSolidFEM` for a mesh of several element types** (#4086, #4063): the mesh or an
  element set of any types is one object, its `elementNodes` those of the new `FEMmodel.GetSolidElements(padded=True)`
  - one row per element number, the rows of the smaller elements ending with -1 -, its nodes the mesh nodes of its
  elements in the order of the mesh, so that `convectionFaces`, the faces of `GetSolidElementFaces` and the node
  numbers of `GetSolidElementFaceNodes` fit the object of a whole mesh; it takes every parameter of `ObjectSolidFEM`,
  the heat equation and the data nodes of a history material of the tetrahedra, and draws the surface of all types
  together. `CreateSolidFEM` adds no `ObjectSolidElement` any more and refuses `activeElement=False` for every mesh;
  `CreateSolidTetrahedraFromFEM` is renamed `CreateSolidElementsFromFEM` and adds an `ObjectSolidElement` for an
  element of the other types; `ComputeMassAndStiffnessMatrices` of a mesh of tetrahedra and other types takes
  `numberOfIntegrationPoints=0` only. The displacements, the history and the stresses at the points equal those of one
  object per type to round-off
  ([solidFEMMixedMeshCreateTest.py](../../python/TestModels/fem/solidFEMMixedMeshCreateTest.py)).
- **The dictionary of an item can be written back as it is** (#4081): `mbs.ModifyObject(n, mbs.GetObject(n))` keeps
  the object, as the same calls of the nodes, markers, loads and sensors do. The graphics data of `GetObject` without
  `addGraphicsData=True`, the placeholder `[{'graphicsData': '<not requested>'}]`, is taken by `ModifyObject` and
  `SetObjectParameter` as 'keep the graphics data'; before, it was refused as graphics data without a `'type'`.
  `GetObject(n, addGraphicsData=True)` of an `ObjectKinematicTree` gives the graphics of its links in
  `VgraphicsDataList`, which was an empty list, so that writing it back removed them
  ([itemDictionaryRoundTripTest.py](../../python/TestModels/system/itemDictionaryRoundTripTest.py)).
- **`HistoryLocal` of the solids gives every history variable** (#4084): at the nodes of `ObjectSolidFEM` and at a
  local position of `ObjectSolidTetrahedron`, the variables from the seventh on - the equivalent plastic strain of
  `LawPlasticityJ2`, the branches of `LawViscoelasticMaxwell` after the first, the history of `MaterialSolidUser`
  beyond six - were not computed and held arbitrary values; they are the field of the integration points as the first
  six ([solidPlasticStrainNodesTest.py](../../python/TestModels/solids/solidPlasticStrainNodesTest.py)).
- **`LoadSurfacePressure` on an `ObjectSolidFEM` with data nodes or a temperature node** (#4088): the pressure on a
  `MarkerSuperElementSurface` of a mesh of a history material (plasticity, viscoelasticity) or of the heat equation
  failed at the first solve with an internal error, as the coordinates of the surface included the nodes without ODE2
  coordinates; the same for the coordinates of `MarkerSuperElementCurve`. The pressure on such a mesh is that of the
  elastic mesh, and above the yield stress the uniaxial strain of the hardening law
  ([solidFEMPressureTest.py](../../python/TestModels/solids/solidFEMPressureTest.py)).
- **The outputs at the integration points in the reference configuration with a history material** (#4085):
  `mbs.GetObjectOutputIntegrationPoints(..., ConfigurationType.Reference)` of an `ObjectSolidFEM` or
  `ObjectSolidTetrahedron` with data nodes (plasticity, viscoelasticity, the history of `MaterialSolidUser`) failed
  with an internal error, and with it `InitialStressFromFunction` on such a mesh; the reference configuration is the
  undeformed state with zero history, whatever the initial values of the data nodes (#4110)
  ([solidInitialStressTest.py](../../python/TestModels/solids/solidInitialStressTest.py)).
- **Labels in the render window** (#4101): `controls.Label(function)` of `exudyn.interactive.WindowControls` shows the
  text that `function()` returns, updated after each frame that shows it, or at most once per `period` seconds -
  a speed, a gap, a friction coefficient while the model runs, without a graphics user function.
  `SC.renderer.AddLabel` adds one to the render window, `SC.renderer.SetControlText` sets the text of a label, button
  or slider ({ref}`sec-gui-controls`, [rendererControlsTest.py](../../python/TestModels/graphics/rendererControlsTest.py)).
- **Larger elements of `WindowControls`** (#4102): the column of the buttons, sliders and labels is 0.3 of the window
  wide (was 0.22), each element 0.07 of the window high (was 0.055), and their text 14 points (was 12), set by the new
  argument `fontSize`; a script that wants the former layout passes `columnWidth=0.22, rowHeight=0.055, fontSize=12`.
- **Sliders with a logarithmic scale** (#4103): `SC.renderer.AddSlider(..., log=True)` and
  `WindowControls.Slider(..., log=True)` place the value on the track by its logarithm, each decade equally long, so
  that a range such as 0.1 to 30000 can be set at its low end; `minMax` must be positive (else a `ValueError`), its
  text, `GetControlState` and the user function give the value itself. The mouse wheel moves a slider by 1/100 of its
  track ({ref}`sec-gui-controls`, [rendererControlsTest.py](../../python/TestModels/graphics/rendererControlsTest.py)).
- **Names of the values of a sensor** (#4100): every sensor takes `componentNames`, one name per value, e.g.
  `SensorUserFunction(name='bearing', ..., componentNames=['mu','h0','eps'])`; the legends of the scopes
  (`bearing-mu`) and of `PlotSensor` (`bearing, mu`) show them instead of `bearing[0]` and `bearing, UserFunction0`,
  so that one sensor with several values replaces one sensor per value. Without names the legends are as before; a
  number of names other than the number of values is an error at the start of the simulation
  ([sensorComponentNamesTest.py](../../python/TestModels/graphics/sensorComponentNamesTest.py)).
- **`timeIntegration.realtime.factor` changed during a simulation** (#4097), by a slider or a user function, acts
  from then on: the solver sums the paced time step by step with the factor of the moment. It scaled the whole wall
  time since the start, so that the simulation jumped ahead when the factor grew and stalled when it shrank
  ([realtimeFactorChangeTest.py](../../python/TestModels/solvers/realtimeFactorChangeTest.py)).
- **Summaries end at the end of the first sentence** (#4093): the summary of a module in the lists of modules of the
  reference and the first line of a docstring in the type stubs end there, not at an abbreviation such as `St.`,
  `e.g.` or `nr.`, an ellipsis or a dot product.
- **The graphics data of a body by `GetObjectParameter` and `SetObjectParameter`** (#4095): their descriptions name
  `'VgraphicsData'`, the list of graphics dicts, which both take; they said that it could not be got or set.
- **The type definitions and the items of the reference manual in alphabetical order** (#4121): the enumeration types
  of {ref}`sec-cinterface-typedef` and the items of each kind of the {ref}`sec-item-reference-manual` (after its
  general page; the materials before the laws) are sorted by name.
- **The text of buttons and labels in the middle of the element** (#4123): its capital letters are centered
  vertically in the element; they sat in its upper half, about 12 pixels above the middle of an element of
  `WindowControls`. The text of a slider is in the middle between its upper edge and its knob ({ref}`sec-gui-controls`).
- **A long text of a button, slider or label is drawn in full** (#4124, #4139): a text wider than the element runs
  beyond its frame, which keeps its location, with a halo in the background color and kept inside the window; it was
  cut off at the left edge of the window ({ref}`sec-gui-controls`).
- **A label function of `WindowControls` that raises warns once** (#4125): the error of the function after a frame is
  one warning with the ID and the text of the label, which keeps its text, and is reported again only after the
  function has succeeded; it was a warning after every frame. `UpdateLabels()` raises it
  ([rendererControlsTest.py](../../python/TestModels/graphics/rendererControlsTest.py)).
- **Outputs of connectors in the visualization configuration** (#4120): `mbs.GetObjectOutput(connector, variableType,
  exu.ConfigurationType.Visualization)` computes the output from the markers, the Lagrange multipliers and the data
  coordinates in the visualization state, so that a `graphicsDataUserFunction` draws the forces of the state it shows
  and the solution viewer gets them for the loaded solution. It is available for the spring-dampers
  (`ConnectorSpringDamper`, `CartesianSpringDamper`, `RigidBodySpringDamper`, `LinearSpringDamper`),
  `ConnectorGravity`, `ConnectorDistance`, the joints `RevoluteZ`, `PrismaticX`, `Spherical`, `Generic`, `HelicalZ`,
  `Revolute2D`, `Prismatic2D`, `ObjectJournalBearing` and the contacts of convex primitives (`ContactConvexConvex`,
  `CylinderCylinder`, `CylinderTriangle`, `ConeCone`, `ConeTriangle`, `PrimitiveConvex`); the other connectors and
  `ConstraintEquation` raise a `NotImplementedFeatureError`, `Initial` and `Reference` stay refused for all
  connectors ([connectorOutputsVisualizationTest.py](../../python/TestModels/connectors/connectorOutputsVisualizationTest.py)).
- **Buttons, sliders and labels in raytraced images** (#4127): with `interactive.controls.showInImages` the raytracer
  draws them into the images it makes without the window, `RedrawAndGetImage(useRaytracer=True)`, as OpenGL draws them
  into the saved frames of the window, so that every recorded frame has them with the scopes; only OpenGL drew them.
  The icon bar stays in the saved images of the window only ({ref}`sec-gui-controls`).
- **Smooth text in raytraced images** (#4129): each pixel of a text is the mean of the pixels of the 64-pixel font it
  covers; one sample per pixel lost thin strokes at the usual 8 to 20 pixels, so that the smiley after "Solver
  finished successfully" looked like '@'.
- **A space between the text and the value of a slider** (#4130): `SC.renderer.AddSlider` has the default format
  `'= {:.3g}'` as `WindowControls.Slider`, and a format that starts without a space gets one, e.g. 'stiffness 2.5'
  for `'{:.3g}'`, where the default showed 'stiffness2.5'.
- **The look of the buttons, sliders and labels in `visualizationSettings.interactive.controls`** (#4144, #4147):
  `fontSize` (12), `textColor` and `backgroundColor` are taken by `SC.renderer.AddButton`, `AddSlider` and `AddLabel`
  for what their arguments leave out (None); `left`, `top`, `columnWidth`, `rowHeight` and `rowGap` place the column of
  `exudyn.interactive.WindowControls`, whose arguments of these names default to None, the setting; with the color bar
  of a contour plot shown, `top` must be about 0.5. The text of `WindowControls` is 12 points instead of 14 and the gap
  between its rows 0.005 instead of 0.01 of the window height. `interactive.controls.showInImages` puts the scopes into
  the images with the elements; with False, both are on the screen only ({ref}`sec-gui-controls`).
- **The visualization state after a solve without a render window is the end state** (#4133): `GetObjectOutput`,
  `GetNodeOutput` and the other outputs in `exu.ConfigurationType.Visualization` give the state at the end of
  `SolveDynamic` or `SolveStatic`; only a drawing copied the state of the solver into the visualization state, so they
  gave the state of the last image or of `Assemble`. With a running renderer the visualization state stays the one
  drawn last.
- **The labels in an image without a window show the current values** (#4141): `RedrawAndGetImage(useRaytracer=True)`
  without a window calls the user function of the controls for each label of the view before it draws them (with
  `interactive.controls.showInImages`), so that the labels of `WindowControls` show the state of the image; only a frame of the
  window called them, so such an image showed the texts of the labels when they were added.
- **Moving the buttons, sliders and labels while the window is open** (#4154): `interactive.controls.offset` `[dx, dy]`,
  relative to the window, shifts all elements at every frame, in the window, in the raytraced images and for the mouse,
  so that a script or the settings dialog moves them live; dragging any element with CTRL + left mouse button moves
  all of them. `GetControls()` gives the locations unchanged. The settings `left`, `top`, `columnWidth`, `rowHeight`,
  `rowGap`, `fontSize`, `textColor` and `backgroundColor` of `interactive.controls` act only when an element is added,
  which their descriptions say ({ref}`sec-gui-controls`,
  [rendererControlsTest.py](../../python/TestModels/graphics/rendererControlsTest.py)).
- **The file headers say where Claude Code wrote or changed a file** (#4018): the C++ and Python files created with
  Claude Code since September 2026 carry `AI-use: Implemented by Anthropic Claude Code`, with the author
  `Johannes Gerstmayr (Maintainer / Prompting)`, the files changed with it `AI-use: Modified by Anthropic Claude
  Code`, with the roles of the authors such as `Original implementation`, and a file written by its author with the
  help of Claude Code `AI-use: Assisted by Anthropic Claude Code`; the examples, test models and library modules show
  it in their header.
- **`ObjectFFRFreducedOrder` with the explicit Lie group integration, described and tested** (#4164): on
  `NodeRigidBodyRotVecLG` (`ObjectFFRFreducedOrderInterface(..., rigidBodyNodeType=exu.NodeType.RotationRotationVector)`)
  the explicit solvers with `explicit.useLieGroupIntegration = True` integrate the reduced body as they do the rigid
  body; a tilting rotor follows the one on Euler parameters to round-off ({ref}`sec-explicitsolver-liegroup`,
  [ffrfGeometricStiffeningTest.py](../../python/TestModels/ffrf/ffrfGeometricStiffeningTest.py)).
- **The table of a solid element type: `exudyn.cFEM.ElementTypeInfo(numberOfNodes)`** (#4176): the name and the
  element of Abaqus, the natural coordinates of the nodes, the faces, the integration points of the default, the full
  and the allowed rules and of the mass, and whether plasticity and a history are allowed, as `ObjectSolidFEM` and
  `ObjectSolidElement` use them ({ref}`sec-exudyn-cfem`).
- **`GeneralContact` with friction and the implicit solvers, described and tested** (#4206): generalized-alpha and
  `TrapezoidalIndex2` agree with RK44 for sphere-sphere and sphere-triangle contact, ANCFCable2D against circles and
  spheres on a cable, within the accuracy of their step; the manual says what is limited instead of "under
  development": the implicit solvers end a contact where its force stops pressing ({ref}`sec-overview-advanced-contact`,
  [generalContactImplicitFrictionTest.py](../../python/TestModels/contact/generalContactImplicitFrictionTest.py)).

### Errors that say more

- **The solvers warn about combinations that likely converge badly** (#3981): at the start, the static solver and the
  implicit time integrators warn about a `LoadSurfacePressure` with `pressureMode` `Follower` or `BodyFixed` and about a
  `LoadDistributed` with the `Centrifugal` field (#3991) while they do not compute the Jacobian of the loads
  (`timeIntegration.computeLoadsJacobian = 0`, the default), saying what to set;
  `simulationSettings.convergenceWarnings = False` switches these warnings off ({ref}`sec-solver-convergencewarnings`,
  [convergenceWarningsTest.py](../../python/TestModels/solvers/convergenceWarningsTest.py)).
- **Hex20 elements with spurious modes** (#3992): `CreateSolidFEM` and `FEMmodel.ComputeMassAndStiffnessMatrices` warn
  (`FEM.hex20SpuriousModes`) about the Hex20 elements with the default reduced rule of 2 x 2 x 2 points that have a
  neighbour across a face in fewer than two of their three directions - a single element, a row of elements one element
  thick in two directions -, where the rule leaves spurious zero-energy modes, and recommend
  `enforceFullIntegration=True`
  ([solidElementReducedIntegrationTest.py](../../python/TestModels/solids/solidElementReducedIntegrationTest.py)).
- **Nonlinear snapshots that move the clamped interface of the basis** (#4107): `FEMmodel.ComputeNonlinearSnapshots`
  warns (`FEM.snapshotsMoveClampedInterface`) when its snapshots move the interface at which a basis of
  `frame='firstInterface'` is clamped - with `interfaces=[]` the loads are balanced by inertia relief -, as their
  rigid-body motion becomes soft modes of the enriched basis (a mode of 7 rad/s and twice the deflection of a spin-up
  beam); the default `interfaces=None` clamps that interface
  ([femEnrichedBasisTest.py](../../python/TestModels/fem/femEnrichedBasisTest.py)).
- **A restitution coefficient of zero** with the impact model `GonthierCarvalhoMartins` (in
  `ObjectConnectorCoordinateSpringDamperExt` and the contact items) is refused at `Assemble` also with
  `exu.special.exceptions.parameterRangeChecks=False`; the damping divides by it (#3898).
- **The explicit solvers stop at coordinates that are not finite** (#3849): a step that gives nan or infinite
  coordinates or velocities - a nan of a load or a user function, a step beyond the stability limit at the minimum step
  size of DOPRI5 - stops `SolveDynamic` with a `SolverError`, as the implicit solvers do; before, the fixed-step solvers
  continued with nan and returned success.
- **`computeMassMatrixInversePerBody` with bodies that share a node** (#4062): the explicit solvers add the inverse
  mass matrices of the bodies, which is wrong where two bodies share a node - two mass points on one node, the single
  elements of a mesh, one `ObjectSolidFEM` per element set or type on the nodes of one mesh -, and gave wrong motions
  without a message (63 percent off for three objects of a bar of Hex8, Wedge6 and Pyramid5); such bodies are refused
  at the start with the coordinate, its node and the two objects; a shared coordinate fixed or prescribed by an active
  `CoordinateConstraint` to the ground is allowed - two objects clamped at their common nodes -, as the solver sets it
  itself (#4111). One `ObjectSolidFEM` of a mesh of several types with
  `lumpedMass` gives with the inverse per body the motion of the system inverse to round-off (RK44), and the static,
  implicit and explicit solutions of such a mesh equal those of one object per type
  ([solidFEMMixedMeshSolversTest.py](../../python/TestModels/fem/solidFEMMixedMeshSolversTest.py)).
- A **setting name that a settings structure does not have** raises an `AttributeError` that names the structure and the
  setting meant (#3787): for a former name under its new group, as `simulationSettings.solution.writeSolutionToFile`,
  the current name `simulationSettings.solution.file.write`; for a name of another group that group; otherwise the
  closest names. The former names themselves keep working with their `DeprecationWarning`.
- A **mass matrix without mass on some coordinates** - a beam with `crossSectionInertia=0` - stops
  `ComputeODE2Eigenvalues` and the explicit solvers with an error that names the coordinates and their nodes (#3790),
  also with constraints projected into their nullspace; the warning of the implicit solvers that the initial
  accelerations cannot be computed names the coordinate and its node (#3820).
- **`CreateRevoluteJoint`, `CreatePrismaticJoint` and `CreateSphericalJoint` between planar bodies** raise a
  `ValueError` that names `ObjectJointRevolute2D`, `ObjectJointPrismatic2D` and `CreateGenericJoint` with
  `constrainedAxes` (#3817); the joints of 3D bodies gave a singular Jacobian there.
- A **sensor with an output variable its item does not have** names the available ones; `SensorSuperElement` names
  its mesh node and object the right way round, and `SensorObject` on a superelement such as `ObjectGenericODE2` names
  `SensorBody` and `SensorSuperElement` (#3818, #3819).
- **`ComputeLinearizedSystem` of a system with constraints** warns (`solver.constraintsIgnored`) that M, K, D leave
  them out, unless they are asked for (#3821).
- The **constraint drift messages of `TrapezoidalIndex2`** say that it is the generalized-alpha solver with Newmark and
  index 2 constraints, whose settings are in `timeIntegration.generalizedAlpha`, and that
  `mbs.SolveDynamic(..., index2CheckConstraints=False)` switches the check off (#3791).
- **Rigid interfaces that share nodes** - `RBE2`, `PolynomialIE` and `allBoundaryNodes` of
  `ComputeHurtyCraigBamptonModes`, and `ComputeHurtyCraigBamptonModesNGsolve` - raise a `ValueError` that names the
  interfaces and the nodes (#3793): a shared node cannot follow the rigid motions of two interfaces.
- **Interface nodes on a line or at one point** - which do not determine a rotation - raise an error that names the
  interface in `ComputeHurtyCraigBamptonModes` (RBE2, RBE3, FlexibleIE, PolynomialIE) and in `MarkerSuperElementRigid`
  at `Assemble` (#3793), also for a line that is not along an axis; RBE2 gave a zero or a dependent static mode
  without a message, RBE3 a singular factorization.
- `robotics.special.StiffnessManipulability` with a **singular joint stiffness matrix** returns the Cartesian
  stiffness matrix of `singularWeight`, as documented, instead of failing with a `NameError` (#3805).
- `processing.Minimize` with `storeFunctionValues=False` and `showProgress=True` shows its progress instead of
  failing, `GeneticOptimization` with `numberOfGenerations < 1` and `robotics.mobile.MobileKinematics` with a
  `wheeltype` other than 0 and 1 raise a `ValueError` (#3805).
- **The `triangleMesh` and `faceColors` of `ObjectSolidFEM`** are checked at `Assemble` also without the heat equation
  (#4070), as for the reduced bodies; a wrong row was accepted and drawn wrong before.
- **`ObjectFFRFreducedOrder` refuses `geometricStiffnessMatrices` together with `parametricStiffnessMatrices`** at
  `Assemble` (#4071): both contain the stiffening of the spin, which was added twice; `CreateFFRFReducedOrderObject`
  refuses the combination already.
- **`AddObjectFFRFreducedOrder(parametricStiffening=True)` checks the fit as `FEMmodel.ComputeCampbellDiagram` does**
  (#4162): a `fem.parametricStiffening` whose `rotationAxis` is not 0, 1 or 2 - an edited or loaded dict - is refused
  with a `ValueError` that names the axis; before, the object took the axis -1 as z and failed on 3 with an
  `IndexError`. The Campbell diagram names the two axes when the fit belongs to another one
  ([femParametricStiffeningTest.py](../../python/TestModels/fem/femParametricStiffeningTest.py)).
- **`CreateSolidFEM` refuses `activeElement=False` for the elements of an `ObjectSolidFEM`** (#4072), which are always
  active and ignored it; a mesh of several types without tetrahedra gives inactive `ObjectSolidElement` as before.
- **The exception of a failing user function keeps its traceback on Python 3.11** (#4038): the `__cause__` of the
  `ModelError` shows the line of the user function that failed, as on Python 3.12 and later.
- **The curve contacts with planar bodies check their plane at Assemble** (#4231): `ObjectContactCircleCurve` with both
  markers on planar bodies (`ObjectRigidBody2D`, `MarkerBeamCurve` on `ObjectANCFCable2D` or
  `ObjectBeamGeometricallyExact2D`) refuses a `circleAxis` not along z, `MarkerBeamCurve` on the planar beams a
  `director` not along z, and `MarkerRigidCurve` on a planar body a curve that leaves z = 0; before, the gap was wrong
  and the force along z was dropped without notice. A disc on planar beams is
  [contactCurvePlanarBodiesTest.py](../../python/TestModels/contact/contactCurvePlanarBodiesTest.py).

### What changed behind the scenes

**The Jacobians of connectors on body markers contain the derivative of the marker velocities by the coordinates**
(#4319): full Newton converges on stiff damped spring-dampers between rotating bodies (serialRobotTSD.py diverged
before); the Jacobian of such a connector takes up to 1.6 times as long, which modified Newton, the default, hardly
computes.

**The torque Jacobians on NodeRigidBodyRotVecLG are taken by the local rotation increment** (#4332), the composition
with which the solver updates the node: the rotation rows of rigid connectors and of `MarkerNodeRigid` agree with the
numerical Jacobian, and full Newton needs fewer iterations on stiff rotational springs between such nodes.

**The graphics data of a system is double buffered** (#4178): the renderer builds the primitives of an update into a
second buffer and exchanges the two at the end, after the frame that reads the old one; a frame, `GetGraphicsData` and
`RedrawAndGetImage(useRaytracer=True)` from Python while a window runs never see a half-built scene. The texts of a
build live in one character array instead of an allocation per text, and the 6-node triangles and quadratic lines are
split into flat ones once per build and kept for every view and frame of it, instead of once per view and frame.

**Rigid bodies are drawn as instances of their meshes** (#4179): the triangles of the graphics of a rigid body, a mass
point, a ground object or a link of a kinematic tree are kept in body coordinates and immutable; an update records the
position and rotation of the body instead of copying and transforming every triangle, and the OpenGL renderer draws the
body from a display list of its mesh, compiled once, with the transformation of the body. A frame of 1000 bodies with
1000 triangles each takes a third of the time; the raytracer, `GetGraphicsData` and the frames with shadows,
transparency, clipping or a selection flatten the instances and draw as before.

**The OpenGL renderer is an object** (#4180): the static GLFW client of the C++ is one renderer object with the views
as objects of their own, GLFW and the render thread behind a small platform class, and the window callbacks find their
view through the window; nothing visible changes, the Python interface and the images are the same.

**The keys of the render window are a table** (#4181): one row per binding in the C++ (key, modifiers, action), the
mouse state of each view window is its own, so that a drag in one window does not change the mode of another; the
generator of the key bindings pages compares the table with the documented bindings. The only visible changes: CTRL+N
shows the nodes when it shows their numbers, as the other five keys of this kind do, and the status messages of the
item numbers are uniform.

**The overlays of the render window are one kind of drawing** (#4182): the scopes, the buttons, sliders and labels and
the icon bar are built as the same list of pixel primitives and drawn by one function of the renderer; the static
overlay and the sensor traces are built in a file of their own. Nothing visible changes.

**The OpenGL renderer and the raytracer stand behind one interface** (#4183): the render window asks the backend of a
view for its frame - the OpenGL code, moved into a class of its own, or the raytracer, whose image the window shows as
a texture of the view; the raytracer makes no OpenGL call itself. Nothing visible changes.

**The render thread and the script share their data by rules** (#4184): the renderer draws every frame from a copy
of the visualization settings taken before it, so a setting the script changes while a frame is drawn takes effect
with the next one; the state of a view (`SC.renderer.GetState`, `SetState`) is locked while a frame is drawn; a
renderer that cannot start - no OpenGL context, no window - raises an Exudyn error instead of ending Python. With the
multi-threaded renderer, a graphics user function is evaluated once per frame: the render thread no longer loses a
timer tick (15.6 ms on Windows) per frame waiting for it (#4208).

**The small shapes are instances of shared unit meshes** (#4185): a cylinder, a cone or a cube drawn for a node, a
marker, a joint or a load is one scaled instance of a unit cylinder, cone or cube that the renderer keeps for the
process, instead of a mesh tessellated for every item in every update. The shapes are the same to round-off; a frame
with many such shapes draws faster.

**The renderer refactoring is complete** (#4186): the experimental switch `exudyn.special.renderer.useMeshInstances`
of the transition is removed - the bodies are always drawn as instances of their meshes; `exudyn.special.renderer`
keeps the counts `numberOfMeshes` and `numberOfMeshDisplayLists` for tests. How the renderer works inside is
`docs/dev/internals/renderer.md`.

**The modern renderer, first step** (#4187): a developer build option, `exudev build --modern-renderer`, compiles
the first part of a new renderer on sokol_gfx next to the OpenGL 1.x renderer; `exudyn.special.renderer.hasModernRenderer`
says whether a build has it and `exudyn.special.renderer.ModernRendererSelfTest()` tests it. A shipped build is
unchanged.

**The modern renderer draws** (#4188, #4189): in a build with it, `exudyn.special.renderer.useModern = True` before
`SC.renderer.Start()` draws the views with the modern renderer - the bodies as instances of their meshes, the
primitive arrays, textures, contour colors, edges and lines, the four lights per pixel; texts, the overlays and
picking are still drawn by the OpenGL renderer, and highlight, clipping and shadows are not drawn yet. Below OpenGL
4.1 the OpenGL renderer draws, with a warning.

**The modern renderer draws texts, overlays, highlight and clipping and picks** (#4190, #4191): the texts from an
atlas of the bitmap font, the static overlay (computation info, coordinate system, color bar) and the scopes,
controls and icon bar; the highlight of an item and of a selection as the OpenGL renderer colors it; the clipping
plane cuts every face exactly where the OpenGL renderer drops whole triangles; a click selects the item from an ID
image of the scene. `exudyn.special.renderer.SelectAt(x, y)` selects the item at a pixel for tests. Shadows and the
image export of the modern renderer are still to come.

**The modern renderer is the default on Windows and Linux** (#4194): it draws everything the OpenGL 1.x renderer
draws, now also the normals of `openGL.drawFaceNormals` and `drawVertexNormals` and the flat shading of
`openGL.advanced.shadeModelSmooth = False`, and is chosen
unless `exudyn.special.renderer.useModern = False` is set before `Start()`; the OpenGL 1.x renderer stays as the
fallback, automatically where no device or no OpenGL 4.1 context can be made.
`exudev build --no-modern-renderer` builds without it. The image test of the renderer compares each renderer with
its own references.

**The modern renderer draws with Direct3D 11 on Windows** (#4195): the default build on Windows draws through
Direct3D 11 instead of OpenGL - on the GPU, or on WARP, the software rasterizer of Windows, where there is no GPU
(a remote desktop, a virtual machine) or `exudyn.special.renderer.useSoftwareDevice = True` asks for it;
`exudyn.special.renderer.modernBackend` tells the backend. The OpenGL 1.x renderer stays the fallback and draws
with `useModern = False` as before. The lines of the scene are quads of their width (`openGL.lineWidth`,
`sensors.traces.lineWidth`) on every backend, smoothed by `openGL.advanced.lineSmooth` (#4210).
`exudev build --modern-gl` builds the modern renderer with its OpenGL backend on Windows; the
shaders are compiled from one source by sokol-shdc, a development tool the build does not need.

**The modern renderer draws shadows, sorts transparent faces and exports images of any size** (#4192, #4193): a light
with `shadow > 0` casts its shadow from a shadow map of `openGL.advanced.shadowMapResolution` pixels, rounded to a
multiple of 256 up to 4096, on which the soft shadows work (#4270); the
transparent faces of a system are sorted including the bodies; `exportImages.imageSize` sets the size of an exported image and of
`RedrawAndGetImage()` independent of the window. The PNG of an exported image is written in a worker thread by both
renderers, so a recording slows the simulation less.

**The modern renderer sorts transparent faces always and draws the back-face color and the fog of the raytracer**
(#4213): a face, sphere or body with an alpha below 1 is drawn sorted by its depth without
`openGL.advanced.depthSorting`, which only switches the OpenGL 1.x renderer; `raytracer.advanced.backFaceColor`
colors the faces seen from behind and `raytracer.globalFogDensity` and `globalFogColor` draw the fog of the
raytracer.

**The modern renderer draws the materials of the raytracer** (#4214): a face whose color selects a material
(`graphics.material.steel`, `[1,0,0,graphics.material.indexChrome]`, any material of `SC.renderer.materials`)
has its base color, alpha, highlights and emission, and its reflectivity mixes in
`raytracer.advanced.backgroundColorReflections`; the OpenGL 1.x renderer still draws such faces black.

**The modern renderer draws soft shadows** (#4215): a light with `shadow > 0` and `lightRadius > 0` casts a shadow
with the penumbra of the light disk of the raytracer, while `raytracer.lightRadiusVariations > 1` (the defaults
0.1 and 12 give soft shadows; `lightRadius = 0` the hard ones).

**The shadows of the modern renderer stay sharp when zooming in** (#4216): the shadow map of a light is fitted to
the part of the scene the view sees and snapped to its texels, so that zooming in gives finer shadows and moving
the view does not let them flicker.

**The modern renderer filters textures** (#4218): textures get mipmaps and anisotropic filtering, so that a
pattern seen from far or at a grazing angle shows no moire; the tiles of a checkerboard (`TextureFlags.Nearest`)
keep their sharp texels with edges smoothed over a pixel.

**The shadows of the modern renderer are attached and sharp** (#4219): the shadow of a positional light no longer
vanishes near the object that casts it; the shadow map of a light is split into up to three cascades along the
depth of the view, fitted to the part of the scene's box the view sees, so that a close-up gets sharp shadows; the
bias of the map is a length at the surface, so that a model in millimeters or in kilometers is shadowed as one in
meters; soft shadows stay sharp at a contact.

**A transparent scene of large meshes draws twice as fast in the modern renderer** (#4226): the transparent
triangles are sorted by a radix sort (the Panda performance test with 4 robots, 500k triangles: 29 instead of 13
frames per second with `facesTransparent`).

**The graphics card sorts the transparent triangles on Direct3D 11 and Metal** (#4233): the same order and image as the
sort on the CPU, which OpenGL keeps; a scene of 500k transparent triangles draws at 50 instead of 32 frames per second.
`exudyn.special.renderer.sortOnGpu = False` sorts on the CPU with every backend.

**`RedrawAndGetImage()` returns in the time of a frame** (#4227): the image of a started renderer, also with a hidden render window (`exudyn.special.userInterface.hiddenRenderWindow`), is drawn at once instead of at the next update of the window: 16 ms instead of 250 ms (modern renderer) or 110 ms (OpenGL renderer) for a simple scene, faster than the raytracer.

**Images without Start() with the modern renderer** (#4230): on Windows (Direct3D 11) and macOS (Metal) `SC.renderer.RedrawAndGetImage()` draws the image in the calling thread without a window and without `Start()`: about 1 ms per image for a simple scene after the first, which sets up the device; the same image as a started hidden window. With OpenGL it raises an error that says to start the renderer.

**A large scene draws with the depth precision of a small one** (#4232): in the model-centric perspective view the near plane is at least 0.001 of the scene, at most half the distance of the eye, instead of at least 0.1 for scenes larger than 100; a scene scaled by 1000 now gives the same image, also its shadows (all renderers and the raytracer).

**ZoomAll fits a perspective view** (#4240): in the model-centric perspective view (`camera.perspective` > 0) ZoomAll and the zoom to an item fit the zoom and the center to the points of the scene with their depth, so that the part towards the eye, drawn larger, stays in the window; before, the fit of the box left the near end of a long or oblique scene out. A perspective scene fitted by ZoomAll, also at the start with `autoFitScene`, appears smaller and centered differently; the orthographic view is unchanged.

**No stripes of shadow on faces lit at a grazing angle** (#4241): the modern renderer caps the slope of a face in the bias of its shadow at 20 instead of 5, so that a face nearly parallel to the light shadows itself no more, and the shadow map of a directional light has its texels in steps relative to the size of the scene, so that a scaled scene gets the same shadows.

**The shadows of the OpenGL 1.x renderer at every size of the scene** (#4242): `openGL.advanced.shadowPolygonOffset` is an offset in units of the depth resolution (10 times the value), no longer multiplied by the size of the scene, so that a scene scaled by 1000 draws the same shadows; before, a large scene lost the shadows of faces on themselves and along edges, a small one showed more of them. A directional light casts its shadow volumes along its direction instead of from a point at 200 times the size of the scene.

**The representations of the settings and of `exudyn.special`** (#4244, #4245): `print(simulationSettings.solution)`,
of every settings structure, lists the members first and then each substructure with its members indented below its
name; `print(exudyn.special)` indents the groups of `special.solver`, and `print(exudyn.special.renderer)` also shows
its read-only values (`hasModernRenderer`, `modernBackend`, `numberOfSamples` and the counts of meshes).

**`exudyn.special` as a dictionary** (#4254): `exu.special.GetDictionary()` returns the flags that can be set, by
group (`solver`, `exceptions`, `userInterface`, `renderer`, `deprecations`), as a nested dictionary, and
`exu.special.SetDictionary(d)` sets those named in `d`, as `exu.config` does.

**`exudyn.special.renderer.numberOfSamples`** (#4236): the samples per pixel the renderer got at its last start; with OpenGL it may be less than `openGL.multiSampling` asks for, e.g. none in a virtual display such as Xvfb.

**Images of views without a window with the modern renderer** (#4234): `SC.renderer.RedrawAndGetImage(viewID=v)` of a view enabled with `EnableView(v, createWindow=False)` is drawn offscreen at the size of `view*.window.renderWindowSize`, as fast as the main view, e.g. for the cameras of a robot (`robotCamerasTest.py`); before, it waited for the timeout and returned an empty image.

**The raytracer finds the shadows of distant objects under a directional light** (#4224): an object far from the surface it shadows, e.g. a spiral high above the floor, casts its full shadow; before, only the part of it close enough to the surface was found.

**The soft shadows of the modern renderer under low and large lights** (#4222): a light with a radius low at the
side casts its shadow, a thin object far above the floor casts a smooth penumbra instead of holes and grain, and
the penumbra of a large light is as wide as the raytracer's; the shadow maps of all lights share one atlas, and
the renderer starts faster on Windows (1 s instead of 1.5 s).

**`graphics.Transform` scales texts, lines and circles** (#4217): `scale` moves the position of a text and the
points of a `Line` and scales the radius of a circle, as for the other graphics data.

**The modern renderer draws with Metal on macOS** (#4196): the default build on macOS has the modern renderer and
draws through Metal, as Windows draws through Direct3D 11 (`exudyn.special.renderer.modernBackend` is `'metal'`);
`exudyn.special.renderer.useModern = False` brings back the OpenGL 1.x renderer.

**The raytracer skips what lies before the near plane** (#4225): a camera ray starts at the near plane, so that dense
meshes between the camera and its near plane (`camera.nearFarPlaneOffset`), e.g. the gripper next to a camera on a
robot hand, cost no time: 0.05 instead of 3 s for an image with four tori of 256 x 64 tiles before the near plane
([raytracerNearPlaneBenchmark.py](../../python/PerformanceModels/raytracerNearPlaneBenchmark.py)); the image is the same.

(sec-revisions-1-14)=
(sec-revisions-after-1-13)=
## Version 1.14

A feature release on the new base of 1.13. Its main parts:

- **Nonlinear solids and materials as items**: the geometrically nonlinear tetrahedra `ObjectSolidTetrahedron` and
  the mesh `ObjectSolidFEM`, on material items - St. Venant-Kirchhoff, Neo-Hooke, Mooney-Rivlin, user laws in Python
  or symbolic - with plasticity, viscoelasticity, thermal expansion, initial stress, surface pressure and distributed
  loads.
- **The package `exudyn.FEM`** with mass and stiffness matrices without NGsolve, and **interface elements** between RBE2
  and RBE3 that join reduced bodies - and a reduced body to a nonlinear one - by a joint or an elastic layer.
- **Curves and surfaces**: curve markers on rigid bodies, beams and superelements with `ObjectJointCurve` - sliders,
  roller coasters, bodies on flexible rails -, surface markers on rigid bodies, plates and meshes, and the contacts of
  spheres, circles and tubes with them.
- **3D beams**: `ObjectANCFBeam` with 3 nodes and a precurved reference, beams along curves of `curves.CurveBuilder`,
  sections from a material, tubes and beams lying on each other.
- **Contact between primitive shapes**: spheres, cylinders, cones, capsules, convex polytopes and triangles, hollow
  shapes, rolling and drilling resistance, bristle friction, plastic contact with adhesion, a lubricated journal
  bearing, and the contact forces drawn.
- **Robotics, revised**: the kinematic chain, the analytic and numerical inverse kinematics and the inverse dynamics
  in C++, Cartesian paths and blending, control with friction and end stops, the URDF import with collision shapes, the
  collision check, path planning and navigation, and more robot models.
- **Solvers**: the implicit Runge-Kutta solvers in C++ (`TrapezoidalGGL`, `LobattoIIIA4`, `LobattoIIIC4GGL`, `Radau3`,
  `Radau5`) with automatic step size, the output at exact write times, analytic Jacobians and multithreading for
  medium-sized models, MKL PARDISO, and the solution in memory.
- **`exudyn.diagnostics`**: what happened in a run - events, warnings and deprecations, counted and recorded.
- **User items and the symbolic system**: `ObjectUserBody`, `NodeUser`, `ObjectConnectorUser`, `ObjectJointUser`,
  `ObjectGenericDAE`, the user markers, the package `exudyn.symbolics` with `SymbolicSystem`, its own solvers and the
  export of the equations to C++.
- **The renderer**: the icon bar, scopes, buttons and sliders, textures, a ruler, stored configurations, and a faster
  raytracer with soft shadows and glossy reflections.
- **Reproducible results**: the portable math functions of `exudyn.cMath` give the same results on every platform.

Many of the changes below change results. Where a change concerns an item or function new in 1.14, it is not listed
as a change: what is described is how the item works now.

### What can break a script

#### FEM and solids

- **`exudyn.FEM` is a package** (#3725) of the topic files `FEMcore` (the class `FEMinterface`), `mesh`, `misc`,
  `importers`, `ngsolveInterface`, `CMS`, `FFRF` and `nonlinear`; `FEMinterface` keeps all its methods, and
  `from exudyn.FEM import ...` works as before. A script that imported a file of the package by its path, rather than
  `exudyn.FEM` by its name, imports `exudyn.FEM` now.
- **`exudyn.FEM` without the old formats** (#3721): the module needs SciPy and says so at the import; the NPY file
  format of NumPy 1.x is no longer read or written by `SaveToFile` and `LoadFromFile` of `FEMinterface` and
  `ObjectFFRFreducedOrderInterface` - NPZ is the default -, so an old `.npy` file is loaded with Exudyn 1.13 and
  NumPy 1.x and saved again as NPZ. Removed with the old internal sparse format of before 1.8.69: `useOldCSRformat`,
  `CSRtoScipySparseCSR` and `ScipySparseCSRtoCSR` (the matrices are SciPy CSR matrices; `SparseTripletsToScipySparseCSR`
  converts triplets), `ConvertDenseToCompressedRowMatrix` (`scipy.sparse.csr_matrix`),
  `AddEntryToCompressedRowSparseArray`, `CSRtoRowsAndColumns` (`.shape`), `MapSparseMatrixIndices`, and the checks
  `scipyInstalled`, `WarnNumpy2`, `CheckForSciPyAndWarn`, `CheckForSciPyAndError`, `CheckForSciPyMatrix`. The argument
  `forceVersion` of `FEMinterface.LoadFromFile` is ignored.
- **Internal names of `exudyn.FEM` removed** (#3727), with what to use: `VectorDiadicUnitMatrix3D`
  (`np.kron(v, np.eye(3)).T`), `CyclicCompareReversed`, `FileNameToMode`, `ConvertHexToTrigs` and `ConvertTetToTrigs`
  (`FEMinterface.VolumeToSurfaceElements`, `GetSurfaceTriangles`), `ResortIndicesOfCSRmatrix`,
  `ResortIndicesOfNGvector` and `ResortIndicesExudyn2NGvector` (`ImportMeshFromNGsolve` sorts),
  `PostProcessingModesToStorage` and `PostProcessingModesFromStorage` (`FEMinterface.SaveToFile`, `LoadFromFile`),
  `Tet4`, `FiniteElement` and `MaterialBaseClass` (`ComputePostProcessingModes`; `ObjectSolidTetrahedron`,
  `ObjectSolidFEM` and the material items), and `FEMinterface.CheckConsistency`, which only printed. The default
  arguments of the functions of `exudyn.FEM` that were lists are tuples.
- **Tetrahedra from NGsolve** (#3528): `FEMinterface.ImportMeshFromNGsolve` stores the elements as `Tet4`
  (`meshOrder=1`) or `Tet10` (`meshOrder=2`) in the node order of Abaqus C3D4 and C3D10, the corners positively
  oriented, and `elementSets` has one set per material of the mesh, named as the material; with `meshOrder=2` the
  elements were the four corners as `Tet4` before. `VolumeToSurfaceElements` gives outward triangles for tetrahedra of
  either orientation; those of Abaqus meshes pointed inward.
- **The surface of hexahedra points outward** (#3758): `FEMinterface.VolumeToSurfaceElements` orients the triangles of
  `Hex8` and `Hex20` elements by the sign of the volume of each element, as for the tetrahedra; before, all triangles
  of a hexahedral mesh in the node order of Abaqus C3D8 and C3D20 pointed inward, and the renderer lit their back side.
- **The weights of Tet10 interfaces** (#3730): `FEMinterface.GetNodeWeightsFromSurfaceAreas` takes the 6-node
  triangles of a quadratic mesh, a corner $A/19$ and a mid node $16A/57$ of each triangle, for every source of the
  mesh. Before, the mid nodes of an interface of `CreateTetrahedralBlockMesh` or of the Abaqus import had weight 0, and
  those of the NGsolve import $A/4$ of each face from its split into 4 flat triangles. Models with RBE3 modes or with
  `MarkerSuperElementRigid` on a Tet10 interface change: a cantilever under an end moment by these weights rotates its
  end face as the beam to 0.2 percent instead of 5 percent.
- **The stresses of Tet10 meshes in reduced bodies** (#3748): `FEMinterface.ComputePostProcessingModes` evaluates the
  strains of the quadratic shape functions at the ten nodes of each Tet10, averaged at the nodes, and computes all
  modes at once. Before, it took the corner tetrahedra: the mid nodes had zero stress and the variation within an
  element was lost - in a wall of one element, about half the stress. Stress and strain contours of Tet10 models of
  `ObjectFFRFreducedOrder` change; they agree now with those of `ObjectSolidFEM` on the same mesh.
- **`ComputeHurtyCraigBamptonModes` checks its weights** (#3722): `boundaryNodesWeights` that do not fit
  `boundaryNodesList` raise a ValueError; the check never ran, and wrong weights failed later with an IndexError or
  gave wrong modes.
- **`MarkerSuperElementRigid`: the translation of `localHT` turns with the interface** (#3621): it is a point fixed to
  the interface - a joint or a lever arm away from the weighted position of the mesh nodes; before, it was a shift in
  the frame of the superelement, which on `ObjectSolidFEM` stayed fixed in space. `offset` is deprecated (removed in
  2031) and sets this translation; `CreateFFRFReducedOrderObject` takes `superElementRigidMarkersLocalHTs` only. Models
  with an offset on `ObjectFFRFreducedOrder` change by the elastic rotation of the interface times the offset.
- **`MarkerSuperElementRigid`: the rotation** (#3451, #3606, #3611, #3613): the angular velocity and the rotation
  Jacobian are the rate of the rotation now, with the transposed tangent operator: the alternative approach is stable
  at large deformation of an interface, where it could gain energy and fail before; results of models with the marker
  in a joint change in second order of the marker rotation. The new parameter `rotationMode` chooses the rotation (see
  *What is new to use*); `useAlternativeApproach` (forwarding to `rotationMode`), `rotationsExponentialMap` and
  `rotationMode = Standard` are deprecated.
- **Superelement markers with weights that do not sum up to 1** (#3450): the position of such a
  `MarkerSuperElementPosition` follows the floating frame like that of `MarkerSuperElementRigid`; a changed
  `weightingFactors` takes effect without a new Assemble.
- **The markers on superelements depend on their mesh nodes only** (#3532, #3614): a connector, joint or load on
  `MarkerSuperElementPosition` or `MarkerSuperElementRigid` - on `ObjectSolidFEM`, `ObjectGenericODE2` and `ObjectFFRF` -
  is differentiated by the coordinates of the mesh nodes of the marker and of the reference frame only, and the marker
  Jacobians of `mbs.ComputeItem` have these columns; much faster, e.g. a torsional spring between two faces of 289
  nodes takes 1.2 s per Jacobian instead of 88 s.
- **Joints on superelement markers along the Euler parameters** (#3215): on `ObjectFFRFreducedOrder` and `ObjectFFRF`
  with an Euler parameter reference frame, the markers give the derivative along the Euler parameters, and the
  constraint Jacobian is the derivative of the equations also off the unit sphere, where the predictor of a time step
  puts the parameters; Newton converges differently.
- **Gravity on an `ObjectFFRF`** (#3404): a `LoadMassProportional` on a `MarkerBodyMass` acts on all coordinates of the
  body as the loads of its mass matrix at the mesh nodes, with the deformed positions; before, only the coordinates of
  the reference frame got it, at a center of mass that was always computed as the origin.
  `ObjectFFRFinterface.AddObjectFFRF` applies its argument `gravity` this way and returns the load as `loadGravity`;
  before, the argument was ignored.
- **`ObjectFFRF` gives its mass matrix as sparse triplets** (#3449) and computes its ODE2 Jacobian itself (#3447): the
  results are the same; `sparseMassMatrix = False` and `numericalJacobian = True` switch back. `ObjectFFRFreducedOrder`
  computes its Jacobian itself (#3212) and precomputes the modes of its markers (#2184); `numericalJacobian = True` and
  `precomputeMarkerModes = False` switch back.

#### Materials and sections

- **`mbs.DeleteMaterial` of a material in use** (#3767): a material that an object uses is not deleted (a ValueError
  names the object), and the objects on the materials after the deleted one take their new numbers.
- **The section classes** (#3736): `BeamSection`, `BeamSectionGeometry` and the new `PlateSection` take their members as
  keyword arguments, `exu.BeamSection(stiffnessMatrix=C, massPerLength=m)`; `GetDictionary` returns the members - it
  returned an empty dict, and pickling lost the data -, `SetDictionary` raises for an unknown key, and the repr is the
  constructor call. They are documented on the page {ref}`sec-cinterface-structuralelements` of the Python-C++
  interface instead of the structures pages; the members, their names and defaults are unchanged.
- **Section parameters of the cables, 2D beams and the plate default to None** in the item classes (#3737), which stands
  for their former default; the dictionary of the item has the parameters, as before. A section (`sectionData`,
  see *What is new to use*) given together with a section parameter, two entries that must be equal and differ (the two
  bending stiffnesses of `ObjectANCFCable`) and a coupling of the entries used raise a ValueError.

#### Beams and plates

- **`ObjectANCFBeam`: gravity and inertia** (#3664, #3665): its mass-weighted Jacobian, used by `LoadMassProportional`,
  put the whole weight on the last node - a free element under gravity turned; results of `ObjectANCFBeam` models with
  gravity change. The inertia of its cross section vectors comes from the second moments of the section, $J_{yy}$,
  $J_{zz}$, $J_{yz}$ of `BeamSection.inertia`: before, only the sum of the two vectors had mass, weighted in global
  directions, so the mass matrix was singular and depended on the orientation; results of dynamic `ObjectANCFBeam`
  models change.
- **The frame of two slopes** (#2228, #2992) - of `NodePointSlope12` and `NodePointSlope23`, `ObjectANCFBeam` and
  `ObjectANCFThinPlate` - is their symmetric basis, `exudyn.rigidBodyUtilities.SymmetricBasis`: symmetric in the two
  slopes and independent of their lengths, with a consistent angular velocity and rotation Jacobian. Models with rigid
  markers on these items change slightly; `ObjectANCFBeam` measures its strains in the same frame, so a torque on its
  node no longer shears the cross section, and its results change slightly.
- **Damping of `ObjectBeamGeometricallyExact`** (#3675): the diagonal of the damping matrix of its `BeamSection` damps
  the rates of its strains, Kelvin-Voigt; it was not used before, and a damping matrix with other entries is now
  rejected.
- **Rigid bodies and geometrically exact beams only on rigid-body nodes** (#3649): `ObjectRigidBody2D` and
  `ObjectBeamGeometricallyExact` accepted nodes of slopes (`NodePoint2DSlope1`, `NodePointSlope12`, `NodePointSlope23`)
  and `NodeUser` and read a slope as the rotation; such a model is now refused at Assemble.
- **The weight of a curved `ObjectANCFThinPlate`** (#3567): a mass-proportional load is its mass matrix times the
  translation of the load vector, so that the weight of curved elements and of a variable thickness is exact; before,
  it came from a coarser integration of the flat element, 6 % too small for a quarter hemisphere.
- **`ShellMesh`** scales the slopes of each element edge so that the cubic edge follows the mapped surface - on a
  cylinder about a thousand times closer than with the chord lengths (#2226); results of mapped meshes change.

#### Sliding joints and curves

- **`ObjectJointSliding2D` and `ObjectJointSliding` without a force of the sliding coordinate** (#3603, #3652): the
  increment of the sliding coordinate in the step, an algebraic coordinate of the joint, acted as a multiplier on the
  bodies - a force proportional to the step size, which accelerated a point sliding freely by 0.5 percent in 1 s with a
  step of 0.01 and gave wrong initial accelerations; on a moving cable, a moment proportional to the step size. Results
  with these joints change slightly. Both take the sliding coordinate in the equations and outputs as the value of the
  data node at the start of the step plus that change, also between a step and the next. `Force` of
  `ObjectJointSliding2D` with `useClassicalFormulation=False` is the global force on marker 0, the multiplier of the
  normal equation times the normal of the cable; before, it was $[0, \lambda_1, 0]$.
- **The equation of the sliding coordinate is no constraint for the solver** (#3653), for the sliding joints and
  `ObjectJointCurve`: the initial accelerations take the axial force, which acted only from the first step on, and the
  check of the initial conditions no longer reports it.
- **`ObjectJointSliding` and `MarkerBodyBeamShape` are deprecated** (#3693, #3694): they warn when added and are
  removed in 1.15; `ObjectJointCurve` on one `MarkerBeamCurve` over the chain of beam elements replaces them - no list
  of markers and offsets, the data node `[segment, s]` with `segment = -1` for the one that contains `s`.
  `ANCFslidingJoint.py` and `NGsolveFFRFSlidingJoint.py` use it. The curve is a C2 B-spline of the nodes, not the shape
  of the elements: under a concentrated load on a very flexible beam the results differ, e.g. by 0.7 % of the sliding
  coordinate in `ANCFslidingJoint.py` with 48 elements, and by less with more elements; `MarkerBeamCurve` with
  `elementShape=True` gives the results of `ObjectJointSliding` to round-off (#3700).
- The one-time warnings of the sliding joints, of `ObjectJointALEMoving2D` and of `ObjectContactCurveCircles` are
  printed once per event name and counted in `exudyn.diagnostics`; that of `ObjectContactConvexRoll` is counted only
  (#3638).

#### Contact

- **`ObjectContactCurveCircles` has a new contact model** (#3634, #3625, #3635): the segments are straight, cubic or
  quintic (`polynomialData` with 0, 2 or 4 columns, used by the contact), and the penetration, radial to the circle, is
  integrated along the parts of the curve inside the circle (`contactModel = 1`, the default) or taken at the deepest
  point of each contact region (`contactModel = 2`), so that conformal contacts, joints and corners of segments and
  several contacts of a circle give smooth forces; `contactModel = 0` is deprecated and computed as 1. The data node
  holds the contact regions, 2 values for each of `maximumContactRegions` (2) per circle, initialized with -1 - a node
  of the earlier size, 3 per segment, is refused with the size it must have. Friction gives a torque on the circle body.
  The output variables are per circle (`ForceLocal`, `DisplacementLocal`, `VelocityLocal`), and `Force` and `Torque`
  give the load on the curve body. Each circle gets the generalized forces of its own marker, also at an offset or on
  bodies of different kinds; the analytic Jacobian converges at the default tolerances also for circles at rest.
  Results of models with the item change.
- **The output `Torque` of the sphere contacts has the sign of the torque on marker 0** (#3328):
  `ObjectContactSphereSphere`, `SphereTriangle`, `SphereTorus` and `SphereCylinder` gave the negative of the friction
  torque on marker 0 that their output `Force` goes with. The simulation was not affected; sensors of this output change
  their sign.
- **Data nodes with the bristle**: the elastic bristle of the sliding friction (`frictionStiffness`, see *What is new to
  use*) needs 8 data coordinates instead of 4 in `ObjectContactSphereTriangle` and `ObjectContactSphereTorus`
  (#3560, #3547); `CreateSphereTriangleContact` sizes the data node.
- **`ObjectContactSphereTorus`**: a sphere outside the plane of the torus gets its contact by the projection of its
  center into that plane along the axis of the torus; before, the projection shifted every coordinate by the distance
  to the plane (#3595).
- **`ObjectContactCircleCable2D` on a moving circle** (#3685): the force on the circle no longer counts the share of a
  neighbouring segment twice; results change where the circle is on a moving body and two neighbouring segments are in
  contact.
- **The viscous rolling friction of `ObjectConnectorRollingDiscPenalty`** (#926) acts against the velocity of the trail
  for any orientation of the disc axis; it used the velocity of the center of the disc, which is the same only for an
  axis parallel to the plane. On a moving ground body, the moment of this force is applied as well.
- **The analytic Jacobian of `ObjectConnectorCoordinateSpringDamperExt`** ignored `factor0` and `factor1` (#3204).
- **`ObjectContactConvexRoll`** recommends the step to a switch of the contact from the rate of the gap and no longer
  prints a line at each switch (#3642).
- **Items report the type under which they are added again** (#3325, #3502): `mbs.GetObject(i)['objectType']` of
  `ObjectContactSphereTriangle` and `ObjectContactSphereTorus` gave `ContactSphereSphere`, so that the dictionary added
  again created a sphere-sphere contact; that of `ObjectANCFBeam`, `ObjectBeamGeometricallyExact` and
  `ObjectConnectorHydraulicActuatorSimple` was a name no factory knows, and `mbs.GetMarker(i)['markerType']` of
  `MarkerBodiesRelativeRotationCoordinate` was `BodiesRelativeTranslationCoordinate`; they are now `ANCFBeam`,
  `BeamGeometricallyExact`, `ConnectorHydraulicActuatorSimple` and `BodiesRelativeRotationCoordinate`.
- **`impactModel`** of the contact items and of the Create functions is read back as the enumeration
  `exu.ContactImpactModel` (`Linear`, `HuntCrossley`, `GonthierCarvalhoMartins`); the integers 0, 1 and 2 are still
  accepted (#3327).
- **The settings of the contact shapes** are `visualizationSettings.contact.show.spheres`, `.triangles`, `.tori`,
  `.cylinders`, `.cones` and the same members of `contact.color`; `contact.showSpheres`, `showTriangles`, `showTori`,
  `colorSpheres`, `colorTriangles` and `colorTori` still work and warn that they are deprecated (#3340). **Contact shapes
  are transparent by default**, the colors of `contact.color` with the alpha value 0.8, so that the contact forces
  inside them are visible; this changes the look of existing models with contact shapes (#3376).

#### Joints and constraints

- **The static solver and the reaction forces** (#3552, #3553, #3562): `SolveStatic` gives the Lagrange multipliers,
  and so the output `Force` of the constraints and joints, with the sign of the dynamic solvers; before, they had the
  opposite sign after a static solve. A script that reads a reaction force after `SolveStatic` sees the opposite sign
  now. The Jacobian of the static solver contains the derivative of the reaction forces with the sign of its residual.
  `CoordinateConstraint` and `CoordinateVectorConstraint` give $\lambda$, the generalized force on marker 0; the force
  on marker 1 is $-k_{m1}\lambda$. The ODE2 rows of the residual and the Jacobian of the static solver, as
  `MainSolverStatic` gives them, have the signs of the time integration: $\Km\qv - \fv + \Cm_{\qv}\tp\tlambda$ and the
  tangent stiffness $\Km$.
- **The reaction torques of the 3D joints** (#3581, #3587, #3583): `TorqueLocal` of `ObjectJointGeneric`,
  `ObjectJointRevoluteZ`, `ObjectJointPrismaticX` and `ObjectJointHelicalZ` is the torque of the joint on marker 0 in
  the joint frame $J0$, as `ForceLocal` is the force. Before, it copied the multipliers of the rotation equations: the
  components about $y$ and $z$ had the opposite sign, and for the revolute joints the components about $x$ and $y$
  were exchanged. A value $\tv_{old}$ recorded before converts to $(t_{old,x},\, -t_{old,y},\, -t_{old,z})$, for
  `ObjectJointRevoluteZ` and a `ObjectJointGeneric` with a free rotation about $z$ to $(t_{old,y},\, -t_{old,x},\, 0)$,
  at a deflected joint only approximately. `ObjectJointPrismatic2D` gives its torque as `Torque`. The descriptions of
  all constraints and joints say which marker and frame their reaction outputs refer to: the force on marker 0, except
  the force on the disc of `ObjectJointRollingDisc` (#3558).
- **`ObjectJointGeneric` refuses `alternativeConstraints=True`** (#3582), whose equations have a singular Jacobian at the
  solution. The joints compute their equations on the relative frame of their joint frames (#2884), with the same
  results.
- **The forces and torques per link of a kinematic tree act as documented** (#3510, #3509): `linkForces` and
  `linkTorques` of `ObjectKinematicTree` acted in the opposite direction, and a force at the origin of a link gave a
  moment about the global origin; a force now acts at the origin of its link, with the result of a `LoadForceVector` on
  a `MarkerKinematicTreeRigid` there. `mbs.CreateKinematicTree` passes its arguments `linkForces`, `linkTorques` and
  `forceUserFunction` to the tree, which it left out. A tree with link forces has no potential energy.
- **The velocity of a link of a kinematic tree on a floating base** (#3514) - of `MarkerKinematicTreeRigid` and of the
  output `Velocity` - is the Jacobian of the link point times the velocities, also when the Euler parameters of the
  base are off the unit norm, as in the stages of the explicit solvers.
- **The reeving system** (`ObjectConnectorReevingSystemSprings`) computes the rope between two sheaves with axes that
  are not parallel correctly; the tangent points were wrong for such sheaves (#3412).
- **The local Jacobians of the connectors and joints on rigid bodies with Euler parameters** contain the derivative
  along the Euler parameters (#3201): they are the exact derivatives of the residual, and models with Euler parameters
  need fewer or, in some, more Newton iterations.

#### Solvers

- **The initial accelerations** (#3289, #303, #574): the term of the initial velocities, the second derivative of the
  constraints along the motion, is a central difference along the motion - the rotation of a Lie group node by the
  composition with its angular velocity, the constraint Jacobian of Euler parameters with its part along the
  parameters; with initial velocities it was wrong for both, on the spatial slider crank by up to a quarter of the
  accelerations. The term $\Cm_{\qv} \vv$ of a velocity-level constraint (a rolling disc, a `CoordinateConstraint` with
  `velocityLevel`) was left out, and so were the derivatives by the time, e.g. of an `offsetUserFunction`: a prescribed
  motion that starts from rest got no initial acceleration. Both come now from the residuals of the constraints by
  central differences along the motion and in time; the user functions of the constraints are therefore also evaluated
  up to two steps of 1e-3 of the simulated time, at most 2e-3, before the start time. Models with initial velocities
  and constraints change, by 1e-9 relative with other nodes, by 1e-7 on the spatial slider crank with Lie group nodes;
  rolling discs and coins with initial velocities by up to 5e-3 relative, a GenericJoint with an offset user function by
  2e-11.
- **ODE1 coordinates keep the order 2 in the generalized-alpha solver** (#3258): the trapezoidal rule of the ODE1
  coordinates started from zero derivatives, so the first step lost h/2 times their right-hand side. They start now
  from their derivatives at the initial state, in `MainSolverImplicitSecondOrder` and in
  `exudyn.symbolics.solvers.SolveGeneralizedAlpha`; models with ODE1 coordinates (`ObjectGenericODE1`,
  `ObjectGenericDAE`, symbolic systems) change, by up to a few percent in short simulations of a lag.
- **The modified Newton method keeps the ODE1 coordinates when it restarts a step** (#3300): a restart after bad
  contractivity took the derivatives of the ODE1 coordinates of the rejected iteration, an error of about h^2 per
  restart. Models with ODE1 coordinates and `useModifiedNewton = True` (the default) whose Newton iteration restarts
  change.
- **The modified Newton method after a contact switches** (#3574): when a contact, friction or another switching
  connector reports a change of its state in the discontinuous iteration, the Jacobian is updated for the next
  iteration; before, the flag was read by no solver. On the contact test models this saves 5 % of the Newton iterations
  and 12 % of the time; the results of contact models change within the tolerances of the iterations, a bouncing impact
  model by its sensitivity to the step size. `discontinuous.updateJacobianAfterSwitch = False` keeps the old behaviour.
- **The step after a reduction of the step size** (#3717): the implicit time integration restarts a rejected step from
  the algorithmic accelerations of the start of the step and with a new Jacobian; before, it started from those that
  the rejected step had changed and, with modified Newton, from the Jacobian of its last iteration. Results of models
  whose steps are reduced change slightly, and they no longer depend on the round-off of a run with several threads.
- **The Newton iteration accepts a stagnation at the round-off level** (#3643): a step whose residual cannot be reduced
  any more because the Newton increment is below the resolution of the coordinates - a body at rest on stiff contacts,
  whose residual stays at about $10^{-10}$ - counts as converged instead of reducing the step to the minimum
  (`newton.roundOffFactor`, `newton.stagnationContraction`, the event `newtonRoundOff` of `exudyn.diagnostics`). Results
  of models that stagnated in some steps change slightly; `roundOffFactor = 0` gives the former behaviour.
- **A contact switching at the start of a step** (#3755), closer to it than `timeIntegration.minimumStepSize`, no longer
  stops the implicit solver: the state switches in a step of the minimum step size.
- **The dynamic solvers write at the exact write times** (#3286): the solution file and the sensors are written at the
  multiples of `solution.file.writePeriod` and `solution.sensors.writePeriod` and at the end. A write time within a step
  takes the state interpolated between the start and the end of the step - the ODE2 coordinates by the cubic Hermite
  polynomial of the coordinates and velocities, the velocities by its derivative, the accelerations, ODE1 and algebraic
  coordinates linear, the data coordinates of the end of the step, the rotation of a Lie group node by the cubic Hermite
  polynomial in the Lie algebra relative to the start of the step (#3389). A write period that is a multiple of the step
  gives the rows as before; a period smaller than the step gives a row per period instead of one per step, and the
  automatic step sizes of DOPRI5 and ODE23 give rows at the multiples. A period of 0 writes every step.
- **Explicit solvers with eliminated coordinates** (#3240, #3639, #3645, #3644): the coordinates of
  `CoordinateConstraint`s to the ground are fixed in every stage of the Runge-Kutta methods, not only at the end of the
  step, to the value of their equation (offset, factor and user function) instead of 0; RK44 and DOPRI5 keep their
  order with them - RK44 was of order 1. Such a coordinate has its row and column of the mass matrix replaced by those
  of the unit matrix; before, the full mass matrix was solved and the acceleration set to 0 afterwards, which gave wrong
  accelerations where the mass matrix couples it with free coordinates - an `ANCFCable2D` cantilever clamped by
  constraints deflected 3 to 7 % less than with the implicit solvers. A coordinate prescribed by `offsetUserFunction_t`
  gets its acceleration, by a difference in time, and its inertia acts on the free coordinates coupled with it. The
  reaction force of an eliminated `CoordinateConstraint` is computed; before, its `Force` was 0. Results of such models
  with the explicit solvers change; a `CoordinateConstraint` with `velocityLevel=True` raises with
  `eliminateConstraints`.
- **The automatic step size of ODE23 and DOPRI5** (#3245, #3640, #3641): the error of a coordinate is scaled by
  `absoluteTolerance + relativeTolerance*max(|q_new|, |q_start|)` - before, without the absolute values, a negative
  coordinate made the scale small, zero or negative and the steps too small -, and the step sizes come from the PI
  controller of the implicit Runge-Kutta solvers instead of the elementary rule, see {ref}`sec-explicitsolver`. A step
  whose error estimate is nan or infinite is repeated with a tenth of the step, and a stage whose coordinates are no
  longer finite rejects the step, instead of a nan solution or a stop with a singular mass matrix. The steps and results
  of these solvers change slightly; on the test models the errors became smaller.
- **The composition of rotation vectors keeps small rotations** (#3288): `EXUlie::CompositionRotationVector` and
  `lieGroupBasics.CompositionRuleForRotationVectors` take the composed angle from the vector part of the quaternion
  product: a rotation increment below about 1e-8 rad was rounded to zero. Simulations with Lie group nodes
  (`NodeRigidBodyRotVecLG`) change at the level of rounding; models with contact and friction, which amplify it, by up
  to 1e-4 relative.
- **Numerical differentiation** (#3205, #3206): `newton.numericalDifferentiation.forAE`, `forODE2` and
  `forODE2Connectors` are deprecated and have no effect - each object provides its Jacobian, analytic, automatic or
  numerical by its own coordinates; a model that set one of them may need a few Newton iterations more or fewer.
  `doSystemWideDifferentiation` computes the whole Jacobian numerically, the algebraic equations included, with the
  factors of the solver for the reaction forces.
- **Multithreading** (#3494, #3500): a model with too few items in every list runs serially, whatever
  `parallel.numberOfThreads` is, and `parallel.multithreadedLowerLimitResiduals` is 10 instead of 20. The threads run
  each on a physical core of their own (`exu.special.solver.multithreading.pinThreadsToCores`, True by default; set it
  False if several processes compute with threads at the same time). Results of implicit solvers with bodies whose mass
  matrix changes differ in the last bits, as the sums are taken in another order; sensitive models, such as contacts,
  may differ more. `exu.special.solver.multiThreadingLoadBalancing` is deprecated: every solve sets it from
  `simulationSettings.parallel.useLoadBalancing` (#3627).
- **Reproducible results on every platform** (#2954, #2959, #2963): the C++ code computes `sin`, `exp`, `atan2`, ...
  with its own portable functions instead of those of the platform's library; models with contact or friction change
  slightly against 1.13.
- **Multithreading with user functions** (#3093): an object with a user function at the start of the list was computed
  in the threads and once more in the main thread, and the last objects were left out - a wrong result with a symbolic
  user function, a hang with a Python one. Fixed.
- **CTRL-C stops a simulation cleanly** (#3628), in a console and with the interrupt of Spyder's kernel: the solver
  finishes the current step, closes its files and prints `SIMULATION STOPPED BY USER (CTRL-C)`; a running Python user
  function completes. With `exu.special.solver.throwErrorWithCtrlC = False` (the default) the solve returns normally,
  with `True` it raises `KeyboardInterrupt`; a second CTRL-C raises `KeyboardInterrupt` at once. Before, the simulation
  ended with a `SystemError` or a `ModelError` and the message `SOLVER FAILED`, for both values of the flag.
- **The exception of a failed `SolveDynamic` or `SolveStatic`** carries the whole message, and nothing is printed
  (#1977).
- **The header of a text solution file** counts the ODE1 velocities by `solution.file.export.ODE1Velocities`, as the
  rows are written; before, by `export.velocities`, and a file with only one of the two could not be read (#3712).
- **`SolveImplicitRungeKutta(method='LobattoIIIC4GGL')`** of `exudyn.symbolics.advancedSolvers` has the name of the C++
  solver; the name `'LobattoIIIC4-GGL'`, which no release had, is gone (#3765).

#### Robotics

- **The tool frame of `RobotTool` is relative to the frame of the last link**, in `LinkHT`, the inverse kinematics and
  the graphics of the kinematic tree (#3255).
- **The robot models** (#3255, #3277, #3279, #3371, #3373, #3374, #3375): `ManipulatorUR5` and
  `ManipulatorFrankaEmikaPanda` are by default in the joint frames of the URDF, with simple collision shapes; the former
  models with `useDH=True`. `ManipulatorFrankaEmikaPanda` replaces `ManipulatorPANDA` (deprecated), with the kinematics
  and the hand of the Robotics Toolbox. The inertias of `ManipulatorPuma560` are physical, see its docstring, and its
  joint limits are those of the Robotics Toolbox 1.5. `ManipulatorStaubliTX2_90L`: 0.4 kg of its link 5 moved to link
  6, the total mass unchanged. `Manipulator4Rsimple` is removed.
- **Removed**: `exudyn.robotics.future` - `ComputeIK3R`, `ComputeIKPuma560` and `ComputeIKUR` are
  `InverseKinematicsAnalytic` of `KinematicChain` and `Robot` (#3260); `Robot.BuildFromDictionary`, deprecated
  (#3266).
- **The URDF import is `exudyn.robotics.urdfImport`** (#3256, #3280): `LoadURDFrobot`, `GetURDFrobotData`,
  `GetRoboticsToolboxInternalModel`, `MakeCorkeRobot`; the names in `robotics.utilities` are deprecated. It works with
  the Robotics Toolbox 1.5; `GetURDFrobotData` adds the links without joint (fixed joints) to the joint link above them,
  with their graphics and their mass, and its argument `urdf` is no longer used. The URDF import draws the boxes,
  cylinders and spheres of the visual elements, which were left out, returns the names of the links fixed to the base
  in `baseLinkNames`, and reads a child before its parent in the file after it (#3393).
- **The redundant coordinate model** (#3270, #3386): `CreateRedundantCoordinateMBS` measures each joint coordinate by
  a relative coordinate marker; its torsional spring-dampers act about the joint axis also for `'Rx'` and `'Ry'`, and
  its first joint takes the translation of `preHT`. Its joint torque loads are deprecated: `createJointTorqueLoads` and
  `jointLoadUserFunctionList` are removed on 2027-01-01, use `Robot.SetControl`; the function creates no such loads any
  more unless they are given.
- **The class `InverseKinematicsNumerical` of `exudyn.robotics`** is deprecated and calls
  `Robot.InverseKinematicsNumerical` (#3269).
- **`Trajectory.Add` raises** if a profile starts at other coordinates than the trajectory ends, by more than
  `jumpTolerance` (#3272).
- **A Robot created without `base` or `tool`**, and a `RobotBase` or `RobotTool` without `visualization`, gets its own:
  before, all of them shared one object, so that the tool graphics of one robot appeared on every other robot (#3268).

#### Graphics and renderer

- **STL files keep their orientation** (#3275): STL files and Exudyn both have the corners of a triangle
  counterclockwise seen from outside and the normals outward. `graphics.FromSTLfile`, `FromSTLfileASCII`, `ExportSTL`
  and `urdfImport.LoadURDFgraphics` therefore no longer invert the triangles and normals by default
  (`invertTriangles=False`, `invertNormals=False`); a script that passed nothing and relied on the inversion passes
  `invertTriangles=True, invertNormals=True`.
- **`graphics.FromSTLfile` reads with numpy** (#3264, #3536); `useNumpySTL=True` reads the file with numpy-stl as
  before, and numpy-stl is in the extra `[all]` instead of `[common]`.
- **`graphics.CheckerBoard`** is one quad of two triangles with a texture of its two colors (#3036), drawn as before;
  `useTexture=False` gives the triangles of the pattern, as needed for a contact mesh made from it with
  `graphics.ToPointsAndTrigs`; colors that encode a material give the triangles as well.
- **`graphics.SolidOfRevolution`** sets `nTiles < 2` to 2 and draws at least two curved elements around (#3716).
- **Not-a-number is refused** in every type of graphics data, and an error in graphics data names the item and the
  entry of the list (#2304, #2305).
- **The visualization of an item** is given as its `V` class or as a dictionary with only the parameters that differ
  from the defaults; a parameter the item does not have raises a `ValueError` instead of being ignored.
  `item.visualization` is always the `V` class (#2342).
- **The raytracer** (#3445, #3469, #3470, #3471, #3472, #3617): `raytracer.lightRadiusVariations` is 12 (was 1, hard
  shadows), so it shows soft shadows by default; `raytracer.numberOfThreads = 0`, the new default, selects the number of
  logical processors; `exportImages.saveImageTimeOut` is 30000 ms (was 5000). The shadow is precomputed at reduced
  resolution only if a light has a `lightRadius`, so without one the hard shadow is computed at full resolution instead
  of being blurred; transparent objects let light through in proportion to their transparency, a directional light
  casts soft shadows with `lightRadius` as its angular radius in radians, and the shadow ray starts at a distance
  relative to the scene size. Images with shadows change slightly.
- **Contour colors** (#3539, #3540, #3541, #3591): the raytracer interpolates the contour value inside a triangle and
  then takes its color from the color bar, the 6-node triangles quadratically; OpenGL interpolates the colors of the
  vertices as before, and `SC.renderer.GetGraphicsData()` returns these colors. The 6-node triangles and quadratic lines
  with a contour color are split at least `openGL.advanced.curvedTriangleContourMinTiling` times per edge (default 4);
  1 splits them by their curvature only. A value at the end of the range is no longer drawn in the color outside the
  range. The automatic contour range of a nearly constant field is at least `contour.advanced.minimumRelativeRange`
  (default 1e-4) times the larger of the absolute minimum and maximum, so it is drawn in the color of the middle of the
  color bar; 0 switches it off.
- **Drawn differently**: `CoordinateConstraint` with circles of a twentieth of `connectors.defaultSize` (5 mm by
  default) and none at a ground node (#3707); `nodes.showNodalSlopes` draws the slope vectors with `nodes.basisSize`
  times their length in the colors of their axes, and `nodes.showBasis` the frame of the slopes of `NodePoint2DSlope1`,
  `NodePointSlope12` and `NodePointSlope23` - `NodePointSlope12` drew its slopes in the frame of `NodePointSlope23`,
  `NodePointSlope1` always along $x$ (#3678); a `Circular` beam section as a circle or an ellipse of its two radii
  instead of a line (#3735); `bodies.deformationScaleFactor` scales the displacements of the ANCF cables, of
  `ObjectANCFBeam`, of the geometrically exact beams and of `ObjectANCFThinPlate` as well, the 3D beam sections turn
  with the scaled rotation, the height of the 2D beams with the scaled angle (#3676, #3704, #3756); the cylinders of
  contact items, connectors, the hydraulic actuator and the rolling disc, and the arrows and axes of frames, show their
  outside - they were wound inward (#3330).
- **The icon bar has a second layer** (#3592, #3593): the icons of the four views and of lines, edges, faces,
  transparency and shadow are two icons, View and Display, each opening a row of its choices; see
  {ref}`sec-gui-sec-iconbar`.
- **Fixes of the renderer**: `SC.renderer.RedrawAndGetImage(useRaytracer=True)`, `GetGraphicsData`, `ZoomAll` and
  `ZoomToItem` drew the current state also after `SetSolutionState(..., exu.ConfigurationType.Visualization)`; a state
  written into the Visualization configuration is now drawn until the current state is written, a solver runs or the
  system is assembled (#3661). `SC.renderer.Start()` copies the current state to the visualization state, so that a
  renderer started after a solve shows it; `SC.renderer.Start()` and `mbs.SolutionViewer()` attach the renderer to `SC`
  again if a SystemContainer created later took it (#3584). OpenGL draws the faces with
  `view0.window.showComputationInfo = False` and `view0.scene.drawCoordinateSystem = 0` (#3543).
- **Make mp4 of the SolutionViewer** opens on the directory and the file pattern of the images that 'Record frames'
  writes; `ConvertImages2Video` raises a `FileNotFoundError` if the first image is missing and a `RuntimeError` if
  ffmpeg fails, instead of printing an error, and returns the path of the video (#3403).

#### Symbolic and user functions

- **Python user functions get numpy arrays** (#3008, #3011): a vector or matrix argument - `q`, `q_t` of
  `ObjectGenericODE2`, the factors of `SensorUserFunction`, the load vector of a load, displacement, stiffness and offset
  of a spring-damper - is a read-only numpy array that views the memory of Exudyn, valid during the call, instead of a
  list; a function computing with single items, `u[0]`, is slower than before, one in vectorized form faster; `-k*q` and
  `K @ q` work without `np.array(q)`. A function that writes into its arguments, adds lists to them or keeps them for
  the next call has to copy them; `exudyn.special.deprecations.userFunctionListArguments = True` gives the lists for the
  transition, see {ref}`sec-userfunctions`.
- **The operators of `exudyn.symbolic` are those of numpy** (#3015, #3016): `*` of two symbolic vectors, of two
  matrices and of a matrix and a vector raises a TypeError, because numpy multiplies the components - write `a @ b` or
  `a.dot(b)` for the scalar and matrix products and `a.multiply(b)` or `np.multiply(a, b)` for the product of the
  components; `exudyn.special.deprecations.symbolicStarProduct = True` restores the old meaning for the transition.
  `==` of two symbolic vectors raises a TypeError as well. The expression of a product prints as `@`.
- **What raises while recording**: a symbolic expression or named variable converted to float - `math.sin(x)`,
  `float(x)`, `np.array([x], dtype=float)` recorded a constant without a message (#3017); a Python `if`, `and`, `or` or
  `not` on a symbolic value - Python took every symbolic value as true, so a recorded function silently took the first
  branch; a decision at each call is `exudyn.symbolic.IfThenElse(condition, a, b)`, a decision at recording
  `x.Evaluate()` (#3096); every attribute of `mbs` other than the output functions (#2984); `SetValue` of a named
  variable while `CreateSymbolicUserFunction` records (#3090). `Evaluate()` and `Diff()` of an expression deeper than
  10000 operations raise a `ValueError` instead of crashing (#3090).
- **Symbolic user functions read other items** (#2984): `mbs.GetNodeOutput`, `GetObjectOutput`, `GetObjectOutputBody`,
  `GetMarkerOutput` and `GetSensorValues` in a recorded function are read by C++ at every call; they were constants of
  the recording.
- **Named symbolic variables have a scope** (#3208, #3231): `esym.Real(name, value, scope=mbs)` gives the variable of
  that name in `mbs.symbolicVariables` - a new one, or the one there with the value set -, and without `scope` the one of
  `esym.variables`; a symbolic user function reads only its arguments and the variables of `mbs.symbolicVariables`,
  which `mbs.Reset()` empties and `GetDictionary` keeps. Scripts whose user functions read `esym.variables` create these
  variables with `scope=mbs`.
- **The derivative `Diff` of `atan2`** had the wrong sign (#3076).
- **`ObjectGenericODE1` without `rhsUserFunction`** gives the Jacobian of its right-hand side analytically, and
  `solver.ComputeJacobianODE1RHS` adds the ODE1 Jacobian to the system Jacobian, which it did not do before (#3167).
- **`CreateSymbolicUserFunction` optimizes by default** (`optimize=True`, #3085), with the same results; a symbolic user
  function written for clarity runs about twice as fast.

#### Python library

- **Library errors raise** (#3716): the functions of the Python library that printed an ERROR and continued raise a
  `ValueError` where the result would be wrong - `SetSolutionState` with a row out of range, `SolutionViewer` and
  `AnimateSolution` with an illegal run mode or `rowIncrement < 1`, `RigidBodyInertia.Rotated` with a center of mass
  not at the origin, `FEMinterface.AddElasticSupportAtNode` and `AddNodeMass` with several node types,
  `ImportMeshFromNGsolve` with elements other than tetrahedra, `ReadNodesFromAbaqusInp` with a malformed file, the robot
  Jacobians with more transformations than links - and warn through `exudyn.diagnostics.Warn` otherwise (an empty
  solution, the dialogs). `RigidBodyInertia` warns once about the triangle inequality;
  `robotics.mobile.Generatrix2Polynomial` warns when the fitted roll is not convex, which it reported for the opposite
  case.
- **Warnings are printed and counted by `exudyn.diagnostics`** (#3711, #4067): every warning of the C++ core and of the
  Python library is printed for the first 10 of each class, as `Python WARNING [file, line]: message`, the class named
  in the note after the tenth; the messages of the library are one or two lines, their explanation in the docstrings;
  `exudyn.config.suppressWarnings` stops the printing of all warnings, events and deprecations. The category `solver`
  prints each of its events once (it counted them only), and the warnings of the library that were printed with
  `print` reach the log file.
- **The counters of 1.13 moved into `exudyn.diagnostics`** (#3638): `exu.sys['deprecationUse']` is replaced by
  `exu.diagnostics.deprecation.counts`, keyed `'source.name'`; `exu.special.solver.initialConstraintsViolations` by
  `exu.diagnostics.solver.counts['initialConstraintsViolations']`; `exu.special.deprecations.recordUse` is removed, as
  the uses are always counted.
- **`exudyn.HT` has one way for each operation** (#3181): `SetTranslation(p)`, `RotateVector(v)`,
  `RotateVectorTransposed(v)`, `SetIdentity()`, `Get()` and `Invert()` are removed; write `H.translation = p` or
  `exu.HT(translation=p)`, `H.rotation @ v`, `H.rotation.T @ v`, `exu.HT()`, `(H.rotation, H.translation)` and
  `H = H.Inverse()`. `H.rotation`, `H.translation`, `twist.velocity` and `twist.angularVelocity` are read-only numpy
  views of the object: they follow its later changes, and writing into them raises; `np.array(H.translation)` copies
  (#3184).
- **`exudyn.rigidBodyUtilities` computes in C++** through `exudyn.cUtilities` (#2960, #2961, #3073):
  `ComputeOrthonormalBasisVectors` and `GramSchmidt` return a 3x3 array of the vectors as rows (unpacked as before), a
  wrong size or a singular input raises a `ValueError`, and `RotationVector2RotationMatrix` of a rotation vector longer
  than 2 pi rotates by its length - the angle was reduced by 2 pi without the vector, which gave no rotation matrix.
- **The functions of a whole system moved to `exudyn.systemUtilities`** (#2997, #3004): `SystemEnergy`,
  `LoadPotentialEnergy` and `NumericalJacobian` are no longer in `exudyn.advancedUtilities`;
  `SystemEnergy.ComputeSystemEnergies()` is `Compute()`, `CreateLoadEnergySensor(mbs, load)` is
  `SystemEnergy(mbs, items=[load]).AddSensor(components=['loads'])`. `NumericalJacobian` takes `systemCoordinates`,
  `velocityLevel` and `epsilon = 1e-8`. `from exudyn.utilities import *` includes the module, and with it
  `DrawSystemGraph` again.
- **The lists of vectors and matrices are Python sequences** (#3512): a `for` loop over a `Vector2DList`,
  `Vector3DList` or `Vector6DList` stops at its end and an index out of range raises `IndexError`, as for the matrix
  lists; before, both ended in an `InternalError`.
- **The reference pages of the Python utilities** leave out the functions, classes and methods whose names start with
  an underscore: they are internal and may change without notice (#3224).

#### Tools

- **The fast module refuses what the regular one refuses** (#3293, #3295): checks of the input to `exudyn.symbolic` and
  the calls of `mbs.GetNodeOutput` and alike on a system that is not assembled were compiled out of `exudynCPPfast`,
  which then crashed or computed with wrong sizes; they raise in both modules. The fast module keeps every check whose
  error a user can cause - a wrong size, index or parameter - and leaves out only the checks of Exudyn's own invariants
  and the range checks of its vectors and matrices. A pickle that names `exudyn.exudynCPP`, as a stored FEM mesh may,
  loads with the fast module.

#### Deprecations

Each warns once per session at the line of the script and is counted in `exudyn.diagnostics.deprecation`; the complete
list, with those of earlier releases, is {ref}`sec-dev-deprecations`.

| deprecated | instead | removed |
|---|---|---|
| `ObjectJointSliding`, `MarkerBodyBeamShape` (#3693, #3694) | `ObjectJointCurve` on a `MarkerBeamCurve` over the chain of beam elements | 1.15 |
| `CreateRedundantCoordinateMBS(createJointTorqueLoads, jointLoadUserFunctionList)` (#3386) | `Robot.SetControl` | 2027 |
| `robotics.models.ManipulatorPANDA` (#3255) | `ManipulatorFrankaEmikaPanda` | 2029 |
| the class `robotics.InverseKinematicsNumerical` (#3269) | `Robot.InverseKinematicsNumerical`, `KinematicChain.InverseKinematicsNumerical` | 2029 |
| `robotics.utilities.LoadURDFrobot`, `GetURDFrobotData`, `GetRoboticsToolboxInternalModel` (#3256) | the same names in `robotics.urdfImport` | 2029 |
| `exudyn.special.deprecations.symbolicStarProduct` (#3016) | `dot()` or `@` for the products, `multiply()` for the product of the components | 2029 |
| `exudyn.special.deprecations.userFunctionListArguments` (#3008) | the read-only numpy arrays of the arguments; copy one to change it | 2031 |
| `MarkerSuperElementRigid.offset` (#3621) | `localHT`, e.g. `localHT=HTtranslate(offset)`; its translation turns with the interface | 2031 |
| `MarkerSuperElementRigid.useAlternativeApproach`, `rotationsExponentialMap` (#3613) | `rotationMode`; leave `rotationsExponentialMap` out | 2031 |
| `MarkerSuperElementRigid.rotationMode = Standard` (#3768) | `rotationMode = Alternative`, or `BestFit` for large rotations of the interface | 2029 |
| `ObjectContactCurveCircles.contactModel = 0` (#3634) | `contactModel = 1`, the integral model, as which 0 is computed, or 2, the point model | 2031 |
| `newton.numericalDifferentiation.forAE`, `forODE2`, `forODE2Connectors` (#3205) | nothing: they have no effect | 2031 |
| `visualizationSettings.contact.showSpheres`, `showTriangles`, `showTori`, `colorSpheres`, `colorTriangles`, `colorTori` (#3340) | `contact.show.spheres`, ..., `contact.color.spheres`, ... | 2031 |
| `exudyn.special.solver.multiThreadingLoadBalancing` (#3627) | `simulationSettings.parallel.useLoadBalancing` | 2031 |

`localPosition` of `MarkerBodyRigid` and `MarkerKinematicTreeRigid` is documented as deprecated in favour of `localHT`
of the rigid body markers; it works as before and gives no warning yet (#3179).

### What is new to use

#### Nonlinear solid elements

**Solid tetrahedra on material items** (#3529, #3531, #3532, #3544, #3618): {ref}`ObjectSolidTetrahedron
<sec-item-objectsolidtetrahedron>` is a geometrically nonlinear solid element with 4 or 10 `NodePoint` nodes (TET4,
TET10), and {ref}`ObjectSolidFEM <sec-item-objectsolidfem>` a mesh of such elements as one object, for large meshes:
the elements as rows of mesh node numbers, the mass as sparse triplets, the work split into tasks of `elementsPerTask`
elements that run on all threads together with the other items.
- Analytic Jacobian, consistent or lumped mass, `linearKinematics`, `meanDilatation` against the locking of nearly
  incompressible materials; `activeElement=False` for a single element that only reads its nodes - a view of the stress
  at a point.
- `MarkerSuperElementPosition`, `MarkerSuperElementRigid`, `MarkerBodyMass` and `LoadMassProportional` act on the mesh.
  The output variables `Strain` and `Stress` give the Euler-Almansi strain and the Cauchy stress, `StrainLocal` and
  `StressLocal` the Green-Lagrange strain and the second Piola-Kirchhoff stress, averaged at the mesh nodes for sensors
  and contours; `StrainPlasticLocal`, `Temperature`, `HistoryLocal`, and the equivalent strain as contour with component
  -1 (#3575, #3586, #3690); `mbs.GetObjectOutputIntegrationPoints` gives positions, strains and stresses at the
  integration points.
- `exudyn.FEM.nonlinear.CreateSolidFEM(mbs, fem, material)` adds a mesh of a `FEMinterface` with its data nodes,
  `FEMinterface.CreateTetrahedralBlockMesh` makes the mesh of a block without a mesher, and `CreateSolidTetrahedraFromFEM`
  adds single tetrahedra on elements of a mesh.
- **History at the integration points** (#3545, #3550, #3551, #3596, #3598): the plastic strains of `LawPlasticityJ2`,
  the viscous strains of `LawViscoelasticMaxwell` and the history of a user law are kept in `NodeGenericData`
  (`dataNodeNumber`, `dataNodeNumbers` per element of the mesh); the outputs at a node are the linear fields through the
  integration points of each element, averaged over the elements of the node.
- **Temperatures** (#3533): prescribed nodal temperatures, `temperature`, with the `LawThermalExpansion` of the
  material; the elastic part of the deformation gives the stress.
- **Initial stress** (#3597): `initialStress`, an initial second Piola-Kirchhoff stress per integration point, added to
  the stress of the law - in the forces, the geometric stiffness (the stress stiffening of a prestressed part), the
  energy, the trial stress of plasticity and the outputs; `exudyn.FEM.nonlinear.InitialStressFromFunction` evaluates a
  field at the points.
- **Surface pressure** (#3559, #3599): `pressureFaces`, `pressures` and `followerPressure`, as a dead load on the
  reference faces or a follower load with its stiffness in the Jacobian; `FEMinterface.GetSolidElementFaces` gives the
  faces in a list of nodes, e.g. of a plane.
- **Distributed loads** (#3600): {ref}`LoadDistributed <sec-item-loaddistributed>` is a load of a field of the position
  and the velocity - an acceleration, the centrifugal field of a rotation, or a Python or symbolic `loadUserFunction` -,
  integrated at the points of the mass rule of `MarkerBodyMass`, `ObjectSolidTetrahedron` and `ObjectSolidFEM`, with
  its derivatives in the Jacobian (the spin softening of a rotor).

Theory: {ref}`sec-theory-solids`, the history in {ref}`sec-theory-solids-history`, the single element and the mesh in
{ref}`sec-theory-solids-views`. Examples: `solidFEMCantilever.py`, `solidFEMPlasticClip.py`,
`flexBodyDemoPlasticCantilever.py`; test models `solidFEMTest.py`, `solidTetrahedronTest.py`, `solidPlasticityJ2Test.py`,
`solidViscoelasticMaxwellTest.py`, `solidThermalExpansionTest.py`, `solidInitialStressTest.py`, `solidFEMPressureTest.py`,
`loadDistributedTest.py`. Important to know: a large mesh belongs into one `ObjectSolidFEM`, not into single
tetrahedra; a load or joint on a superelement marker is differentiated by the nodes of the marker only.

#### Materials and sections

**Materials as items** (#3522): `mbs.AddMaterial` adds a material - its type named by its solid law,
{ref}`MaterialSolidBasic <sec-item-materialsolidbasic>` (St. Venant-Kirchhoff), {ref}`MaterialSolidNeoHooke
<sec-item-materialsolidneohooke>` or {ref}`MaterialSolidMooneyRivlin <sec-item-materialsolidmooneyrivlin>`, with the
density -, referred to by a `MaterialIndex`; `GetMaterial`, `ModifyMaterial`, `GetMaterialParameter`,
`SetMaterialParameter` (by a path, `'damping.beta'`), `GetMaterialDefaults`, `GetMaterialNumber`, `DeleteMaterial` and
`GetMaterialHistorySize` (#3709) work as for the other items, and a pickled system keeps its materials. The groups of a
material are its laws: {ref}`LawDampingRayleigh <sec-item-lawdampingrayleigh>`, {ref}`LawPlasticityJ2
<sec-item-lawplasticityj2>` (J2 plasticity with linear isotropic hardening, `yieldStress`, `hardeningModulus`),
{ref}`LawViscoelasticMaxwell <sec-item-lawviscoelasticmaxwell>` (generalized Maxwell branches, `shearModuli`,
`relaxationTimes`) and {ref}`LawThermalExpansion <sec-item-lawthermalexpansion>`.

**User material laws** (#3688, #3689, #3690, #3691, #3692): {ref}`MaterialSolidUser <sec-item-materialsoliduser>` takes
the second Piola-Kirchhoff stress of a `stressUserFunction(mbs, t, itemNumber, X, E, E_t, h0, h, parameters)` at each
integration point - symbolic, in the threads and with its derivatives from the recording, or in Python with central
differences -, with `numberOfHistoryVariables` per point and a `postNewtonUserFunction` for switches (stick and slip, a
crack open or closed). In the law, `mbs.systemData.GetTime(...)` and `mbs.GetObjectOutputBody(itemNumber, variableType,
X)` read the time, the step size, the temperature, position and velocity of the point. Neo-Hooke, Mooney-Rivlin,
plasticity, Maxwell viscoelasticity and a 3D Prandtl element are reproduced as user laws to round-off; see
{ref}`sec-symbolicuserfunctions-material-laws`, and the test models `materialSolidUserTest.py`,
`materialSolidUserHistoryTest.py`, `materialSolidUserPostNewtonTest.py` and `solidPiezoPatchTest.py` (a piezoelectric
patch actuator).

**Materials and sections from `exudyn.materials`** ({ref}`sec-module-materials`, #3720, #3740):
`StandardMaterial(MaterialName.Steel)` gives a `MaterialSolidBasic` of a common material - steels, cast iron,
aluminium, titanium, copper, glass, concrete, ABS, PLA, PMMA, a soft rubber -, typical values for examples and first
models; `BeamSectionFromMaterial(material, sectionGeometry)` computes the `BeamSection` of a linear elastic material
and a polygon, circle, ellipse or tube (`RectangularSection`, `CircularSection`, `TubeSection`), with the damping
matrix from the Rayleigh $\beta$ of the material; `PlateSectionFromMaterial(material, thickness)` gives the
`PlateSection` of an isotropic plate, `PlaneStressMatrix` its material matrix.

**Items take a section** (#3736, #3737, #3739): `ObjectANCFCable`, `ObjectANCFCable2D`, `ObjectALEANCFCable2D` and
`ObjectBeamGeometricallyExact2D` take `sectionData`, a `BeamSection`, and `ObjectANCFThinPlate` a `PlateSection`,
which fills their section parameters (the item page lists the map); `GenerateBeamElementsAlongLine` and
`GenerateBeamElementsAlongCurve` take `beamSection`, `ShellMesh` takes `plateSection`. The section classes are on
{ref}`sec-cinterface-structuralelements`; `BeamSectionGeometry` has the `crossSectionType` `Tube` with `innerRadius`
(#3735). Test models `beamSectionFromMaterialTest.py`, `beamSectionDataTest.py`, `standardMaterialsTest.py`,
`materialItemsTest.py`.

#### exudyn.FEM, reduced bodies and interface elements

**The package `exudyn.FEM`** ({ref}`sec-module-fem`, #3725) with its topic modules; the material items serve the modes,
the reduced body and `ObjectSolidFEM` alike: `ImportMeshFromNGsolve`, `ComputePostProcessingModes`,
`ComputePostProcessingModesNGsolve` and `CreateNonlinearFEMObjectGenericODE2NGsolve` take `material=` - an item, its
dict, `{region: material}` for an NGsolve mesh, or a material number of `mbs` - besides the old arguments (#3731).

**Mass and stiffness matrices without NGsolve** (#3729): `FEMinterface.ComputeMassAndStiffnessMatrices(material)`
computes them for a tetrahedral mesh with the elements of `ObjectSolidFEM`, one material or one per element set; the
eigenmodes, the Hurty-Craig-Bampton modes and the reduced bodies follow, for a mesh of `CreateTetrahedralBlockMesh` or
of the Abaqus import as well. `VolumeToSurfaceElements` runs in linear time (#3753).

**Interface elements between RBE2 and RBE3** (#3732): `ComputeHurtyCraigBamptonModes` computes the static modes of
`HCBstaticModeSelection.FlexibleIE` - RBE3 plus the weighted projections of the interface displacements on polynomial
fields - and of `PolynomialIE` - RBE2 plus these fields -, with `interfaceFields` a list of `'stretch'`, `'shear'`,
`'warping'`, `'bending'` or a degree; `FEMinterface.GetInterface` gives the frame, the coordinates, the fields and the
projector of an interface. A C profile cut in two reduced bodies, tied by these amplitudes, twists as the one body to
0.4 percent with fields of degree 3, against +4.5 percent with RBE3 and -42 percent with RBE2.

**Reduced bodies joined at an interface** (#3733, #3734, #3741, #3742, #3743, #3744): {ref}`MarkerSuperElementInterface
<sec-item-markersuperelementinterface>` gives the pose of an interface and the amplitudes of its fields - on
`ObjectSolidFEM` the best-fit rigid motion -; {ref}`ObjectJointInterface <sec-item-objectjointinterface>` joins two such
interfaces, or an interface and a rigid marker, by Lagrange multipliers, and {ref}`ObjectConnectorInterfaceSpringDamper
<sec-item-objectconnectorinterfacespringdamper>` by an elastic layer - normal and tangential stiffness and damping at
the nodes or at points of `exudyn.FEM.InterfaceQuadrature`, or a `tractionUserFunction` per point for nonlinear laws and
gaps. The parts of a body, each reduced with `FlexibleIE` modes, deform as one body, and a reduced part joins a
geometrically nonlinear one. Theory: {ref}`sec-theory-cms-interfaceelements`, {ref}`sec-theory-cms-interfacetie`.
Example `flexBodyDemoTiedBodies.py`; test models `interfaceElementsTorsionTest.py`, `interfaceJointFFRFTest.py`,
`interfaceLayerTest.py`.

**`MarkerSuperElementRigid.rotationMode`** (#3606, #3612): `exu.MarkerRotationMode.Alternative` (the default) for
bodies with a reference frame such as `ObjectFFRFreducedOrder`; `BestFit`, the rotation of the polar decomposition of
the weighted node positions with its exact angular velocity and Jacobian, for large rotations of an interface on
superelements without a reference frame such as `ObjectSolidFEM`. Which mode fits which body:
{ref}`sec-theory-cms-interfacerotation`.

**Faster superelements**: `ObjectFFRF` with a sparse mass matrix, 8-20 times faster for meshes of some hundred to
thousand nodes (#3449), and its own sparse Jacobian, 550 times faster than the numerical one at 1525 nodes (#3447); `ObjectFFRFreducedOrder` with its own parallel
Jacobian (#3212) and markers from precomputed modes, 30-170 times faster for interfaces of 135-620 nodes (#2184);
`mbs.ComputeItem(body, exu.ComputeItemType.MassMatrix)` for a body with a sparse mass matrix (#2183).

#### Curves and surfaces

**Curves in 3D** (#3646, #3686): `exudyn.cUtilities.Curve` is a curve of cubic and quintic polynomial segments and exact
screw segments (lines, arcs, helices), with the position, a frame of the tangent and a director and their derivatives,
boxes and the closest point; `exudyn.curves` ({ref}`sec-module-curves`) builds it from screws, Hermite data, quintic
transitions and C2 or C4 splines with a rotation-minimizing director, and `curves.CurveBuilder` piece by piece -
lines, arcs, helices, twists, transitions of continuous curvature, splines through points or frames, symbolic curves,
closed curves.

**Curve markers** - a curve as a marker, with its position, frame, curvature, velocities and Jacobians at a curve
parameter, read from Python by `mbs.GetMarkerCurveOutput`:
- {ref}`MarkerRigidCurve <sec-item-markerrigidcurve>` (#3647): a curve in the frame of any rigid marker - rigid bodies,
  rigid nodes, kinematic-tree links, superelement frames.
- {ref}`MarkerBeamCurve <sec-item-markerbeamcurve>` (#3651, #3654, #3666, #3667, #3696, #3700): the curve along a chain
  of beam elements - ANCF cables, `ObjectANCFBeam` with 2 or 3 nodes, `ObjectBeamGeometricallyExact` and its 2D form -,
  open or closed (a belt), a C2 B-spline of the nodes or with `elementShape=True` the shape of each element, on an exact
  reference curve (`referenceSegments`), with the frame of the cross sections, and `sectionOffset` for a rail on the
  surface of a beam.
- {ref}`MarkerSuperElementCurve <sec-item-markersuperelementcurve>` (#3655, #3657): the curve through points embedded
  in `ObjectFFRFreducedOrder`, `ObjectFFRF`, `ObjectSolidFEM` or `ObjectGenericODE2`; `FEMinterface.CurveSamples`
  embeds a curve in the mesh.

**Joints on curves** (#3650, #3653, #3697): {ref}`ObjectJointCurve <sec-item-objectjointcurve>` guides a point or a
rigid body along a curve marker - a slider on a rail, a roller coaster, a carriage on a flexible beam - with the curve
parameter as a coordinate of the joint, the rotations about the curve frame lockable, a driving force along the curve,
a `twist` about the tangent (a nut on a curved threaded rod) and a prescribed curve parameter by
`curveCoordinateUserFunction`; {ref}`ObjectJointCurve2D <sec-item-objectjointcurve2d>` is the same in the plane. It
replaces the sliding joints, see the deprecations.

**Contacts on curves** (#3658, #3662, #3669, #3674, #3683, #3698, #3699): a curve marker with a radius is a tube.
{ref}`ObjectContactSphereCurve <sec-item-objectcontactspherecurve>` - balls on rails, wires and flexible tubes;
{ref}`ObjectContactCurveCurve <sec-item-objectcontactcurvecurve>` - two tubes, point contact where they cross, line
contact where they are nearly parallel, rods on rods; {ref}`ObjectContactCircleCurve <sec-item-objectcontactcirclecurve>`
- a wheel or roller, sharp or round rim, on a rigid or flexible rail, with an analytic Jacobian;
{ref}`ObjectContactCurveTriangle <sec-item-objectcontactcurvetriangle>` - a floor for beams. They have the contact law,
the impact models, friction and the `contactForceUserFunction` of the primitive contacts.

**Surfaces and surface markers** (#3745, #3746, #3749): `exudyn.cUtilities.Surface` is a surface of rectangular
patches - planes, parts of cylinders, spheres and ellipsoids, exact, and Bezier patches up to degree 5 -, written by
`exudyn.surfaces` ({ref}`sec-module-surfaces`). {ref}`MarkerRigidSurface <sec-item-markerrigidsurface>` puts it on a
rigid marker; {ref}`MarkerShellSurface <sec-item-markershellsurface>` is the midsurface or a face of
`ObjectANCFThinPlate`, {ref}`MarkerSuperElementSurface <sec-item-markersuperelementsurface>` the triangles of a mesh
of `ObjectSolidFEM`, `ObjectFFRFreducedOrder` and the other superelements. {ref}`ObjectContactSphereSurface
<sec-item-objectcontactspheresurface>` is a sphere on such a surface - a ball on a plate, in a bore, on a dome, on a
solid -, on the active patch, which is switched after a step, with the coordinates of that patch only and their
derivatives also after the switch (#3757); `mbs.GetMarkerSurfaceOutput` evaluates a surface marker.

Theory: {ref}`sec-theory-curves` (how the curves are built, how smooth they must be for a use, how their users switch
the segments, the step size at impacts) and {ref}`sec-theory-surfaces`. Examples: `curveMarkersDemo.py` (beads on a
C1 and a C2 wire, a sleeve on a flexible cable, a marble on two rails), `rollerCoaster.py` (a loop and banked turns),
`rollerCoasterFlexible.py` (the car on two bogies with wheels and guide rollers on a flexible track of geometrically
exact beams), `flexibleBeamsFalling.py` (three beams falling across two rods, on each other and on the floor),
`flexBodyDemoSlidingRails.py` (a carriage on two flexible reduced rails). Important to know: a joint with locked
rotations needs a curve continuous in its curvature (C2) - see the section on smoothness.

#### Beams and plates

- **`ObjectANCFBeam` with 3 nodes** (#3663): two nodes give the linear element, three nodes - left, middle, right - the
  quadratic one, with reduced integration against locking; a cantilever converges with a few quadratic elements. It
  takes `MarkerBodyRigid`, has the output variables `StrainLocal`, `CurvatureLocal`, `ForceLocal` and `TorqueLocal`
  (#3679) and an exact Jacobian by nested automatic differentiation (#3213); see {ref}`ObjectANCFBeam
  <sec-item-objectancfbeam>`.
- **Precurved `ObjectANCFBeam`** (#3668): with `strainIsRelativeToReference` = 1 the reference configuration of the
  nodes is stress-free; `referenceAxialShearStrain` and `referenceTwistCurvature` add constant strains without stress,
  e.g. the curvature of a heated bimetal strip or of a piezo layer.
- **Beams along a curve** (#3687, #3680): `beams.GenerateBeamElementsAlongCurve` creates beam elements of every beam
  type along a curve, stress-free in the curved reference configuration, with a number of elements or a largest element
  length, and the curve marker on request; `GenerateBeamElementsAlongLine` creates all beams as well, with `axisY` and
  `nodeType`. Test model `curveBuilderBeamsTest.py`.
- **Beam sections drawn** (#3735, #3677): tubes, circles and ellipses, and the contour colors on the section of
  `ObjectBeamGeometricallyExact` and `ObjectANCFBeam`.
- **`ObjectANCFThinPlate`** is no longer under construction (#3566, #3568): its description names the benchmarks it is
  checked on, and the cantilever, hemispherical shell and Schwab plate tests show their convergence when run directly.
- `ObjectContactFrictionCircleCable2D` has `offset`, as the frictionless `ObjectContactCircleCable2D` (#3695).

#### Contact

**Contact between primitive shapes** (#3317, #3320, #3323, #3329, #3331, #3332, #3334, #3364, #3365, #3366): penalty
contacts with the contact law of the sphere contacts, the output `Distance` (the signed gap, also when the contact is
deactivated, #3319) and a Python or symbolic `contactForceUserFunction` (#3324):
- {ref}`ObjectContactSphereCylinder <sec-item-objectcontactspherecylinder>`;
  {ref}`ObjectContactCylinderCylinder <sec-item-objectcontactcylindercylinder>` with capsules (`isCapsule0/1`) and a
  hollow cylinder (`isHollowCylinder1`, a shaft in a bore);
  {ref}`ObjectContactCylinderTriangle <sec-item-objectcontactcylindertriangle>`;
  {ref}`ObjectContactConeCone <sec-item-objectcontactconecone>` (with `isHollowCone1`, a taper in its seat) and
  {ref}`ObjectContactConeTriangle <sec-item-objectcontactconetriangle>`, for truncated cones;
  {ref}`ObjectContactConvexConvex <sec-item-objectcontactconvexconvex>`, two convex polytopes given by points and
  triangles; {ref}`ObjectContactPrimitiveConvex <sec-item-objectcontactprimitiveconvex>`, a sphere, capsule, cylinder
  or cone (`exu.ContactPrimitiveType`) against a polytope.
- Up to 4 (polytopes: 8) contact points carry a line or a face of contact - a roller on the floor rests on the two ends
  of its line, a box on its 4 corners. `ObjectContactSphereTriangle(infinitePlane=True)` and the cylinder and cone
  triangle contacts contact the plane of the triangle, for a floor or a wall of any size.
- `exudyn.cUtilities.ConvexShape` and `exudyn.cUtilities.Distance` give the signed distance, the closest points and the
  normal of two shapes.
- Create functions (#3342, #3347): `mbs.CreateSphereCylinderContact`, `CreateCylinderCylinderContact`,
  `CreateCylinderTriangleContact`, `CreateConeConeContact`, `CreateConeTriangleContact`, `CreateConvexConvexContact` and
  `CreatePrimitiveConvexContact` add the item with its markers and a data node of the right size;
  `CreateSphereTriangleContact` takes the triangle points as a list and `infinitePlane`.

**Friction, rolling and plasticity** (#3546, #3547, #3548, #3549, #3560, #3572, #3336): `ObjectContactSphereTriangle`
and `ObjectContactSphereTorus` take a rolling resistance (`rollingFriction`, `rollingViscousFriction`), a drilling
resistance about the normal (`drillingFriction`, `drillingRadius`, `drillingViscousFriction`) and an elastic bristle of
the sliding friction (`frictionStiffness`, `frictionDamping`), so that a body under a load below the Coulomb limit rests
without creeping; the cylinder contacts take the rolling resistance about their axes and the bristle,
`ObjectContactConvexConvex` the bristle. The adhesive elasto-plastic model of `ObjectContactSphereSphere`
(`contactPlasticityRatio`, `adhesionCoefficient`, `adhesionExponent`, `constantPullOffForce`) is an option of the
cylinder, cone and convex contacts.

**A lubricated journal bearing** (#3335, #3345): {ref}`ObjectJournalBearing <sec-item-objectjournalbearing>` is a
revolute joint with clearance whose oil film carries the journal with the force of the short (Ocvirk) or long
(Sommerfeld) bearing, `exu.JournalBearingModel`, and a contact beyond the clearance; a `forceUserFunction` adds further
models.

**Roller chain drives** (#3631): `exudyn.machines` ({ref}`sec-module-machines`) has `RollerChain` (from its dimensions,
or `RollerChain.FromStandard('08B')` for ISO 606 series B), `RollerChainSprocket` (the tooth form of DIN 8196 and its
polynomial contact segments for `ObjectContactCurveCircles`) and `RollerChainDrive`, which places the links around the
sprockets and creates the links, joints and contacts (`CreateItems`); `chainDriveExample.py` is a drive of three
sprockets with a tensioner.

**Contact forces drawn** (#3339): `visualizationSettings.contact.showContactForces` draws the force on marker 0 as a red
and on marker 1 as a green arrow at each contact point, `contact.contactForcesRadius` sizes them; `contact.show.cylinders`
and `.cones` draw the shapes.

The contact items are a group of the reference manual, Object (Contact), with a general page on the data node, the
active set and the Create functions (#3344). Theory: {ref}`sec-contact-primitives`.
Example `contactPrimitivesShowcase.py`; test models `contactPrimitivesTableTest.py`, `createPrimitiveContactsTest.py`,
`journalBearingTest.py`, `contactPlasticityTest.py`, `hollowContactTest.py`. Important to know: the data node of a
contact holds its active set and, with a bristle or plasticity, its state - the Create functions size it. On the way:
convex shapes resting on a face keep the penetration and normal of the face, and a polytope of more than 8 points
landing on a face no longer stops the solver (#3338, #3346, #3349, #3573, #3578); two cylinders side by side with a
slight tilt are in line contact (#3571).

#### Joints, connectors and loads

- **A helical (screw) joint** (#3421, #3423): {ref}`ObjectJointHelicalZ <sec-item-objectjointhelicalz>` with
  `mbs.CreateHelicalJoint`: the frame of marker 1 turns about the $z$-axis of marker 0 and moves along it by the pitch
  per radian; the five constraints can be switched off one by one.
- **Inactive bodies** (#3527): `activeBody=False` of `ObjectMassPoint` and `ObjectRigidBody` takes a body out of the
  equations - no mass, no forces -, while its node, markers, outputs and drawing work; set during a simulation by
  `SetObjectParameter`, as `activeConnector` of the connectors.
- **A floating base for the kinematic tree** (#1549, #3211): `ObjectKinematicTree` takes `baseNodeNumber`, a rigid body
  node - `NodeRigidBodyRotVecLG` for the explicit solvers -, whose frame is the base of the tree; the tree has its own
  parallel Jacobian with the derivative of the mass matrix term, `jacobianMassMatrixDerivative`.
- `MarkerBodiesRelativeRotationCoordinate` has `localRotation0` and `localRotation1`, the frames between which it
  measures (#3270).
- `mbs.systemData.AddODE1LoadDependencies` declares the dependencies of loads on ODE1 coordinates, which
  `computeLoadsJacobian` includes in the Jacobian (#1548).

#### Robotics

The user manual has the chapter {ref}`Robotics <sec-robotics>` - the modules, the workflows, the URDF import, path
planning and ROS -, with the notebooks `tutorialRobotics` and `tutorialPathPlanning` (#3281).
- **Kinematics and dynamics in C++** (#3259, #3260, #3265, #3269, #3276): `exudyn.cUtilities.KinematicChain`, created by
  `Robot.GetKinematicChain()`, computes the frames, the Jacobian and the static torques (about 1 us), the analytic
  inverse kinematics `InverseKinematicsAnalytic(HT, qReference, configuration)` of 3R robots and of 6R robots with a
  spherical wrist or the UR geometry (about 8 us, all solutions, the nearest first; `ArmConfiguration(q)` gives the
  signs [shoulder, elbow, wrist]), the numerical one `InverseKinematicsNumerical(HT, qInitial, weights, tolerance,
  maxIterations, restarts)` of any serial robot by Levenberg-Marquardt (about 10 us), and with `inertias` the inverse
  dynamics `InverseDynamics(q, q_t, q_tt)` by the recursive Newton-Euler algorithm (about 2 us for 6 links); `Robot` has
  the same functions in Python, and `Robot.GetGlobalToolHT(q)`.
- **Trajectories** (#3262, #3272, #3274, #3283): `ProfilePolynomial5` and the Cartesian paths `ProfileCartesianLinear`,
  `ProfileCartesianCircular`, `ProfileCartesianScrew` and `ProfileCartesianSpline` of `exudyn.robotics.motion`, which
  keep the arm configuration (`keepConfiguration=True`) and raise when the joints jump; `Trajectory.Add(profile,
  blendTimeWithNext)` blends a profile with the next, also `'auto'` within the velocity limits and with
  `blendSpace='cartesian'`; `GetBlendings` reports the blendings; `Trajectory.FromWaypoints` (#3384).
- **Control and sensors** (#3262, #3270, #3276): `Robot.SetControl(trajectory, compensation)` with
  `mbs.SetPreStepUserFunction(robot.PreStepControl)` controls both models, the kinematic tree and the redundant
  coordinates, with `'dynamic'` compensation by the inverse dynamics - a fast trajectory of the TX2-90L followed 20
  times more closely than with `'static'`; `Robot(q0, enableEndStops, frictionRegularization)` and the `RobotLink`
  arguments `jointLimits`, `viscousFriction`, `coulombFriction`, `endStopStiffness`, `endStopDamping` (for all links
  `SetJointFriction`, `SetEndStops`); `Robot.AddSensors(mbs, outputVariables)`.
- **Robot models** (#3262, #3277, #3373, #3374, #3375): `ManipulatorStaubliTX2_90L`, `ManipulatorUR10`,
  `ManipulatorKukaLBRiiwa14` and `QuadrupedANYmalB` in `exudyn.robotics.models` ({ref}`sec-module-robotics.models`); the
  models have named `'configurations'` and an `'initialConfiguration'`, which `LinkDict2Robot(model,
  initialConfiguration=..., friction=True)` sets, with the friction of the model.
- **Storing a robot** (#3267, #3273, #3285, #3356): `Robot.GetDictionary()` and `SetDictionary()` with a format version
  `'dictionaryVersion'`, `Robot.SaveToHDF5` and `LoadFromHDF5` with the graphics, the meshes and textures; a robot from
  a URDF file loads without the Robotics Toolbox then.
- **URDF import** ({ref}`sec-robotics-urdf`, #3263, #3282, #3356, #3357, #3372, #3382): `urdfImport.LoadURDFgraphics`
  reads the visual meshes without the Robotics Toolbox and `AddURDFgraphics` puts them on the links;
  `RobotFromURDFdata` creates the `Robot` from `GetURDFrobotData` in one call, `ReduceURDFrobotData` leaves out joints
  and links (the fingers of a gripper); `GetURDFrobotData` handles flipped joints, reports problems of the inertias in
  `'inertiaProblems'`, computes missing ones from the meshes (`densityForInertiaEstimation`,
  `CompleteInertiasFromMeshes`), draws textured meshes, and with `collision=True` reads the collision geometries,
  fitted by up to two capsules per link (`FitCapsulesToMesh`).
- **Collision check, path planning and navigation** ({ref}`sec-robotics-planning`, #3380, #3383, #3384, #3390):
  `Robot.GetCollisionModel` and `exudyn.cUtilities.CollisionModel` with `MinimumDistance`, `IsFree` and `IsEdgeFree`; the
  module `robotics.navigation` ({ref}`sec-module-robotics.navigation`) with RRT-Connect and `ShortcutPath` for serial
  robots, an occupancy grid with A\*, RRT-Connect in the plane and pure pursuit for mobile robots.
- **Robots as user kinematic trees** (#3508, #3511, #3513, #3515-#3519, #3359): `Robot.CreateKinematicTree(mbs,
  userItemCreator=creator)` creates a robot as symbolic user item, also on a floating base, and
  `Robot.CreateKinematicTree(mbs, floatingBase=inertia)` a robot on a floating base.

Examples in `python/Examples/robotics`: `staubliTX2trajectories.py`, `staubliTX2blending.py`, `pathPlanningUR5.py`,
`mobileRobotsNavigation.py`, `quadrupedsFloatingBase.py`, `serialRobotInteractiveLimits.py` (the TX2-90L moved by
sliders and the mouse, with end stops, #3362), `humanRobotInteraction.py`, `spotReinforcementLearning.py` (a trained SAC
policy, without a training run, #3506).

#### Solvers

- **Implicit Runge-Kutta solvers in C++** (#3287, #3288, #3290, #3307, #3318): `DynamicSolverType.TrapezoidalGGL`,
  `LobattoIIIA4`, `LobattoIIIC4GGL`, `Radau3` and `Radau5` run with `mbs.SolveDynamic` on every model of the implicit
  solver: index-3 constraints without index reduction, orders 2, 4, 4, 3 and 5 in positions and velocities, constant
  steps or, by default, the automatic step size with `absoluteTolerance`, `relativeTolerance` and the error estimate of
  `timeIntegration.errorEstimate`; velocity-level constraints, Lie group nodes at the order of the method. Radau5 is
  L-stable, a step costs about half a step of `LobattoIIIC4GGL`. Which solver to take:
  {ref}`sec-solver-recommendations` (#3370), with the warning that the error of the algebraic coordinates grows again
  at very small steps (#3369); theory: {ref}`sec-solver-implicitrungekutta`.
- **`mbs.SetPreStageUserFunction(function)`** (#3535), `function(mbs, t)`, is called at the time of each stage:
  loads and control targets set there keep the order of the multi-stage solvers; the implicit Runge-Kutta solvers call
  `PreNewtonResidualUserFunction`.
- **Rigid bodies on Euler parameters with the explicit solvers** (#3507): `NodeRigidBodyEP` with its constraint is
  integrated by all explicit solvers, the Euler parameters projected onto the unit norm after each step; see
  {ref}`sec-explicitsolver-eulerparameters`. `VelocityVerlet` is no longer marked as under development (#3377).
- **The solution in memory** (#3710, #3712): `simulationSettings.solution.storeInternal` keeps the rows of the solution
  file in memory, with or without the file, up to `solution.internalSizeLimit` (50 MB); `mbs.GetSolutionData()` returns
  them, or the solution file of the last simulation, `mbs.SolutionViewer()` shows them without a file,
  `mbs.ResetSolutionData()` frees them; see {ref}`sec-solver-storeinternal`.
- **Consistent initial conditions** (#2234): the implicit solver checks the initial positions and velocities against
  the constraints and warns, naming the item; `generalizedAlpha.projectInitialVelocities = True` projects the initial
  velocities; see {ref}`sec-solver-initialconstraints`.
- **Drift of the constraints** (#565): `generalizedAlpha.checkConstraintDrift` checks the drift of the position-level
  constraints during the run and stops above `constraintDriftTolerance`, on for `TrapezoidalIndex2`;
  `mbs.ComputeConstraintResiduals`, `ComputeItemType.ConstraintDrift`, `AlgebraicEquations_t`, the output variable
  `ConstraintEquation` and `SystemConstraintDrift` give the drift; see {ref}`sec-solver-constraintdrift`.
- **Intel MKL PARDISO as sparse solver** (experimental; #3431, #3538, #3633, #3542): `exu.LinearSolverType.PardisoMKL`
  when MKL is installed (`pip install mkl`), loaded at run time; the residual is checked and refined
  (`refinementSteps`), and a failing matrix falls back to SparseLU, up to `linearSolver.pardiso.maximumFallbacks`;
  `exu.special.solver.PardisoInfo()` tells whether MKL is found, and `GetLinearSolverInfo()` of the solver classes gives
  the counters of the linear solver.
- **Multithreading** (#3494, #3500, #1202, #1203, #3209, #3428, #3437, #3432): the residual runs in one parallel region,
  so that 5 rigid bodies with 5 connectors already run about 25 % faster on 4 threads; the Jacobians of the objects and
  constraints without Python user functions are computed in parallel; `parallel.suspendWorkersDuringFactorization`,
  `exu.special.solver.multithreading.StartPersistentThreads(n)`, `workersIdleSpinTime`, and the experimental
  `exu.special.solver.eigenSparse.parallelSubstitution`.
- `simulationSettings.linearSolver.dropThreshold` leaves out the tiny entries of the sparse Newton Jacobian (#3448);
  `newton.numericalDifferentiation.constraintReactionDerivative = True` adds the derivative of the reaction forces of the
  constraints to the Jacobian (#3230).

#### Diagnostics and messages

**`exudyn.diagnostics` counts what happened in a run** ({ref}`sec-solver-diagnostics`, {ref}`sec-exudyn-diagnostics`,
#3638, #3711): events that do not stop a simulation but explain its result, in the categories `localIterations`,
`itemWarnings`, `solver`, `deprecation` and `warnings`. Each has `counts`, `reportLevel` (0 counts, 1 also stores records
with the item, the system and the time, 2 also prints), `GetRecords()` and `Reset()`;
`exu.diagnostics.Summary()` and `HasEvents()` cover all, and a solver with `verboseMode` >= 1 prints the counts at its
end. Every warning is counted by its class, e.g. `solver.minimumStepSize`, with the line of the script; a script or a
library warns the same way with `exudyn.diagnostics.Warn(event, message)`. With `show.computationTime`, the CPU-time
statistics list the time spent in user functions (#2007).

#### Renderer and GUI

- **An icon bar** (#3026, #3040, #3044, #3592, #3593): it folds in from the right border - quit, zoom all, zoom to a
  region, the views, the ruler, the mouse coordinates, the display of lines, edges, faces, transparency and shadow, the
  update interval, the visibility of the items, the output variable of the contour plot and its component;
  {ref}`sec-gui-sec-iconbar`. SHIFT and dragging zooms to the rectangle dragged; CTRL+A zooms to the selected item, as
  `SC.renderer.ZoomToItem` does (#3027).
- **Scopes** (#3237, #3248, #3251, #3252, #3401, #3682): three per view, `view0.window.scope0` to `scope2`, plot stored
  sensor values over time or over another sensor, in OpenGL, the raytracer and saved images; zoomed and moved with the
  mouse while paused; graphics in the coordinates of a graph by `SC.renderer.scopes.SetGraphics`; see
  {ref}`sec-gui-scopes` and {ref}`sec-rendererscopes`. Example `scopeExample.py`.
- **Buttons and sliders** (#3400): `SC.renderer.AddButton` and `AddSlider` with `SC.renderer.SetControlUserFunction(f)`,
  or `exudyn.interactive.WindowControls` with one function per element;
  `general.iconBarAndControlsInImages` puts them into saved images; see {ref}`sec-gui-controls`. Example
  `renderWindowControls.py`.
- **Textures** (#2154, #2155, #3029-#3036, #3268): `SC.renderer.AddTexture(name, image, interpretation, flags)` adds an
  image, shared by all SystemContainers; a `TriangleList` with `'texture'` and `'textureCoordinates'` is drawn with it by
  OpenGL and the raytracer; `graphics.Quad` and `graphics.Cylinder` take `texture=name`, `graphics.ProjectTexture` gives
  texture coordinates by a projection; `GetTexture` and the dictionaries of the renderer, the SystemContainer and the
  Robot keep them. Example `texturesExample.py`.
- **A ruler** (#2244): `view0.window.showRuler` or F5 shows scales in an orthographic view, also in the raytracer.
- **Stored configurations CFG0 to CFG3** (#3043, #3045): four sets of `visualizationSettings` and model views, switched
  by icons and stored from the dialog or by `exudyn.misc.GUI.StoreVisualizationSettings(SC, CFG=0)`; see
  {ref}`sec-usersettings-storedconfigurations`.
- **The raytracer** ({ref}`sec-raytracer-usage`, #3438, #3439, #3468, #3473, #3475, #3476, #3477, #3486): its own
  threads, balanced dynamically, also while a solver runs; images 13-23 % faster; soft shadows sampled on a rotated
  spiral, adaptive shadow samples (`raytracer.advanced.adaptiveShadowSamples`), blurred reflections of a material with a
  `roughness` (`raytracer.reflectionSamples`, default 8, which multiplies the cost of its reflections),
  `raytracer.advanced.minimumShadowWeight` to save the shadow rays of weak reflections, `raytracer.advanced.backFaceColor`
  to check the normals of a mesh (#3275).
- **The scopes' vertical axis** is labelled by `yLabel` or the output variable shared by its lines (#3682).
- **More**: `view0.scene.hideMbs` ... `view3.scene.hideMbs` leave chosen systems out of a view (#3442);
  `SC.renderer.GetDictionary()` and `SetDictionary()` (#2075); `SystemContainer(attachToRenderer=False)` computes
  without taking the render window (#2259); a script may rebuild its model while the window stays open (#3239); the
  markers, connectors, loads and sensors on user items are drawn in the main thread, `loads.drawWithUserFunction` draws a
  Python load user function with multithreaded rendering (#3003); a line copied in the dialogs stays in the clipboard
  (#2994); the visualization dialog refuses a list or matrix the setting cannot take (#3249).

#### Graphics

- **Screws** (#3425): `graphics.ScrewThread` draws external and internal threads of metric, triangular, trapezoidal,
  square or own profiles; `graphics.HexagonPrism`, `graphics.Bolt` and `graphics.Nut`; `machines.MetricThread('M10')`
  gives the ISO metric threads M2 to M60 with the sizes of bolt and nut.
- **Meshes** (#2281, #3264, #3275): `graphics.OrientTriangles` orients the triangles of a TriangleList consistently and
  every closed part - or open part enclosing a volume - outward, `graphics.CheckTriangleOrientation` reports;
  `FromSTLfile`, `FromSTLfileASCII` and `FromPointsAndTrigs` take `orientTriangles=True`, the readers `checkOrientation`;
  `graphics.FromSTLfile` computes with `density` the volume, mass, center of mass and inertia of the mesh, and `scale`
  takes three factors.
- `graphics.Capsule` (#3366), `graphics.RollerChainSprocket` and `graphics.RollerChainLink` (#3631).
- The values of `OutputVariableType`, `NodeType`, `MarkerType`, `CrossSectionType`, `LinearSolverType` and
  `TextureFlags` combine with `|` and `&` (#3037).

#### User items

User items are items whose equations are Python or symbolic user functions, with the interfaces of the built-in ones -
markers, sensors, loads and connectors work on them; see {ref}`sec-useritems`.
- {ref}`ObjectUserBody <sec-item-objectuserbody>` (#2986, #3046, #3056-#3058, #3062-#3064, #3104, #3120): a body
  whose mass matrix, forces, positions, rotations and Jacobians are user functions of `qRef, qTotal, q_t` and
  `parameters` (named by `exudyn.advancedUtilities.ParameterLayout`); `constantMassMatrix`, a
  `massIntegralUserFunction` for gravity, an `outputVariableUserFunction` for every output, its `graphicsData` drawn
  deformed.
- {ref}`NodeUser <sec-item-nodeuser>` (#2974): a node with any number of coordinates and a position, and optionally
  an orientation, of user functions.
- {ref}`ObjectConnectorUser <sec-item-objectconnectoruser>` (#2975, #3102, #3119, #3183, #3194): a connector whose
  `forceUserFunction(mbs, t, itemNumber, HT0, twist0, HT1, twist1, dataCoordinates, parameters)` gets the frame and
  twist of each marker and returns the forces and torques on them, with data coordinates and a
  `postNewtonStepUserFunction`; a `markerAccessUserFunction` reads the markers as `exudyn.ConnectorMarker` for forces at
  points it computes itself - a contact searching the closest point on a flexible body.
- {ref}`ObjectJointUser <sec-item-objectjointuser>` (#2976, #3101, #3147, #3183): 1 to 6 equations of the frames of two
  rigid markers, `constraintUserFunction(mbs, t, itemNumber, HT0, HT1, parameters)` with its `jacobianUserFunction`, which
  Assemble requires; `JointJacobianUserFunction` of `exudyn.symbolics.userItems` derives it (#3235).
- {ref}`MarkerBodyUser <sec-item-markerbodyuser>` (#3065, #3103) and {ref}`MarkerNodeUser <sec-item-markernodeuser>`
  (#3236): markers on several bodies or nodes whose position, rotation or coordinate are user functions; a connector or
  joint on a user item needs its Jacobian functions, which Assemble checks (#3107).
- {ref}`ObjectGenericDAE <sec-item-objectgenericdae>` (#3170, #3189-#3191, #3195): ODE2, ODE1 and algebraic equations on
  the coordinates of its nodes, linear terms by matrices, nonlinear ones by user functions, a `constraintUserFunction`,
  a `massMatrixUserFunction`, data nodes and a `postNewtonStepUserFunction`.
- `OutputVariableType`, `NodeType` and `MarkerType` have `UserType0` to `UserType3`, named by
  `exu.special.userTypes.SetName` ({ref}`sec-exudyn-special-usertypes`, #2989); `SensorUserFunction.itemNumbers` reads
  items instead of sensors (#2977).
- **`exudyn.Twist`** (#3182) is the velocity of a frame, `velocity` and `angularVelocity`; `PointVelocity`, `LocalTwist`
  and `RelativeTwist` of `exudyn.cUtilities` compute with an HT and a Twist.

Test models `userRigidBodyTest.py`, `userConnectorTest.py`, `userJointTest.py`, `userMarkerTest.py`,
`userTetrahedronTest.py`, `genericDAETest.py`.

#### Symbolic user functions, the symbolic system and its export

**Symbolic user functions** ({ref}`sec-symbolicuserfunctions`) are faster and do more: vector and matrix results
without memory allocation and in the threads (#2978, #3005, #3006, #3020-#3022, #3039), shared values computed once
by a flat program and a table of operations (#3053, #3054, #3157), `esym.Optimize` (#3085), numpy's functions and
operators with symbolic operands (#3011, #3015, #3018), `esym.cross`, `esym.pi`, `IfThenElse` of numbers (#3070-#3072),
`Diff` of vectors and matrices and `UserFunction.EvaluateJacobian` in one pass (#3115, #3116, #3171), `esym.Jacobian`
(#3163), `esym.Function(result, inputs, name)` (#3149), `esym.LookupTable` (#3192), the outputs of other items read at
every call (#2984), the time read at every call (#3689), deep recordings in linear time (#3090), and `GetStatistics`
(#3142); one recording serves any number of items and systems in threads (#3705). The functions of `exudyn.cMath` take
an `exudyn.symbolic.Real` and are recorded (#3114).

**The package `exudyn.symbolics`** (#3165) holds the Python parts built on `exudyn.symbolic`:
- `kinematics` - the rotation and kinematics functions of `exudyn.cUtilities` for symbolic and numeric arguments, `HT`
  and `Twist` for symbolic parts (#3069, #3182, #3185, #3186);
- `userItems` - `UserItemCreator(mbs)` ({ref}`sec-useritemcreator`, #3125, #3128, #3140, #3193, #3203, #3238), whose
  `CreateGround`, `CreateMassPoint`, `CreateRigidBody`, `CreateSpringDamper`, `CreateCartesianSpringDamper`,
  `CreateRigidBodySpringDamper`, `CreateTorsionalSpringDamper`, `CreateRevoluteJoint`, `CreatePrismaticJoint`,
  `CreateSphericalJoint`, `CreateDistanceConstraint`, `CreateCoordinateConstraint`, `CreateSphereSphereContact`,
  `CreateForce`, `CreateTorque` and `CreateKinematicTree` take the arguments of those of `mbs` and create user items,
  so that one script builds a system of either; parameters may be expressions of named variables (#3152, #3159, #3207);
- `systemModel` - `SymbolicSystem(mbs)` ({ref}`sec-symbolicsystem`, #3110 and following) evaluates the mass matrix,
  forces, constraints and an exact Jacobian of a system of user items, gives its `Equations()` as expressions,
  derivatives by parameters, and writes a state back into `mbs` for the renderer and the sensors; `NumpySystem` and
  `SystemVariables`;
- `solvers` and `advancedSolvers` ({ref}`sec-symbolicsolvers`, #3112, #3126, #3220, #3241-#3247, #3250, #3253) -
  `SolveExplicit`, `SolveGeneralizedAlpha`, `SolveTrapezoidalGGL` and `SolveImplicitRungeKutta` with automatic steps,
  post-Newton switches and output at exact write times;
- `codeExport` and `systemExport` ({ref}`sec-symbolicsystem-export`, #3087, #3088, #3520, #3523, #3525, #3701) -
  `GetFlatProgram(format=...)` writes a recording as numpy, exudyn.symbolic, sympy or C++ code;
  `SymbolicSystem.Export` writes the forces, the mass matrix, optionally the Jacobians and outputs, as C++ files that
  run without Exudyn, `CompileExport` compiles them (also on Linux and macOS) and `CompiledSystem.Simulate` runs all
  steps in the compiled code;
- `utilities` - `SampleTime`, `Noise`, `SparseMatrix`, `IfThenElse` (#3192, #3199).

In short, on the way to these: `UserItemCreator.CreateSphereSphereContact` with friction and the impact models, equal to
`mbs.CreateSphereSphereContact` to 1e-13 (#3187, #3197, #3219), `CreateTorsionalSpringDamper` with
`unlimitedRotations` (#3218); `SymbolicSystem` with the data coordinates and post-Newton functions of
`ObjectConnectorUser` and `ObjectGenericDAE` (#3196), with Euler parameters (#3238); `SolveExplicit` eliminates
coordinates fixed to the ground (#3238); `esym.Function` up to 5.6 times faster to create (#3198); the
`postNewtonFunction`, the `constraintUserFunction` of `ObjectConnectorCoordinateVector` and the
`outputVariableUserFunction` of `ObjectUserBody` can be symbolic (#2985); `flatEvaluation = False` restores the tree
evaluation (#3053); `IfThenElse` evaluated with its operands (#3089); a numpy matrix returned by a Python user function
is copied once into the item (#1864); a Python post-Newton step of a connector runs in the main thread, where it hung in
the threads (#3095); a named `Matrix` from an array counted twice (#3092); `MainSolverExplicit`,
`MainSolverImplicitSecondOrder` and `MainSolverStatic` have `WriteSensorsToFile` (#3241); a Cartesian spring-damper of
`UserItemCreator` on a mass point is drawn (#3333).

The chapter "Symbolic system and user functions" ({ref}`sec-symbolic`) has the notebook `tutorialSymbolicSystem`;
examples `symbolicSystemSpringDamper.py`, `symbolicSystemRigidBodyPendulum.py`, `symbolicSystemExportRobot.py`.

#### Python library and tools

- **`exudyn.cMath`** (#2954, #2959, #2963): the portable math functions of the C++ code for Python - the test models
  give the same results on Windows and Linux to the last bit; see {ref}`sec-exudyn-cmath-why`.
- **`exudyn.cUtilities`** ({ref}`sec-exudyn-cutilities`, #2960, #2961): the rotation and kinematics functions in C++,
  which `exudyn.rigidBodyUtilities` calls, and the curves, surfaces, convex shapes, kinematic chains and collision
  models above.
- **`exudyn.systemUtilities`** ({ref}`sec-systemquantities`, #2997): `SystemEnergy` and `SystemConstraintDrift` with
  `Compute()`, `ComputeItems()` and `AddSensor()`, `ComputeSystemGraph`, `DrawSystemGraph`, `LoadPotentialEnergy`,
  `NumericalJacobian`, `ComputeConstraintResiduals`.
- `exudyn.advancedUtilities.SaveDictToHDF5` stores a list of only int or only float values as one dataset (#3267);
  each of the five vector and matrix lists is built from a list of its own type as a copy, `Vector3DList(x)` (#3512);
  `CreateRigidBodySpringDamper`, `CreateTorsionalSpringDamper` and `CreateSphereSphereContact` have an example in their
  documentation, as the other Create functions (#3235).
- **Examples and the performance tests of the Exudyn paper** (#3505): `python/Examples/publications/MSD2024Gerstmayr`,
  with the results against the paper in {ref}`sec-overview-basics-performancepaper`.

### What is new to read

**New pages of the user manual**:
- the theory chapters {ref}`Nonlinear solid elements <sec-theory-solids>` (#3709), {ref}`Curves in space
  <sec-theory-curves>` (#3659) and {ref}`Surfaces in space <sec-theory-surfaces>`;
- {ref}`Robotics <sec-robotics>` (#3281), with the URDF import, path planning and ROS;
- the chapter {ref}`Symbolic system and user functions <sec-symbolic>` (#3222, #3225) with the pages
  {ref}`sec-symbolicsystem`, {ref}`sec-symbolicuserfunctions`, {ref}`sec-symbolicsolvers` and {ref}`User items
  <sec-useritems>` (#2979).

**New sections in existing pages**:
- the solver chapter is "Solvers and system equations" (#3223): {ref}`the system equations <sec-systemequations>`,
  {ref}`the system Jacobian <sec-systemjacobian>` - which item provides which Jacobian, what is computed in parallel -,
  {ref}`the Jacobian <sec-constraintjacobian>` and {ref}`the reaction forces <sec-constraintreactionforces>` of a
  constraint, {ref}`the Newton iteration of a step <sec-solver-newton-iteration>`, {ref}`the output
  <sec-solver-output>` and {ref}`the solution in memory <sec-solver-storeinternal>`, {ref}`diagnostics
  <sec-solver-diagnostics>`, {ref}`consistent initial conditions <sec-solver-initialconstraints>`, {ref}`the drift of
  the constraints <sec-solver-constraintdrift>`, {ref}`the implicit Runge-Kutta solvers
  <sec-solver-implicitrungekutta>`, {ref}`convergence and efficiency <sec-solver-convergence>` and {ref}`recommendations
  <sec-solver-recommendations>` (#3370);
- {ref}`contact between primitive shapes <sec-contact-primitives>` in the contact theory;
- {ref}`interface elements <sec-theory-cms-interfaceelements>`, {ref}`joining reduced bodies at an interface
  <sec-theory-cms-interfacetie>` and {ref}`the rotation of an interface in joints <sec-theory-cms-interfacerotation>` in
  the theory of modal reduction;
- in the GUI page, {ref}`the icon bar <sec-gui-sec-iconbar>`, {ref}`scopes <sec-gui-scopes>`, {ref}`buttons and sliders
  <sec-gui-controls>`, {ref}`tiny and huge models <sec-renderer-modelsize>`, {ref}`the model- and camera-centric view
  <sec-renderer-modelcameracentric>` and {ref}`the raytracer <sec-raytracer-usage>`, its {ref}`quality and cost
  <sec-raytracer-quality>` and {ref}`materials <sec-raytracer-materials>`;
- {ref}`user functions <sec-userfunctions>` and {ref}`quantities of the whole system <sec-systemquantities>` in the
  advanced introduction, {ref}`the performance tests of the Exudyn paper <sec-overview-basics-performancepaper>`
  (#3505) and {ref}`the performance of the releases <sec-overview-basics-performancereleases>`,
  {ref}`stored configurations <sec-usersettings-storedconfigurations>`, and {ref}`material laws as user functions
  <sec-symbolicuserfunctions-material-laws>` (#3692).

The reference manual has pages for the material items and the laws, and the contact items are a group of it with a
general page (#3344); the section classes are documented on {ref}`sec-cinterface-structuralelements` (#3736). The
tutorials `tutorialRobotics`, `tutorialPathPlanning` and `tutorialSymbolicSystem` are notebooks of `python/Notebooks/`.

**For developers**, the [internals](../dev/internals/README.md) describe how parts of Exudyn work inside, written for
whoever changes them: the symbolic recording and the symbolic system, the user functions and user items, the system
Jacobians, the solvers, the sparse solvers, the parallel regions, the linear algebra, the raytracer and the scopes, the
superelements, the solid tetrahedra, the materials, the package `exudyn.FEM`, the interface elements,
`ObjectANCFBeam`, the curves, the beam curves and `CurveBuilder`, the surfaces, the contacts between primitive shapes,
their friction, `ObjectContactCurveCircles` and the roller chains, the reaction forces of the constraints, the helical
joint, the symmetric basis, `exudyn.systemUtilities`, `exudyn.diagnostics`, the robotics classes and the path planning.
The developer documentation has [the decisions](../dev/DECISIONS.md) that set the course of the project and the
release workflow.

### What changed behind the scenes

**Analytic and parallel Jacobians.** Most items give their Jacobian themselves, analytic or by automatic
differentiation, and in parallel - the 3D joints on their relative frame (#2884), the rigid bodies on Euler parameters,
Tait-Bryan angles and Lie group nodes (#3209, #3210, #3217), the connectors and contacts from the kinematics of their
markers (#3201, #3204), `ObjectANCFBeam` (#3213), `ObjectKinematicTree` (#3211) and the connectors on its links
(#3216, #3229), `ObjectFFRF` and `ObjectFFRFreducedOrder` (#3447, #3212), the hydraulic actuator (#3214),
`ObjectContactCurveCircles` and `ObjectContactCircleCurve` (#3635, #3698), and the objects and constraints without
Python user functions in general (#1202, #1203). Examples: an ANCF cable of 2000 elements takes 4.6 instead of 20.9 ms
per Jacobian with 8 threads, a chain of 60 tree links 1.2 instead of 6.1 s, `flexibleBeamsFalling.py` its first 0.5 s
14 s instead of 23 s, the car of `rollerCoasterFlexible.py` on wheels a minute instead of 40 minutes.

**Faster solving**: `EigenSparse` solves with the rows of its factors, about twice as fast
(`exu.special.solver.eigenSparse.solveByRows = False` switches back, #3441); the residual in one parallel region with
pinned threads (#3494, #3500); `ObjectKinematicTree` allocates no memory per step (#3291); symbolic recordings evaluated
by a table of operations (#3157, #3160); `FEMinterface.VolumeToSurfaceElements` in linear time, 0.05 s instead of 21 s
for 24 000 Tet4 (#3753).

**Tests and tools.** The test models give the same results on Windows and Linux to the last bit, by `exudyn.cMath`
(#2954); the examples and test models that read `testData` find it beside their own file and run from any directory
(#3303); the fast module keeps every check a user can trigger (#3293, #3295). The changes of every issue are in the
[changelog](../../CHANGELOG.md).

(sec-revisions-1-13)=
(sec-revisions-1-12)=
## Version 1.13

A revision of the whole project rather than a feature release: the layout of the repository, the
build, the tests, the documentation and the development tools. Most of it is invisible from a
model script. The parts that are not are first.

```{note}
The individual issues of this revision carry **1.11.x** version numbers, because the micro
version counts closed issues continuously and does not restart; **1.12.0** is the point at which
the revision was declared complete. 1.12 itself was **not published**: **1.13.0** is the first
release after 1.11 and carries the revision together with what followed it.
```

### What can break a script

**`ObjectANCFThinPlate` computes other values.** Its curvatures use the material measure - for a strip
the curvature of `ObjectANCFCable2D` -, its integration rules changed (`useReducedOrderIntegration` 0: Gauss
5 x 5; 1 and 2: Lobatto 3 x 3 for the membrane, Gauss 2 x 2 for the bending), and a variable thickness gives
the stiffness from the local thickness. Results change slightly; the outputs change in form: `StrainLocal`
has 6 components through the thickness instead of the 3 membrane strains, `CurvatureLocal` and `TorqueLocal`
are in the order $xx,\, yy,\, xy$ with one sign - positive where the surface bends towards its normal -, and
`StressLocal` has the opposite sign of its bending part (#2857, #2864).

**`bodyOrNodeList` and `bodyList` of the Create functions are not accepted**: the items are given in
`itemNumbers`; a script that passes either gets a `TypeError` that says so, and `exudev scripts --fix` renames
them (#2863).

**Visualization parameters of items that draw nothing are gone**: `show` of `Node1D`, the generic nodes,
`ObjectGenericODE1`, the coordinate markers, `LoadCoordinate` and `SensorUserFunction`, `show` and `color` of
`ObjectConnectorCoordinateVector`, and `drawSize` of `ObjectConnectorGravity`. A script that gives them, e.g.
`visualization=VCoordinateVectorConstraint(show=False)`, leaves them out; `exudev scripts` finds them (#2843).

**`exudyn.AccessFunctionType.SuperElementAlternativeRotationMode` is gone**: it was a mode of
`MarkerSuperElementRigid` (`useAlternativeApproach`), not an access type, and is passed as an argument
now (#2744).

**Star imports export only what a module defines.** `from exudyn.utilities import *` used to drag
in everything that module had imported itself — `np`, `sin`, `cos`, `sqrt`, `graphics` and more.
Every module now declares `__all__`, so a script that relied on those names arriving *through*
Exudyn raises `NameError`. The fix is one line at the top of the script:

```python
import numpy as np
from math import sin, cos, sqrt
import exudyn.graphics as graphics
```

**`from exudyn.utilities import *` provides less** (#2756): no longer the beam generators, the
MainSystem extensions and the old graphics helpers, which each have their own place. A script that
used them without importing them gets a `NameError`, and the fix is one line:

| name | write instead |
|---|---|
| `GenerateStraightLineANCFCable2D`, `GenerateSlidingJoint`, `GenerateAleSlidingJoint`, `GenerateStraightBeam` | `from exudyn.beams import GenerateStraightBeam` (the one used) |
| `CreateDistanceSensorGeometry`, `CreateDistanceSensor`, `DrawSystemGraph` | `mbs.CreateDistanceSensor(...)`, `mbs.DrawSystemGraph(...)` |
| `color4red`, `color4steelblue`, ... | `graphics.color.red`, `graphics.color.steelblue`, ... |
| `GraphicsDataRectangle(x0, y0, x1, y1, color)` | `graphics.Lines([[x0,y0,0], [x1,y0,0], [x1,y1,0], [x0,y1,0], [x0,y0,0]], color=color)` |
| `GraphicsDataOrthoCubeLines(x0, y0, z0, x1, y1, z1, color)` | `graphics.BrickXYZ(x0, y0, z0, x1, y1, z1, addFaces=False, addEdges=True, edgeColor=color)` |
| `RefineMesh`, `ShrinkMeshNormalToSurface`, ... - the mesh functions of `exudyn.graphicsDataUtilities` | `from exudyn.graphicsDataUtilities import RefineMesh` (the one used) |

`GraphicsDataRectangle`, `GraphicsDataOrthoCubeLines` and the `color4...` names are deprecated; the
scripts of the repository use `exudyn.graphics` for them. `exudev scripts <folder>` names every such
line of a script.

**Names that are gone.** Eleven small vector helpers were removed from `exudyn.basicUtilities`
— numpy does all of them, faster and in one call; what they did is in the
[`basicUtilities.py` of Exudyn 1.11.0](https://github.com/jgerstmayr/EXUDYN/blob/e44aca1b4fe3e5f4d820ff407fb3fd30b6581c1c/main/pythonDev/exudyn/basicUtilities.py).
They returned lists, numpy returns arrays:

| removed | use |
|---|---|
| `NormL2(v)`, `VSum(v)` | `np.linalg.norm(v)`, `np.sum(v)` |
| `VAdd(a, b)`, `VSub(a, b)`, `ScalarMult(s, v)` | `np.array(a) + b`, `np.array(a) - b`, `s*np.array(v)` |
| `VMult(a, b)` (the scalar product) | `np.dot(a, b)` |
| `Vec2Tilde(v)`, `Tilde2Vec(m)` | `Skew(v)`, `Skew2Vec(m)` of `exudyn.rigidBodyUtilities` |
| `DiagonalMatrix(n, value)`, `eye2D`, `eye3D` | `value*np.eye(n)`, `np.eye(2)`, `np.eye(3)` |

The 23 deprecated `GraphicsData...` aliases in `exudyn.utilities` are gone as well; the current names
are in `exudyn.graphics` - mostly the old name without the prefix, `GraphicsDataSphere` is
`graphics.Sphere`. The exceptions: `GraphicsDataOrthoCubePoint` is `graphics.Brick`, `GraphicsDataCube`
`graphics.Cuboid`, `GraphicsDataOrthoCube` `graphics.BrickXYZ`, `GraphicsDataLine` `graphics.Lines`,
`GraphicsDataFromSTLfileTxt` `graphics.FromSTLfileASCII`, `GraphicsData2PointsAndTrigs`
`graphics.ToPointsAndTrigs`, `ExportGraphicsData2STL` `graphics.ExportSTL` and
`MergeGraphicsDataTriangleList` `graphics.MergeTriangleLists`
([the aliases of 1.11.0](https://github.com/jgerstmayr/EXUDYN/blob/e44aca1b4fe3e5f4d820ff407fb3fd30b6581c1c/main/pythonDev/exudyn/utilities.py)).

**Functions that moved inside the package**: from `exudyn.utilities` into `basicUtilities`,
`advancedUtilities` and `mainSystemExtensions`. A script that imports from `exudyn.utilities` in
the usual way notices nothing; one that imported such a function by its full module path imports it
from `exudyn.utilities` instead.

**The files a run writes by default are in `solution/`**: the solution file is
`solution/coordinatesSolution.txt`, and the solver information and the restart file are there as
well, so that a run writes nothing beside the script. A script that reads the solution file back as
`'coordinatesSolution.txt'` reads the new name `'solution/coordinatesSolution.txt'` instead; a script
that sets its own file names keeps them. `exudev scripts <folder>` finds both, and every file a script
names without a directory.

**`InitializeFromRestartFile` is gone** from `exudyn.utilities`: it raised "not fully implemented" in
every version. The restart file is still written (`simulationSettings.solution.restart`); how a
simulation continues from it is #2850.

**Item dictionaries are more forgiving, not less**: a parameter that is left out keeps its default
or its current value, where it used to raise `KeyError`.

**A settings file changes what a script does, if you make one.** `~/.exudyn/config.json` is read at
import into `exudyn.special.overrideSettings` and can override `exudyn.config`, any plain
`visualizationSettings` — in **every** such structure that is created, not only in a
`SystemContainer` — the size and position of a dialog, and the settings of the results monitor, which
has no file of its own ([](#sec-usersettings)). Nothing writes it by itself, `import exudyn`
prints one note naming what came from it, and `EXUDYN_NO_USER_SETTINGS=1` ignores it — which is what
a bug report needs. The test suites set that variable for themselves.

**`ObjectContactConvexRoll.rBoundingSphere` is read-only.** It is computed from
`coefficientsHull`, and setting it never had an effect: the value was recomputed whenever the
parameters changed. It is no longer an argument of the item and can no longer be set, so a script
that passed it says so instead of being quietly ignored - delete the argument. Reading it — and `pContact`, the current
potential contact point — works as before, with `mbs.GetObjectParameter(objectNumber, 'pContact')`.

**OpenVR is removed.** The `--openvr` build flag, the settings under
`visualizationSettings.interactive.openVR`, the `openVR` entry of the render state and the
example `openVRengine.py` are gone. It could only be used with a head mounted display or an
emulator, it was never part of a released wheel - it had to be compiled in - and it stood in the
way of the coming rendering work. A script that only sets `openVR` settings runs once those lines are
deleted; one that needs a head mounted display stays on Exudyn 1.11.

**The text export of an image is removed.** `exportImages.saveImageFormat = 'TXT'`, the four
`exportImages.saveImageAsText...` settings and `exudyn.plot.LoadImage` are gone.
`SC.renderer.GetGraphicsData()` gives the same drawing elements, and more of them, as numpy arrays,
without a render window; `exudyn.plot.PlotImage` draws what it returns, so a vector figure of a model
is `PlotImage(SC.renderer.GetGraphicsData(), fileName='model.pdf')`.

**GraphicsData comes as rows.** The functions of `exudyn.graphics` return points, normals, colors,
triangles and edges as 2D numpy arrays - one row per point, color or triangle - and so does
`mbs.GetObject(..., addGraphicsData=True)`; they had been flat lists. Given to Exudyn, both forms are
read. A script that indexes a returned list as flat, `g['points'][3*i+1]`, reshapes it first:
`np.array(g['points']).reshape(-1,3)[i,1]` works for both. `graphics.Sphere` returns the new type
`Spheres` for a whole sphere instead of a `TriangleList`; the functions of `exudyn.graphics` that need
triangles convert it (#2709).

**Round primitives are curved.** `graphics.Cylinder`, `SolidOfRevolution` (and with it `Arrow`, `Basis`,
`Frame`, `RigidLink`, `BallBearingRings`) and `Torus` return 6-node triangles (`triangles6`) and curved
rims (`edges3`) instead of flat triangles. `nTiles` keeps its meaning, the number of flat segments
around: half as many curved elements carry them, and the renderer draws at least those segments. A
script that reads `g['triangles']` of such a shape gets the flat ones with
`graphics.Triangles6ToTriangles(g)`; `graphics.ToPointsAndTrigs` does this itself, so a contact mesh
made from a cylinder with an even `nTiles` has the same facets as before, on more triangles (#2709).

**The rotation of an ANCF slope node is one frame.** `NodePointSlope23` and the cross section of
`ObjectANCFBeam` rotate with the orthonormal frame of their slopes ($
v_z$ normalized, $
v_y$
orthogonalized against it), and their angular velocity and rotation Jacobian are now its
derivatives; they were a least-squares fit of both slopes, which differs where the cross section
deforms. Joints and torques on these nodes converge as they should; the angular velocity output of a
deformed cross section, and results with joints on slope nodes, change slightly (#2763).

**The time integration uses the modified Newton method by default.** `timeIntegration.newton.useModifiedNewton` is
`True`: the Jacobian is kept over the steps and computed again only when Newton converges badly, which is much faster
for most models. Results change within the tolerances of Newton - in most models from the eighth digit on, with
contact and friction earlier; set it to `False` for the full Newton method. `staticSolver.newton` keeps the full Newton method (#2815).

**The robotics classes compute with `exudyn.HT`.** `Robot.LinkHT`, `JointHT`, `COMHT`, `StdDH2HT`, `ModDHKK2HT`,
`InverseKinematicsNumerical.GetCurrentRobotHT` and `dictJointType2HT` return `exu.HT` instead of 4x4 numpy arrays, and
`RobotBase.HT`, `RobotTool.HT`, `RobotLink.localHT` and `preHT` are stored as `exu.HT`, given as `exu.HT` or 4x4 matrix
as before; the kinematics is about twice as fast. Scripts written for numpy arrays keep working: an `exu.HT` is indexed
as its 4x4 matrix (`H[0:3,3]`, also for writing, except the last row), `H1 @ H2` is the product and `H @ x` what numpy
computes, `copy.deepcopy` copies it, and `np.array(H)` gives the matrix. What no longer works is numpy arithmetic on it,
such as `H1 - H2`: use `np.array(H1) - np.array(H2)` (#2821).

**`rigidBodyUtilities.HT` is gone; its name is `exudyn.HT` now.** The shortcut `HT` of the function
`HomogeneousTransformation(A, r)`, which `from exudyn.utilities import *` brought into a script, is
removed, so that `HT` means one thing - the class `exu.HT`. A script that called `HT(A, r)` for a 4x4
array writes `HomogeneousTransformation(A, r)` (#2781).

### What is new to use

**Optional packages by name.** `pip install "exudyn[basic]"` installs scipy and matplotlib with Exudyn, which most
models need; `[common]` adds what frequently used features need, `[tests]`, `[all]` and `[rl]` the larger sets, see
{ref}`sec-install-extras`.

**Renamed settings keep working.** A simulation setting that is renamed answers to its old name with a
`DeprecationWarning` that names the new one, as the visualization settings do: `parallel.multithreadedLLimitLoads`,
`...Residuals`, `...Jacobians` and `...MassMatrices` are `parallel.multithreadedLowerLimitLoads` and so on, until 2031 (#2588, #2800).
The same holds for item parameters: a renamed one is still taken under its old name - in the item class, in a
dictionary and by `mbs.GetObjectParameter`/`SetObjectParameter` - with a warning naming the new one; the page of the
item lists it (#2589).

**`mbs.CreateLinearSpringDamper`** creates a linear spring-damper along an axis between two rigid bodies or rigid
markers, with the arguments of the joints - `itemNumbers`, `position`, `axis`, `useGlobalFrame` -, e.g. inside a
prismatic joint (#1953).

**A singular Jacobian with adaptive steps reduces the step.** With `adaptiveStep` (the default) or automatic step size,
the static and the implicit dynamic solvers take a singular system Jacobian as a failed step and reduce the step size,
instead of stopping at once; a singularity of the model still ends the run, at the minimum step size, with the
causing coordinate in the solver message and file (#1337). `SC.GetSystem(i)` keeps its `SystemContainer` alive, as
`SC.AddSystem()` does, so that a system returned from a function works after the container went out of scope (#2851).
`ObjectContactFrictionCircleCable2D` without a friction model - `frictionStiffness` and `frictionVelocityPenalty`
zero - has no tangential force, also when its data node starts in slip (#1290).

**A dynamic simulation continues from its restart file.** With `solution.restart.write` the solvers write the state
every `solution.restart.writePeriod` and at the end, and with `solution.restart.continueIfAvailable` the same script,
started again, continues from it - appending to its solution and sensor files -, for a job that is stopped and
resubmitted; see the user manual, *Continuing a simulation from its restart file* (#2850).

**The Create functions take bodies, nodes or markers in `itemNumbers`.** `CreateSpringDamper`,
`CreateCartesianSpringDamper`, `CreateRigidBodySpringDamper` and `CreateDistanceConstraint` take a body at its local
position, a node or a marker for each side; the joints and `CreateTorsionalSpringDamper` a body or a rigid marker;
`CreateCoordinateConstraint` a body - its coordinates counted over its nodes -, a node, or None for the ground; the
sphere contacts the sphere on a body, node or marker and the triangle or quad on a body; `CreateForce` and
`CreateTorque` one body, node or marker in `itemNumber`. `bodyNumbers` and `bodyNumber` are the deprecated names
until 2031, which `exudev scripts --fix` rewrites; the rolling discs keep `bodyNumbers`, as they take bodies only
(#2863, #2337).

**More markers on more bodies.** `ObjectRotationalMass1D` takes forces and connectors anywhere on
its table, not only on its axis; `ObjectANCFBeam` takes `MarkerBodyRigid`, so torques and joints with
rotations act on its cross sections (#2775).

**ANCF thin plates: damping, thickness and surface maps.** `ObjectANCFThinPlate` has Kelvin-Voigt damping of
the membrane and the bending stiffness (`stiffnessProportionalDamping`, `bendingStiffnessProportionalDamping`),
which does not damp a rigid motion, and takes 12 thickness values - a thickness and its two gradients per
node, which `ShellMesh` computes from a `thicknessFunction`. `ShellMesh(surfaceMap=...)` maps the mesh onto a
surface, with the maps of `exudyn.shells.SurfaceMap` - `SurfaceMap.Cylinder`, `ConeFrustum`,
`HemisphericalShell`, `ToroidalPanel`, ... - or a map of one's own; `exudyn.shells` has functions for
constraints, edge loads and hinges of plate nodes (`AddNodeConstraints`, `AddClampToGround`, `ApplyEdgeLoad`,
`AddEdgeSpringDamper`, ...). `visualizationSettings.bodies.shells` draws the contour at a thickness coordinate
(`contourZeta`), interpolated from the corners of the elements (`reducedInterpolation`), and along the normal
(`drawNormal`) (#2857, #2858, #2859, #2864).

**`GeneralContact` can keep a contact while the bodies penetrate.** With
`keepContactWhilePenetrating = True` a sphere-sphere or sphere-triangle contact acts as long as the
bodies penetrate, and its damping may pull at the end of the contact, as `ObjectContactSphereSphere` and
`ObjectContactSphereTriangle` do; by default it acts only while its force presses (#2848).

**What an item computes, from Python.** `mbs.ComputeItem(item, what)` computes, at the current state,
what the solver computes for one object, node or marker - the position and rotation Jacobians of a
body at a local position, its mass matrix and right-hand side, the forces of a connector, the
equations, constraint Jacobian and reaction forces of a joint, the kinematics of a marker -, and
`mbs.ComputeItem(item)` lists what applies (`exu.ComputeItemType`).
`exudyn.advancedUtilities.NumericalJacobian` gives the numerical derivative to compare with, for
testing a model or an item of one's own (#2779).

**`exudyn.HT`, the homogeneous transformation of the C++ core.** `exu.HT(rotation=A, translation=p)`
composes with `*` (`H1*H2`, and `H*v` for a point), inverts (`Inverse()`), and converts to and from the
4x4 matrix (`HT44()`, `exu.HT(T44)`) - faster than the 4x4 numpy arrays of
`exudyn.rigidBodyUtilities`, whose function `HomogeneousTransformation` stays (#2780). It converts the rotation from and to Euler
parameters, Tait-Bryan angles and the rotation vector, and the reference coordinates of the three rigid body nodes
(`GetCoordinatesEP()`, `SetCoordinatesRxyz(q)`, ...), gives the frame of one HT seen from another (`Relative`),
interpolates (`InterpolateSO3`, `InterpolateSE3`) and the angle and axis of its rotation; its Set functions return it,
so that `exu.HT().SetRotationAxis(axis, angle)` is one line (#2810). `LogSE3()` and `SetExpSE3(v)` give and take the
motion vector of a screw motion, `LogR3xSO3()` and `SetExpR3xSO3(v)` the translation and the rotation vector (#2819).
The example `homogeneousTransformationInterpolation.py` drives rigid bodies along both interpolations; `exu.HT(H)`
copies an HT (#2824).

**The output variable `HomogeneousTransformation`.** Every node, body point, marker and connector that
gives `Position` and `RotationMatrix` also gives `HomogeneousTransformation`, the 4x4 matrix [A p; 0 1]:
`GetNodeOutput`, `GetObjectOutputBody` and `GetMarkerOutput` return it as an `exu.HT`, a sensor stores
its 16 values row by row, from which `exu.HT(values)` makes the HT (#2780, #2789, #2792).

**A frame as one parameter.** `ObjectGround` takes its frame as `referencePosition` and
`referenceRotation` or at once as `referenceHT` - a 4x4 matrix, its 16 values or an `exu.HT`; a
parameter left `None` is not given, and an HT given with one of its parts must agree with it.
`CreateGround` and `CreateRigidBody` take `referenceHT`, and `CreateRigidBody` also `initialHT` for
`initialRotationMatrix` and `initialDisplacement` (#2793, #2794). The rigid markers take `localHT`, a frame
with a rotation in the body, link or node: `MarkerBodyRigid` and `MarkerKinematicTreeRigid` with `localPosition` as
its translation, `MarkerSuperElementRigid` with `offset`, `MarkerNodeRigid` a rotation only - so a joint can take its
axis from its markers instead of `rotationMarker0/1` (#2795).
`ObjectKinematicTree` takes its joint transformations and offsets as one list `jointHTs`, and numpy reads an `exu.HT`
as its 4x4 matrix (`np.array(H)`), so the HT functions of `exudyn.rigidBodyUtilities` and the robotics classes take an
`exu.HT` wherever they take a 4x4 array (#2798, #2799).

**The rotation of a joint is its markers'.** `rotationMarker0/1` of `ObjectJointGeneric`, `ObjectJointRevoluteZ`,
`ObjectJointPrismaticX`, `ObjectConnectorRigidBodySpringDamper` and `ObjectConnectorTorsionalSpringDamper` are deprecated and removed in 2031: the rotation is given to the
markers as `localHT`, e.g. `MarkerBodyRigid(bodyNumber=b, localHT=HomogeneousTransformation(A, p))`; setting one
other than the unit matrix gives a `DeprecationWarning` at the line that adds the item. The `Create...` functions,
`AddRevoluteJoint`, `AddPrismaticJoint`, `GetJointArgs` and the robotics classes put the rotation into the markers
they create (#2745). `ObjectConnectorRigidBodySpringDamper` applies `rotationMarker0` after the frame of marker 0,
as the joints do and as its page says; a model with a `rotationMarker0` other than the unit matrix moves differently
than before (#2801). `ObjectContactCurveCircles` has no `rotationMarker0` any more: it was used only for drawing,
and `Assemble()` refused any value other than the unit matrix; the curve lies in the frame of marker 0 (#2803).

**Deprecations: once, counted, and found.** A deprecated setting, item parameter or function warns once per session
and name; `exu.special.deprecations.warnOnce = False` shows every use, to find all of them in a script. Every use is
counted in `exu.sys['deprecationUse']`, by source (`simulationSettings`, `visualizationSettings`, `items`, `functions`)
and name, so a test sees whether a model used anything deprecated (`recordUse`). `exudev scripts` also reports deprecated
and removed item parameters, as keyword of the item class and as key of an item dictionary (#2804, #2805, #2806).

**The deprecated functions of the Python library warn as well.** `AddRigidBody`, `AddRevoluteJoint`,
`AddPrismaticJoint`, `graphics.BrickXYZ`, `GenerateStraightLineANCFCable2D` and the others marked DEPRECATED in their
description, and the arguments `bodyList` of the `Create...` functions and `numberOfChildren`/`survivingIndividuals` of
`GeneticOptimization`, give a `DeprecationWarning` at the line of the script, once per session, and are counted in
`exu.sys['deprecationUse']['library']`; each says what to use instead. They, and the deprecated functions of the C++
module, are removed in 2029; `exudev scripts` reports them in a script (#2807).

**The simulation settings, reordered.** No substructure ends in `Settings` any more, everything of the solution file
is in `solution.file`, of the sensors in `solution.sensors`, of the restart file in `solution.restart`, and the solver of
`mbs.SolveDynamic` is a setting. Every old name still works until 2031, with a `DeprecationWarning` naming the new one,
and **`exudev scripts <folder> --fix`** rewrites a script to the new names (#2813):

| old | new |
|---|---|
| `solutionSettings` | `solution` |
| `solutionSettings.writeSolutionToFile`, `coordinatesSolutionFileName`, `solutionWritePeriod` | `solution.file.write`, `.name`, `.writePeriod` |
| `solutionSettings.appendToFile`, `binarySolutionFile`, `writeFileHeader`, `writeFileFooter`, `writeInitialValues` | `solution.file.append`, `.binary`, `.writeHeader`, `.writeFooter`, `.writeInitialValues` |
| `solutionSettings.solutionInformation`, `flushFilesDOF` | `solution.file.information`, `.flushAboveCoordinates` |
| `solutionSettings.exportVelocities`, `exportAccelerations`, ... | `solution.file.export.velocities`, `.accelerations`, ... |
| `solutionSettings.sensorsStoreAndWriteFiles`, `sensorsWritePeriod`, `sensorsAppendToFile`, `sensorsWriteFileHeader`, `sensorsWriteFileFooter` | `solution.sensors.active`, `.writePeriod`, `.append`, `.writeHeader`, `.writeFooter` |
| `solutionSettings.writeRestartFile`, `restartFileName`, `restartWritePeriod` | `solution.restart.write`, `.name`, `.writePeriod` |
| `solutionSettings.outputPrecision` (files) | `solution.precision` |
| `outputPrecision` (console) | `consolePrecision` |
| `linearSolverSettings`, `linearSolverType` | `linearSolver`, `linearSolver.solverType` |
| `displayComputationTime`, `displayGlobalTimers`, `displayStatistics` | `show.computationTime`, `show.globalTimers`, `show.statistics` |
| `timeIntegration.simulateInRealtime`, `realtimeFactor`, `realtimeWaitMicroseconds` | `timeIntegration.realtime.active`, `.factor`, `.waitMicroseconds` |
| `timeIntegration.explicitIntegration` | `timeIntegration.explicit` |
| `timeIntegration.explicitIntegration.dynamicSolverType` | `timeIntegration.solverType` |
| `newton.newtonResidualMode`, `newton.useNewtonSolver` | `newton.residualMode`, `newton.active` |
| `numericalDifferentiation.forODE2connectors`, `staticSolver.constrainODE1coordinates` | `forODE2Connectors`, `constrainODE1Coordinates` |

`timeIntegration.solverType` (default `GeneralizedAlpha`) is the solver `mbs.SolveDynamic` uses; a `solverType` given
to `SolveDynamic` is used for that run and the setting is set back afterwards - `SolveDynamic` no longer leaves the
explicit solver type written into the settings. An `exudyn.MainSolverExplicit` used directly takes the solver from
`timeIntegration.solverType` and refuses an implicit one with a message naming the setting.

The binary solution file (`solution.file.binary`) stores its numbers as `float` if `solution.precision` is below 8 and
as `double` otherwise (#2816).

**Item parameters without the prefix `physics`, and a few more renamed.** The parameters of the bodies and finite
elements lost their prefix - `physicsMass` is `mass`, `physicsInertia` is `inertia`, `physicsCenterOfMass` is
`centerOfMass`, `physicsLength`, `physicsMassPerLength`, `physicsAxialStiffness`, `physicsBendingDamping` and the others
of the beams and the plate likewise; `radiusSphere` is `sphereRadius` (`ContactSphereTorus`, `ContactSphereTriangle`),
the friction of `ObjectConnectorCoordinateSpringDamperExt` is `dynamicFrictionForce`, `staticFrictionOffsetForce` and
`viscousFrictionFactor` (N s/m), `factorValue1` of `ObjectConnectorCoordinate` is `factor1`, `rollingFrictionViscous`
of `ObjectConnectorRollingDiscPenalty` is `rollingViscousFriction` (s/m), and `intrinsicFormulation` and
`classicalFormulation` are `useIntrinsicFormulation` and `useClassicalFormulation`. The `Create...` functions take the
new names. Every old name still works until 2031 with a `DeprecationWarning` - in the item class, in a dictionary, in
`GetObjectParameter`/`SetObjectParameter` and as argument of a `Create...` function - and `exudev scripts --fix`
rewrites it (#2814).

**A system without coordinates** - only ground, sensors and user functions - is solved by every
solver: time advances, the user functions are called and the sensors record (#2790).

**The frame of a rigid marker** is drawn with `visualizationSettings.markers.showBasis` and
`basisSize`: three lines in red, green and blue, or three arrows with short heads (#2791).

**Curved shapes in GraphicsData.** 6-node (quadratic) triangles - the key `triangles6` of a
`TriangleList` - quadratic lines (`Lines` with `shape` `'quadratic'`) and quadratic edges (`edges3`)
are drawn curved: the renderers split them when they draw, as fine as
`visualizationSettings.openGL.advanced.curvedTriangleTilingAngle` asks, and a change of it shows at
once; each edge is split by its own curvature, so a surface curved in one direction is not split along the
other. The type `Spheres` draws many spheres at once, and the raytracer intersects them exactly. The round
shapes of `exudyn.graphics` - `Cylinder`, `Sphere` (also partial and hollow), `Torus`, `SolidOfRevolution`,
`Tube`, `LinkedCylinders` and the shapes built from them - consist of 6-node triangles, as do the surfaces of
quadratic NGsolve meshes and of Tet10 meshes (`FEMinterface.VolumeToSurfaceElements`) in the FFRF objects.
`python/Examples/graphicsCurvedShapes.py` shows them all (#2709).

**A command line for the installed package**: `python -m exudyn info` prints the version, where
the package is installed, which compiled module is loaded and which optional packages are present
— the first thing to put into a bug report. `monitor`, `plot` and `demo` are the other three
commands; see {ref}`sec-commandline`.

**Errors say what kind of problem they are.** Everything Exudyn raises derives from
`exudyn.ExudynError` *and* from the matching Python built-in, so `except ValueError` still works
and `except exudyn.SolverError` is now possible — see
{ref}`Errors: what Exudyn raises <sec-overview-basics-errors>`.

**Two environment variables keep a run quiet**, which matters for parameter studies and for
anything that runs unattended: `EXUDYN_SUPPRESS_UI_WINDOW_OPEN=1` opens no renderer, viewer, plot
or dialog window, and `EXUDYN_OUTPUTDIRECTORY=<path>` puts the files a model writes where you want
them.

**The windows can remember where you put them.** The settings dialog has a **store settings** and a
**store positions** button, the render window has a size and a position among its settings
(`view0.window.renderWindowSize` and `renderWindowPosition`), and
`exudyn.plot.StorePlotWindowGeometry()` keeps the plot windows of `PlotSensor` where they are
arranged. Everything goes into `~/.exudyn/config.json`, after showing what will be written
([](#sec-usersettings)).

**The scene as data**: `SC.renderer.GetGraphicsData()` returns every line, sphere, circle, text and
triangle the renderer would draw, each with the item that drew it, and needs no window - for a test
that checks what a model looks like, or for a figure drawn with matplotlib.

**Stopping a simulation from a script**: `SC.renderer.StopSimulation()` does what closing the
render window does - the running simulation ends after its step, a later one before its first, and
neither is reported as a solver failure - from a user function, another thread or a test;
`mbs.SetRenderEngineStopFlag(False)` lets the next one run again.

**`exudyn.types`** answers questions about items from Python: which markers an object accepts,
which item types exist.

**`mbs.Inspect(itemIndex, what)`** asks an existing item what it provides and requests - its output
variables, its type flags, the node and marker types it requests, the access functions of a body -
as lists of the exported enumerations; `what` is a member of `exu.InspectType`, or `None` for all
that apply. A node marker answers the node types its node must provide as requirements, each a list of
alternatives (#2817). The test model `inspectTest.py` shows it.

**Tutorials as notebooks.** `python/Notebooks/` holds the tutorials as Jupyter notebooks, stored with the outputs of
their last run; the documentation shows them with these outputs, and `python/Examples/notebooks/` holds the same code as
scripts. `exudev notebooks` runs them and stores the outputs. `exudyn.interactive.ShowImage(SC)` shows the scene in a notebook -
an image of the raytracer, without a window (#2831). The examples of the Python-C++ interface chapter are notebooks
of `python/Notebooks/reference/`, those of the user manual's pages on graphics, solving and the renderer notebooks of
`python/Notebooks/snippets/`; the tests run them, so each example on these pages shows what it printed.

**Kinetic and potential energy as output variables** (`OutputVariableType.KineticEnergy`,
`PotentialEnergy`) of the bodies, beams, plates, superelements and spring-dampers, and
`exudyn.advancedUtilities.SystemEnergy` for the energy of a whole system with its loads; an item
that cannot compute its energy - with a user function defining its force - says so, and
`mbs.Inspect` does not list it. The test models `energiesTest.py` and `energiesFlexibleBodiesTest.py`
show them.

**Springs and ropes drawn as tubes.** `visualizationSettings.connectors.curveTiling` is the number of segments of a
full turn of a spring winding or of the arc of a rope on a sheave, and `connectors.drawSimplified = False` draws the windings
of the springs as a tube instead of lines and `ObjectConnectorDistance` as a rod of its `drawSize`; the rope of
`ObjectConnectorReevingSystemSprings` is one closed tube along its spans and arcs (#2839, #2843). A 3D beam without
section geometry is drawn as a line, and its contour colors follow it (#2837, #2843). `ObjectConnectorGravity`, if
shown, is a line between its markers, and `SensorLoad` is drawn at the marker of its load (#2843).

### What is new to read

The documentation is **Markdown** and is built with Sphinx for every release; the hand-written
chapters are `docs/manual/`, and everything under `docs/generated/` — the reference manual of all
items, the Python utilities, the examples and the test models — is written by the generators from
the definitions and the docstrings.

Until this release the documentation was **one PDF, `theDoc.pdf`** — a name that still appears in
older issues, in scripts and in printed notes. It is the HTML documentation now: the same content,
searchable, and one place per subject instead of a chapter and a PDF section saying it twice.

**Installing and building are told once each.** The installation instructions come before the
first example, and building from source - which used to be described in three places that
disagreed - is one page of the developer documentation, together with a page that takes a new
developer from cloning the repository to a passing test run and one on the git workflow (#2646).

**`CHANGELOG.md`** is new: every resolved issue of the **current** release, newest first, with
a table of every release above it. The version number says where an issue landed — the micro
version *is* the count of issues closed in a release, so 1.10.160 is the 160th issue closed in
release 1.10. The earlier releases are on the issue tracker page, which carries more about each
issue than the changelog does, and the two no longer print the same list twice (#2599).

### What changed behind the scenes

The wheels for Windows, Linux and macOS are built by continuous integration on every tagged
release, and the documentation is built the same way. Everything else a maintainer does — build,
test, documentation, issues, release — runs through one driver, `exudev`, which replaced sixteen
batch files. None of that changes anything for a user of a wheel; it changes how quickly a fix
reaches one.
