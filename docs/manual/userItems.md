(sec-useritems)=
# User items

A **user item** is an item whose behaviour is written in Python: a body, a node or a connector whose equations, positions or
forces are user functions. It works with everything the built-in items work with - markers, loads, sensors, connectors,
the solvers and the renderer - because it provides the same interface to the rest of the system. What each kind of item
gives to the solver and takes from it is explained on the general page of its kind in the reference manual:
{doc}`nodes </docs/generated/items/nodeGeneral>`, {doc}`bodies </docs/generated/items/objectBodyGeneral>`,
{doc}`finite elements </docs/generated/items/objectFiniteElementGeneral>`,
{doc}`connectors </docs/generated/items/objectConnectorGeneral>`, {doc}`markers </docs/generated/items/markerGeneral>`,
{doc}`loads </docs/generated/items/loadGeneral>` and {doc}`sensors </docs/generated/items/sensorGeneral>`.

| user item | what the user functions define | typical use |
|---|---|---|
| {ref}`ObjectUserBody <sec-item-objectuserbody>` | mass matrix, generalized forces, position (and rotation) at a local position, their Jacobians, output variables, mass integral | a new finite element, a rigid body in other coordinates |
| {ref}`NodeUser <sec-item-nodeuser>` | position (and rotation) of the node from its coordinates | nodes that Exudyn does not have, e.g. an ANCF node with full gradients |
| {ref}`ObjectConnectorUser <sec-item-objectconnectoruser>` | the forces on its two markers from their states; or forces applied through any markers | spring-dampers, bushings, contacts of two points; contact on flexible bodies |
| {ref}`ObjectJointUser <sec-item-objectjointuser>` | 1 to 6 constraint equations of the frames of two rigid markers | a screw joint, couplings of rotation and translation |
| {ref}`MarkerBodyUser <sec-item-markerbodyuser>` | position (and rotation) from the coordinates of several bodies, their Jacobians | a point between bodies or nodes, where built-in connectors, joints, loads and sensors act |
| {ref}`MarkerNodeUser <sec-item-markernodeuser>` | a coordinate from the coordinates of several nodes, its Jacobian | a distance, a sum or an angle of nodes, where CoordinateConstraint, CoordinateSpringDamper and LoadCoordinate act |
| ObjectGenericODE2, SensorUserFunction, the `...UserFunction` of the built-in items | a force law, a load, a sensor value | see {ref}`sec-userfunctions` |

## The arguments of a user function

Every user function of ObjectUserBody and NodeUser is called with

`(mbs, t, itemNumber, [what the function is about], qRef, qTotal, q_t, parameters)`

- `mbs, t, itemNumber`: the MainSystem, the time of the configuration asked for and the number of the item; everything
  else of the system a Python function reads through `mbs`, e.g. `mbs.GetObjectParameter(itemNumber, 'Vshow')`.
- what the function is about: `localPosition` for the position, rotation and Jacobian functions, `outputVariableType`
  and `localPosition` for the output variables.
- `qRef`, `qTotal`, `q_t`: the reference coordinates of the nodes, the **total** coordinates - reference plus displacement -
  and the velocities, of the configuration asked for; the outputVariableUserFunction gets the accelerations `q_tt` as
  well. A rigid body computes with `qTotal`, a finite element its displacements as `qTotal - qRef` and its reference
  geometry from `qRef`; a function with long expressions writes `q = qTotal` first.
- `parameters`: the parameter vector of the item, see below.

All vectors are read-only numpy arrays that view the memory of Exudyn ({ref}`sec-userfunctions`); a result is a list
or a numpy array, a matrix also a list of lists, and a result of the wrong size raises a ValueError that names the function.
The user functions of ObjectConnectorUser get the states of its markers, or the markers themselves, see below.

## Parameters

An item has a vector `parameters` of any length - masses, lengths, stiffnesses, also flags as numbers - whose meaning the
user functions define. `exudyn.advancedUtilities.ParameterLayout` gives the entries names:
`layout = ParameterLayout([('mass', 1), ('inertia', 6)])`, `layout.ToVector({'mass': 2., 'inertia': [...]})` when the
item is added, `layout.ToDict(parameters)['mass']` inside the user function. `SetObjectParameter(item, 'parameters', ...)`
changes them during a simulation, e.g. in a parameter study.

## Symbolic user functions

The user functions of a user item can be recorded as symbolic functions with
`exudyn.advancedUtilities.CreateSymbolicUserFunction(mbs, function, 'forceUserFunction', item)`, which C++ evaluates
without calling Python. With the parameters as arguments, **one recording serves every item of a kind**, each with its
own parameters, and a changed parameter acts without recording again. A value that changes the structure of the
computation - a number of integration points, the size of a matrix, a Python `if` - has no value while the function
is recorded: it stays a constant of the Python code, and a structural variant is a recording of its own.
`exudyn.symbolics.kinematics` has the rotation matrices and G matrices of `exudyn.cUtilities` with a last argument
`functions`: `su.RotXYZ2GLocal(rot, functions=exudyn.symbolic)` gives a symbolic matrix, with `numpy`, `math` or
`exudyn.cMath` a numpy array of numbers, so that a function is written once for both.
Measured on a chain of mass points, a Python force function of ObjectUserBody costs about 1 µs per call more than a
built-in force, a symbolic one 0.06 µs.

## What a user body provides

- **Equations of motion** $\Mm\, \ddot\qv = \fv + \fv_{loads}$ from `massMatrixUserFunction` and `forceUserFunction`;
  with `constantMassMatrix=True` the mass matrix is computed once and kept. The Jacobian is computed numerically. A
  static problem needs no `massMatrixUserFunction`; without it, a dynamic solver and the kinetic energy raise (#3104).
- **The body interface** from `positionUserFunction` and `positionJacobianUserFunction` - and for rigid markers
  `rotationMatrixUserFunction` and `rotationJacobianUserFunction`: MarkerBodyPosition, MarkerBodyRigid, SensorBody, the
  loads on them and every connector work on the body.
- **Mass-proportional loads**: with `massIntegralUserFunction`, the mass integral of the position Jacobian
  $\int_V \rho\, \Jm_{pos}\, dV$, MarkerBodyMass and LoadMassProportional (gravity) act on the body.
- **Output variables**: with `outputVariableUserFunction`, every output variable the body does not compute itself -
  strains, stresses, curvatures, forces, potential energy, accelerations and `UserType0` to `UserType3`, which
  `exu.special.userTypes.SetName` can name.
- **Drawing**: `graphicsData` in VObjectUserBody is given in local coordinates and every point is mapped with the
  positionUserFunction, so that a deformable body is drawn deformed - with a symbolic positionUserFunction without
  Python; the graphicsDataUserFunction returns graphics data in global coordinates for anything else.

With more than one thread (`simulationSettings.parallel.numberOfThreads`), a user item whose user functions are all
symbolic is computed in the threads of the parallel loops, as are the connectors and loads on it; a user item with a
Python user function, and what depends on it, is computed in the main thread (#2978). The renderer draws the user
items and what depends on them in the main thread.

## A user connector and its markers

The forceUserFunction of ObjectConnectorUser gets the frame and the twist of each of its two markers, `(mbs, t,
itemNumber, HT0, twist0, HT1, twist1, dataCoordinates, parameters)`: `HT0.translation` is the global position of marker
0, `HT0.rotation` its rotation matrix, `twist0.velocity` and `twist0.angularVelocity` its global velocities, an
{ref}`exudyn.HT <sec-ht>` and an {ref}`exudyn.Twist <sec-twist>` (#3183). It returns the global forces on them,
`[f0, f1]`, or with `exu.MarkerType.Orientation` in `requestedMarkerType` also the torques, `[f0, m0, f1, m1]`; the
connector applies them through the marker Jacobians. It is the form for spring-dampers, bushings and contacts of two
points, and it can be recorded as symbolic user function (#3119): the recording passes a `kinematics.HT` and a
`kinematics.Twist` with the same methods, `HT0.Relative(HT1)` the frame of marker 1 seen from marker 0,
`kinematics.RelativeTwist(HT0, twist0, HT1, twist1)` its velocity; `twist1 - twist0` is the difference of the
velocities and of the angular velocities, and `kinematics.LocalTwist(HT0, twist1 - twist0)` that difference in the
frame of marker 0, as the built-in connectors take the relative velocity (#3235).

For forces at points that the function computes itself, the markerAccessUserFunction of ObjectConnectorUser gets
`markers`, one {ref}`ConnectorMarker <sec-connectormarker>` per marker of `markerNumbers`, of any number and type. It
reads the marker - `GetPosition()`, `GetVelocity()`, `GetRotationMatrix()`, `GetAngularVelocity()`,
`GetCoordinates()`, and for a body marker `GetBodyPosition(localPosition)` anywhere on the body - and applies forces:
`ApplyForce(force)`, `ApplyTorque(torque)`, `ApplyBodyForce(force, localPosition)` and `ApplyCoordinateForces(forces)`.
A contact can so search the closest point on a flexible body and act there; userConnectorTest.py rests a ball on an
ANCF cable this way. A ConnectorMarker is valid during the call only, and this function cannot be recorded, as it
returns no result. `requestedMarkerType`, e.g.
`exu.MarkerType.Position | exu.MarkerType.Orientation`, makes Assemble refuse markers that do not provide these types
(#3105). ObjectJointUser needs no such parameter: it always takes two rigid markers.

With a NodeGenericData as `nodeNumber`, the user functions get its `dataCoordinates`, the state of a contact or of
friction, and a `postNewtonStepUserFunction(mbs, t, itemNumber, markers, dataCoordinates, dataCoordinatesStartOfStep,
parameters)` updates them after each Newton iteration: it returns `(dataCoordinates, discontinuousError)` or, with a
step size the solver shall reduce to, `(dataCoordinates, discontinuousError, recommendedStepSize)` (#3102).
userConnectorContactTest.py writes the contact of ObjectContactSphereSphere this way.

## A user joint and a user marker

ObjectJointUser constrains two rigid markers by `constraintUserFunction(mbs, t, itemNumber, HT0, HT1, parameters)`, the
frames of the markers as `exudyn.HT` (#3183), which returns `numberOfConstraints` equations; their derivative by the
translations and rotation increments of the markers is given by `jacobianUserFunction`, which an active joint needs -
a constraint Jacobian approximated numerically gives artifacts (#3101) -, and the Lagrange multipliers are the reaction
forces (#2976). userJointTest.py writes a screw joint over several turns: the coupling of angle and translation is
written periodic, as $\sin(\varphi - x/h) = 0$, because an angle computed by `atan2` jumps by $2\pi$ at half a turn and
gives no continuous constraint beyond it (#3100). `JointJacobianUserFunction(constraintUserFunction)` of
`exudyn.symbolics.userItems` gives the jacobianUserFunction from the constraint function, the derivative of the
constraints of the varied frames, `A -> (I + skew(theta)) A` and `p -> p + dp`, at zero
variation, by `esym.Jacobian`; it computes numbers and is recorded, if the constraint function computes with both, as
with `exudyn.symbolics.kinematics` (#3235). symbolicJointJacobianTest.py writes the screw joint so.

MarkerBodyUser is a marker on any number of bodies: its `positionUserFunction(mbs, t, itemNumber, qRef, qTotal, q_t,
parameters)` gets the coordinates of the nodes of these bodies, body by body, and every built-in connector, joint, load
and sensor acts at that point (#3065). `providedMarkerType` says what it provides: `exu.MarkerType.Position`, the
default, or `exu.MarkerType.Position | exu.MarkerType.Orientation` with a `rotationMatrixUserFunction` for a rigid
marker; Assemble refuses a rotation function without Orientation and Orientation without it (#3103). The Jacobian
functions of MarkerBodyUser, NodeUser and ObjectUserBody are required where a connector or joint is on the item, through
a marker - the rotation Jacobian if it requests the orientation -, and Assemble refuses it without them; they are not
approximated, and a user item without connectors, a user beam with markers on its nodes, needs none (#3107).

MarkerNodeUser is a coordinate marker on any number of nodes: its `coordinateUserFunction(mbs, t, itemNumber, qRef,
qTotal, q_t, parameters)` gets the ODE2 coordinates of these nodes, node by node, and returns a scalar, e.g. the distance
of two points; `coordinateJacobianUserFunction` returns its derivative by these coordinates, a vector. CoordinateConstraint,
CoordinateSpringDamper and LoadCoordinate act on it as on MarkerNodeCoordinate; a connector on it without the Jacobian
function is refused at Assemble. The derivative of the Jacobian is not given, so a nonlinear coordinate in a
CoordinateConstraint converges more slowly in Newton (#3236).

(sec-useritemcreator)=
## User items with the interfaces of the built-in items

`UserItemCreator(mbs)` of `exudyn.symbolics.userItems` has Create functions with the names and arguments of those of
`mbs` - CreateGround, CreateMassPoint, CreateRigidBody, CreateSpringDamper, CreateTorsionalSpringDamper,
CreateCartesianSpringDamper, CreateRigidBodySpringDamper, CreateSphereSphereContact, CreateRevoluteJoint,
CreatePrismaticJoint, CreateSphericalJoint, CreateDistanceConstraint, CreateCoordinateConstraint, CreateForce,
CreateTorque and CreateKinematicTree, with AddKinematicTreeMarker for its markers - and creates user items instead of the built-in objects, with the same nodes,
markers and loads. A script
written with `creator = mbs` builds the same system of user items with `creator = UserItemCreator(mbs)`:

- the user functions are Python functions, so that the system runs in Exudyn as built, with the results of the
  built-in items;
- `creator.Record()` replaces them by symbolic user functions, one recording per kind of item, which run at C++ speed
  and which the {ref}`symbolic system <sec-symbolicsystem>` takes;
- an argument a user item does not support raises, naming it; a parameter may be a named `exudyn.symbolic.Real`.

`CreateKinematicTree` creates a kinematic tree as one user body on the node of its joint coordinates (#3508): its mass
matrix by composite rigid bodies and its forces by the recursive Newton-Euler algorithm - gravity,
joint forces, P and D control -, as `ObjectKinematicTree` computes them. The joint types and the parents of the links
are constants of the user functions, so there is one recording per topology; the link data, the gravity, the joint
forces, gains and offsets and the forces and torques per link (`linkForces`, `linkTorques`) are the parameters of the
body. The links are drawn by a `graphicsDataUserFunction`. A `forceUserFunction` is refused, as a Python function
cannot be recorded with the tree; forces on the joints over time are loads on the coordinates of its node.
With `baseNodeNumber`, a `NodeRigidBodyEP`, the base floats as in `ObjectKinematicTree` (#3511): the root links sit in
the frame of the node, shifted by `baseOffset`, and the body adds the rows of the node's seven coordinates; the mass of
the base is a rigid body of its own on the node. The Euler-parameter constraint of the node is handled by the solvers,
the implicit ones as algebraic equation and the explicit ones as described in
{ref}`sec-explicitsolver-eulerparameters`.
`creator.AddKinematicTreeMarker(tree, linkNumber, localPosition, localRotation)` puts a rigid marker on a link, as
`MarkerKinematicTreeRigid` on `ObjectKinematicTree` (#3513): a `MarkerBodyUser` on the tree with the frame of the link,
turned by `localRotation` (#3517), at the local position and its Jacobians, recorded by `Record()` with one recording per
link and topology. Joints,
connectors, loads, sensors and the spheres of `GeneralContact` act on the links through it. It has a copy of the
parameters of the tree; `creator.SetKinematicTreeParameter(tree, name, value)`, with the names of `ObjectKinematicTree`
for `mbs.SetObjectParameter` - the gravity, the joint forces, gains and offsets, the link forces and torques -, sets a
parameter in the tree and in its markers, e.g. for the control of the joints in a `preStepUserFunction` (#3518);
`GetKinematicTreeParameter` reads it. `Robot.CreateKinematicTree(mbs, userItemCreator=creator)` of `exudyn.robotics`
creates a robot as such a tree (#3519). The
{ref}`symbolic system <sec-symbolicsystem>` takes the tree, its markers and the connectors, distance constraints and
loads on them (#3515). The joints of the creator - `CreateRevoluteJoint`, `CreatePrismaticJoint`,
`CreateSphericalJoint` and `CreateDistanceConstraint` - take such a marker in `itemNumbers` as those of `mbs` take a
marker: it sets the position of the joint, and a joint with a frame takes a copy of it turned into that frame (#3517).

The functions are described in {ref}`sec-module-symbolics.useritems`.

## Example

Two mass points on springs as user bodies of one kind - each with its own mass and stiffness, gravity through the mass
integral, drawn as spheres - with one symbolic recording of the force for both:

```python
import exudyn as exu
from exudyn.utilities import *
from exudyn.advancedUtilities import CreateSymbolicUserFunction, ParameterLayout
import exudyn.graphics as graphics
import numpy as np

SC = exu.SystemContainer()
mbs = SC.AddSystem()

#a mass on a spring as user body: the parameters named by a layout
layout = ParameterLayout([('mass', 1), ('stiffness', 1)])

def UFmass(mbs, t, itemNumber, qRef, qTotal, q_t, parameters):
    return layout.ToDict(parameters)['mass']*np.eye(3)

def UFforce(mbs, t, itemNumber, qRef, qTotal, q_t, parameters):
    return -layout.ToDict(parameters)['stiffness']*(qTotal - qRef)   #the spring acts on the displacement

def UFposition(mbs, t, itemNumber, localPosition, qRef, qTotal, q_t, parameters):
    return qTotal + localPosition

def UFpositionJacobian(mbs, t, itemNumber, localPosition, qRef, qTotal, q_t, parameters):
    return np.eye(3)

def UFmassIntegral(mbs, t, itemNumber, qRef, qTotal, q_t, parameters):
    return layout.ToDict(parameters)['mass']*np.eye(3)               #int(rho J_pos dV): gravity acts on it

bodies = []
for (i, value) in enumerate([{'mass': 2., 'stiffness': 50.}, {'mass': 0.5, 'stiffness': 200.}]):
    node = mbs.AddNode(NodePoint(referenceCoordinates=[i, 0, 0], initialCoordinates=[0, 0.1, 0]))
    bodies += [mbs.AddObject(ObjectUserBody(nodeNumbers=[node], parameters=layout.ToVector(value),
                                            constantMassMatrix=True, massMatrixUserFunction=UFmass,
                                            forceUserFunction=UFforce, massIntegralUserFunction=UFmassIntegral,
                                            positionUserFunction=UFposition, positionJacobianUserFunction=UFpositionJacobian,
                                            visualization=VObjectUserBody(graphicsData=[graphics.Sphere(radius=0.1)])))]
    mbs.AddLoad(LoadMassProportional(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=bodies[-1])),
                                     loadVector=[0, -9.81, 0]))

#one symbolic recording of the force serves both bodies, each with its own parameters
symbolicForce = CreateSymbolicUserFunction(mbs, UFforce, 'forceUserFunction', bodies[0])
for body in bodies:
    mbs.SetObjectParameter(body, 'forceUserFunction', symbolicForce)

mbs.Assemble()
mbs.SolveDynamic()
```

Every user item has a short example on its reference page. The test models are complete examples, each compared with a
built-in item or an exact solution, and run alone they show their bodies and open the SolutionViewer:
userRigidBodyTest.py (a rigid body), userANCFCable2DTest.py and userMassIntegralTest.py (a 2D ANCF cable element),
userANCFBeam3DTest.py (a fully parametrized ANCF beam on NodeUser), userTetrahedronTest.py (a solid element),
userParametersTest.py, userOutputVariablesTest.py, userGraphicsDataTest.py, userNodeTest.py, userConnectorTest.py,
userJointTest.py and userMarkerTest.py,
in `python/TestModels`.
