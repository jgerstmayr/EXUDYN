#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# Marker item definitions
#
# Details:  The input of the generators for marker items.
#           This IS Python: import it and read "definitions", a list of dicts.
#
#           ORDER MATTERS. The generators emit in the order the definitions appear,
#           and the generated C++/pybind/RST is compared byte-for-byte, so
#           reordering this list changes generated files. Append at the end unless
#           you mean to reorder.
#
#           Only descriptions, LaTeX and C++ code are raw strings; every other field
#           is a name, a flag constant or a short literal and needs no escaping.
#
#           The constants come from definitionTypes.py, which is hand-written: a
#           value used here with no constant there stops the emit and says what to
#           add, so the two can never drift apart silently.
#
#           DESCRIPTIONS: read definitions/README.md, section "Writing a
#           description", before writing or changing one - what the text may
#           contain, and how it is checked.
#
# Contents: MarkerBodyMass, MarkerBodyPosition, MarkerBodyRigid, MarkerNodePosition, MarkerNodeRigid, MarkerNodeCoordinate, ...
#
# Author:   Johannes Gerstmayr (Original implementation / Maintainer / Prompting)
# AI-use:   Modified by Anthropic Claude Code
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

from definitionTypes import *
from outputVariableTypes import *
from outputVariableDescriptions import *

definitions = []
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   MarkerBodyMass   ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
definitions.append(ItemDefinition(
    className='MarkerBodyMass',
    cParentClass=ParentClassCMarker,
    overallDescription=r'A marker attached to the body mass; use this marker to apply a body-load (e.g. gravitational force).',
    classType=ClassTypeMarker,
    miniExample=r"""    #gravity on a planar rigid body: the load acts on the mass of the whole body
    node = mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[0.5,0.2,0]))
    body = mbs.AddObject(ObjectRigidBody2D(nodeNumber=node, mass=2, inertia=0.1))
    mMass = mbs.AddMarker(MarkerBodyMass(bodyNumber=body))
    mbs.AddLoad(LoadMassProportional(markerNumber=mMass, loadVector=[0,-9.81,0]))

    mbs.Assemble()
    mbs.SolveDynamic()

    #free fall: y = -g/2*t^2 at t=1, independent of the mass
    exu.sys['testResult'] = mbs.GetNodeOutput(node, exu.OutputVariableType.Displacement)[1] #-4.905
    """,
    miniExamplePerformanceTest={'numberOfSteps': 1584910},
    examples=['Examples/basicTutorial2024.py', 'Examples/notebooks/tutorialSpringDamperCreate.py', 'Examples/notebooks/tutorialRigidBody.py', 'Examples/notebooks/tutorialRigidBodyCreate.py'],
    detailedDescription=r"""    #### Marker quantities

    None that a connector reads: the marker exists to take a load proportional to the mass of the body,
    `LoadMassProportional`, and provides only its Jacobian.

    #### Jacobians

    The mass-weighted integral of the position Jacobian over the body,

    $$
    \Jm_{m} = \int_V \rho\, \frac{\partial \LU{0}{\pv}}{\partial \qv}\, dV ,
    $$

    which the body computes (its access function `DisplacementMassIntegral_q`); a load vector
    $\LU{0}{\bv}$ per unit mass gives $\Qm = \Jm_{m}\tp \LU{0}{\bv}$. For a rigid body it is the mass
    times the position Jacobian of the center of mass.
    """,
    mainParentClass=MainParentClassMainMarker,
    visuParentClass=VisuParentClassVisualizationMarker,
    members=[
        ItemParameter(type=TString, destination=DestMain, fromParent=True,
            pythonName='name',
            defaultValue=NoDefaultValue,
            description=r"marker's unique name"),
        ItemParameter(type=TIndex(ItemObject), destination=DestComp+DestParam,
            pythonName='bodyNumber',
            defaultValue=DVInvalidIndex,
            description=r'body number to which marker is attached to'),
        ItemFunctionDef('GetObjectNumber',
            implementation='return parameters.bodyNumber;'),
        ItemFunctionDef('SetObjectNumber',
            args='Index objectNumber, Index localIndex = 0',
            implementation='parameters.bodyNumber = objectNumber;'),
        ItemFunctionDef('GetNumberOfObjects',
            implementation='return 1;'),
        ItemTypes('Marker', ['Body', 'Object', 'BodyMass'],
            description=r'return marker type (for body treatment in computation)'),
        ItemFunctionDef('GetDimension',
            implementation='return 3;'),
        ItemFunctionDef('GetPosition',
            description='return position of marker at local position (0,0,0) of the body'),
        ItemFunctionDef('ComputeMarkerData'),
        ItemFunction(type='const char*', destination=DestMain, cFlags=CFConst,
            pythonName='GetTypeName',
            implementation='return "BodyMass";',
            description=r"Get type name of marker (without keyword 'Marker'...!); could also be realized via a string -> type conversion?"),
        ItemParameter(type=TBool, destination=DestVisu, fromParent=True,
            pythonName='show',
            defaultValue=True,
            description=r'set true, if item is shown in visualization and false if it is not shown'),
        ItemFunctionDef('UpdateGraphics'),
        ],
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   MarkerBodyPosition   ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
definitions.append(ItemDefinition(
    className='MarkerBodyPosition',
    cParentClass=ParentClassCMarker,
    overallDescription=r"""A position body-marker attached to a local (body-fixed) position $\pLocB = [b_0,\; b_1,\; b_2]$ ($x$, $y$, and $z$ coordinates) of the body. It provides position information as well as the according derivatives (=velocity and derivative of position w.r.t. body coordinates). It can be used for connectors, joints or loads where position is required. If connectors also require orientation information, use a MarkerBodyRigid.""",
    classType=ClassTypeMarker,
    miniExample=r"""    #a point of a body - here of the ground, at a local position - connected to a mass point by a spring
    node = mbs.AddNode(NodePoint(referenceCoordinates=[1,0,0]))
    body = mbs.AddObject(ObjectMassPoint(nodeNumber=node, mass=1))
    mBody = mbs.AddMarker(MarkerBodyPosition(bodyNumber=body, localPosition=[0,0,0]))
    mGround = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oGround, localPosition=[1,0,0]))
    mbs.AddObject(ObjectConnectorCartesianSpringDamper(markerNumbers=[mGround, mBody], stiffness=[100,100,100]))
    mbs.AddLoad(LoadForceVector(markerNumber=mBody, loadVector=[0,0,-10]))

    mbs.Assemble()
    mbs.SolveStatic()

    #the spring is stretched by F/k
    exu.sys['testResult'] = mbs.GetNodeOutput(node, exu.OutputVariableType.Displacement)[2] #-0.1
    """,
    miniExamplePerformanceTest={'numberOfSteps': 920110},
    examples=['Examples/notebooks/tutorialSpringDamperCreate.py', 'Examples/notebooks/tutorialRigidBodyCreate.py', 'Examples/rigidPendulum.py', 'Examples/pendulum2Dconstraint.py', 'Examples/cartesianSpringDamper.py'],
    detailedDescription=r"""    #### Marker quantities

    | quantity | symbol | as computed |
    |---|---|---|
    | position | $\LU{0}{\pv}_m$ | the output variable `Position` of the body at the local position $\pLocB$ |
    | velocity | $\LU{0}{\vv}_m$ | the output variable `Velocity` of the body at $\pLocB$ |

    Both are global. $\pLocB$ is given in the body frame, from the reference point of the body.

    #### Jacobians

    The position Jacobian is the derivative of the velocity of the point with respect to the velocity
    coordinates of the body,

    $$
    \LU{0}{\Jm_{pos}} = \frac{\partial \LU{0}{\vv}_m}{\partial \dot\qv} ,
    $$

    which the body computes (its access function `TranslationalVelocity_qt`). For a rigid body it
    contains the rotation of the local position, see the page of the body.
    """,
    mainParentClass=MainParentClassMainMarker,
    visuParentClass=VisuParentClassVisualizationMarker,
    members=[
        ItemParameter(type=TString, destination=DestMain, fromParent=True,
            pythonName='name',
            defaultValue=NoDefaultValue,
            description=r"marker's unique name"),
        ItemParameter(type=TIndex(ItemObject), destination=DestComp+DestParam,
            pythonName='bodyNumber',
            defaultValue=DVInvalidIndex,
            description=r'body number to which marker is attached to'),
        ItemParameter(type=TVectorND(3), destination=DestComp+DestParam,
            pythonName='localPosition',
            defaultValue=DVZeroVector3D,
            description=r"""$\pLocB$local body position of marker; e.g. local (body-fixed) position where force is applied to"""),
        ItemFunctionDef('GetObjectNumber',
            implementation='return parameters.bodyNumber;'),
        ItemFunctionDef('SetObjectNumber',
            args='Index objectNumber, Index localIndex = 0',
            implementation='parameters.bodyNumber = objectNumber;'),
        ItemFunctionDef('GetNumberOfObjects',
            implementation='return 1;'),
        ItemTypes('Marker', ['Body', 'Object', 'Position', 'JacobianDerivativeAvailable', 'JacobianDerivativeNonZero'],
            description=r'return marker type (for body treatment in computation)'),
        ItemFunctionDef('GetDimension',
            implementation='return 3;'),
        ItemFunctionDef('GetPosition'),
        ItemFunctionDef('GetVelocity'),
        ItemFunctionDef('ComputeMarkerData'),
        ItemFunctionDef('ComputeMarkerDataJacobianDerivative'),
        ItemFunctionDef('GetVelocity_q'),
        ItemFunctionDef('GetRadialKinematics'),
        ItemFunction(type='const char*', destination=DestMain, cFlags=CFConst,
            pythonName='GetTypeName',
            implementation='return "BodyPosition";',
            description=r"Get type name of marker (without keyword 'Marker'...!); could also be realized via a string -> type conversion?"),
        ItemFunction(type=TBool, destination=DestComp, cFlags=CFConst,
            pythonName='GetLocalPosition', args='Vector3D& localPosition',
            implementation='localPosition = parameters.localPosition; return true;',
            description=r'the local position on the body, for the check of IsValidLocalPosition at Assemble() (#2744)'),
        ItemFunction(type=TIndex, destination=DestComp, cFlags=CFConst,
            pythonName='GetODE2Size', args='const CSystemData& cSystemData, MarkerTemp& temp',
            description=r'number of ODE2 coordinates of the body (#2745)'),
        ItemFunction(type=Tvoid, destination=DestComp, cFlags=CFConst,
            pythonName='AddGeneralizedForce', args='const CSystemData& cSystemData, const Vector3D& force, MarkerTemp& temp, LinkedDataVector& ode2Lhs',
            description=r'add J_pos^T force at the local position to ode2Lhs, through the body (#2745)'),
        ItemParameter(type=TBool, destination=DestVisu, fromParent=True,
            pythonName='show',
            defaultValue=True,
            description=r'set true, if item is shown in visualization and false if it is not shown'),
        ItemFunctionDef('UpdateGraphics'),
        ],
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   MarkerBodyRigid   +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
definitions.append(ItemDefinition(
    className='MarkerBodyRigid',
    image='itemImages/MarkerBodyRigid.png', #the representative image of the page (#2830)
    cParentClass=ParentClassCMarker,
    overallDescription=r"""A rigid-body (position+orientation) body-marker attached to a local (body-fixed) position $\pLocB = [b_0,\; b_1,\; b_2]$ ($x$, $y$, and $z$ coordinates) of the body. It provides position and orientation (rotation), as well as the according derivatives. It can be used for most connectors, joints or loads where either position, position and orientation, or orientation are required.""",
    classType=ClassTypeMarker,
    miniExample=r"""    #position and orientation of a rigid body: a torque on it, held by a rigid body spring-damper
    inertia = InertiaCuboid(density=1000, sideLengths=[0.4,0.2,0.1])
    node = mbs.AddNode(NodeRigidBodyEP(referenceCoordinates=[1,0,0]+eulerParameters0))
    body = mbs.AddObject(ObjectRigidBody(nodeNumber=node, mass=inertia.Mass(),
                                         inertia=inertia.GetInertia6D()))
    mBody = mbs.AddMarker(MarkerBodyRigid(bodyNumber=body))
    mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround, localHT=exu.HT(translation=[1,0,0])))
    mbs.AddObject(ObjectConnectorRigidBodySpringDamper(markerNumbers=[mGround, mBody],
                                                       stiffness=np.diag([1e4,1e4,1e4, 100,100,100]),
                                                       damping=np.zeros((6,6))))
    mbs.AddLoad(LoadTorqueVector(markerNumber=mBody, loadVector=[0,0,1]))

    mbs.Assemble()
    mbs.SolveStatic()

    #rotation about z: M/k_rot, for the small angle
    exu.sys['testResult'] = mbs.GetNodeOutput(node, exu.OutputVariableType.Rotation)[2] #0.01
    """,
    miniExamplePerformanceTest={'numberOfSteps': 226940},
    examples=['Examples/notebooks/tutorialSpringDamperCreate.py', 'Examples/notebooks/tutorialRigidBody.py', 'Examples/notebooks/tutorialRigidBodyCreate.py'],
    detailedDescription=r"""    #### Marker quantities

    | quantity | symbol | as computed |
    |---|---|---|
    | position | $\LU{0}{\pv}_m$ | the output variable `Position` of the body at the local position $\pLocB$ |
    | velocity | $\LU{0}{\vv}_m$ | the output variable `Velocity` of the body at $\pLocB$ |
    | rotation matrix | $\LU{0m}{\Rot} = \LU{0b}{\Rot} \LU{bm}{\Rot}$ | the rotation $\LU{0b}{\Rot}$ of the body at $\pLocB$ (for a rigid body the rotation of the body), turned by the rotation $\LU{bm}{\Rot}$ of `localHT` |
    | angular velocity | $\LU{m}{\tomega} = \LU{bm}{\Rot}\tp \LU{b}{\tomega}$ | the angular velocity of the body at $\pLocB$, in the marker frame |

    Position, velocity and rotation matrix are global quantities; the angular velocity is local.
    $\pLocB$ is given in the body frame, from the reference point of the body. The marker frame is
    `localHT` = $[\LU{bm}{\Rot}\;\pLocB;\;\Null\tp\;1]$ in the body frame: `localPosition` is its
    translation, and its rotation is the unit matrix unless `localHT` is given. The Jacobians are
    global and do not depend on $\LU{bm}{\Rot}$.

    #### Jacobians

    $$
    \LU{0}{\Jm_{pos}} = \frac{\partial \LU{0}{\vv}_m}{\partial \dot\qv} , \quad
    \LU{0}{\Jm_{rot}} = \frac{\partial \LU{0}{\tomega}_m}{\partial \dot\qv} ,
    $$

    the derivatives of the global velocity and angular velocity with respect to the velocity
    coordinates of the body (its access functions `TranslationalVelocity_qt` and
    `AngularVelocity_qt`). For `ObjectRigidBody` they are computed from its node directly, with the
    velocity transformation $\LU{0}{\Gm}$ of the rotation parameters in $\LU{0}{\Jm_{rot}}$.
    """,
    mainParentClass=MainParentClassMainMarker,
    visuParentClass=VisuParentClassVisualizationMarker,
    members=[
        ItemParameter(type=TString, destination=DestMain, fromParent=True,
            pythonName='name',
            defaultValue=NoDefaultValue,
            description=r"marker's unique name"),
        ItemParameter(type=TIndex(ItemObject), destination=DestComp+DestParam,
            pythonName='bodyNumber',
            defaultValue=DVInvalidIndex,
            description=r'body number to which marker is attached to'),
        ItemParameter(type=TVectorND(3), destination=DestComp+DestParam,
            pythonName='localPosition',
            defaultValue=CppValue('Vector3D({0.,0.,0.})', 'None', 'None (zero)'),
            deprecated=Deprecated('1.13.326', 2031, advice='use localHT, e.g. localHT=exu.HT(translation=localPosition), which gives the position and the rotation of the marker frame'),
            description=r"""$\pLocB$local body position of marker; e.g. local (body-fixed) position where force is applied to; the translation of localHT""",
            partOfHT='localHT'),
        ItemParameter(type=THomogeneousTransformation, destination=DestComp+DestParam,
            pythonName='localHT',
            defaultValue=CppValue('HomogeneousTransformation()', 'None', 'None (identity)'),
            description=r"""$\LU{b}{\Hm}_{m}$the frame of the marker in the body frame, as homogeneous transformation: its translation is localPosition, its rotation $\LU{bm}{\Rot}$ turns the marker frame against the body; a 4x4 matrix, its 16 values row by row or an exu.HT; None: not given; given together with localPosition, both must agree"""),
        ItemFunctionDef('GetObjectNumber',
            implementation='return parameters.bodyNumber;'),
        ItemFunctionDef('SetObjectNumber',
            args='Index objectNumber, Index localIndex = 0',
            implementation='parameters.bodyNumber = objectNumber;'),
        ItemFunctionDef('GetNumberOfObjects',
            implementation='return 1;'),
        ItemTypes('Marker', ['Body', 'Object', 'Position', 'Orientation', 'JacobianDerivativeAvailable', 'JacobianDerivativeNonZero'],
            description=r'return marker type (for body treatment in computation)'),
        ItemFunctionDef('GetDimension',
            implementation='return 3;'),
        ItemFunctionDef('GetPosition'),
        ItemFunctionDef('GetVelocity'),
        ItemFunctionDef('GetRotationMatrix',
            description='return configuration dependent rotation matrix of node; returns always a 3D Matrix'),
        ItemFunctionDef('GetAngularVelocity'),
        ItemFunctionDef('GetAngularVelocityLocal',
            description='return configuration dependent local (=body-fixed) angular velocity of node; returns always a 3D Vector'),
        ItemFunctionDef('ComputeMarkerData'),
        ItemFunctionDef('ComputeMarkerDataJacobianDerivative'),
        ItemFunctionDef('GetVelocity_q'),
        ItemFunctionDef('GetRadialKinematics'),
        ItemFunction(type=TIndex, destination=DestComp, cFlags=CFConst,
            pythonName='GetKinematicsRigid', args='const CSystemData& cSystemData, MarkerRigid<Real>& kinematics, MarkerTemp& temp',
            description=r'frame and velocities through the body, without the Jacobians; the body keeps in temp what it needs for AddGeneralizedForceTorque (#2745)'),
        ItemFunction(type=Tvoid, destination=DestComp, cFlags=CFConst,
            pythonName='AddGeneralizedForceTorque', args='const CSystemData& cSystemData, const Vector3D& force, const Vector3D& torque, MarkerTemp& temp, LinkedDataVector& ode2Lhs',
            description=r'add J_pos^T force + J_rot^T torque at the local position to ode2Lhs, through the body (#2745)'),
        ItemFunction(type='const char*', destination=DestMain, cFlags=CFConst,
            pythonName='GetTypeName',
            implementation='return "BodyRigid";',
            description=r"Get type name of marker (without keyword 'Marker'...!); could also be realized via a string -> type conversion?"),
        ItemFunction(type=TBool, destination=DestComp, cFlags=CFConst,
            pythonName='GetLocalPosition', args='Vector3D& localPosition',
            implementation='localPosition = parameters.localHT.GetTranslation(); return true;',
            description=r'the local position on the body, for the check of IsValidLocalPosition at Assemble() (#2744)'),
        ItemParameter(type=TBool, destination=DestVisu, fromParent=True,
            pythonName='show',
            defaultValue=True,
            description=r'set true, if item is shown in visualization and false if it is not shown'),
        ItemFunctionDef('UpdateGraphics'),
        ],
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   MarkerNodePosition   ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
definitions.append(ItemDefinition(
    className='MarkerNodePosition',
    cParentClass=ParentClassCMarker,
    #the node types the node must provide, each entry a list of alternatives: it generates
    #GetRequestedNodeTypes() of the Main class, which Assemble checks and mbs.Inspect answers (#2817),
    #and the page of the marker and of the nodes say it (#2725)
    requestedNodeTypes=[['Position', 'Position2D']],
    overallDescription=r'A node-Marker attached to a position-based node. It can be used for connectors, joints or loads where position is required. If connectors also require orientation information, use a MarkerNodeRigid.',
    classType=ClassTypeMarker,
    miniExample=r"""    #the position of a node: a mass hanging on a spring from a ground node, released at rest
    nMass = mbs.AddNode(NodePoint(referenceCoordinates=[0,0,-1]))
    mbs.AddObject(ObjectMassPoint(nodeNumber=nMass, mass=1))
    mMass = mbs.AddMarker(MarkerNodePosition(nodeNumber=nMass))
    mFixed = mbs.AddMarker(MarkerNodePosition(nodeNumber=nGround))
    k = (2*np.pi)**2 #1 Hz
    mbs.AddObject(ObjectConnectorSpringDamper(markerNumbers=[mFixed, mMass], stiffness=k, referenceLength=1))
    mbs.AddLoad(LoadForceVector(markerNumber=mMass, loadVector=[0,0,-9.81]))

    mbs.Assemble()
    simulationSettings = exu.SimulationSettings()
    simulationSettings.timeIntegration.endTime = 0.5 #half a period
    mbs.SolveDynamic(simulationSettings)

    #lowest point: twice the static deflection, -2*g/k
    exu.sys['testResult'] = mbs.GetNodeOutput(nMass, exu.OutputVariableType.Displacement)[2] #-0.497
    """,
    miniExamplePerformanceTest={'numberOfSteps': 956230},
    examples=['Examples/doublePendulum2D.py', 'Examples/pendulum2Dconstraint.py', 'Examples/interactiveTutorial.py', 'Examples/simple4linkPendulumBing.py', 'TestModels/connectors/connectorGravityTest.py'],
    detailedDescription=r"""    #### Marker quantities

    | quantity | symbol | as computed |
    |---|---|---|
    | position | $\LU{0}{\pv}_m$ | the position of the node, as its output variable `Position` |
    | velocity | $\LU{0}{\vv}_m$ | the velocity of the node, as its output variable `Velocity` |

    Both are global, or in the frame the object reads the node in (see the page of the node).

    #### Jacobians

    The position Jacobian of the node, $\LU{0}{\Jm_{pos}} = \partial \LU{0}{\pv} / \partial \qv$ with
    respect to the node's coordinates: the unit matrix for `NodePoint`, the first three columns for a
    rigid body node, and for a 2D node the $x$ and $y$ rows.
    """,
    mainParentClass=MainParentClassMainMarker,
    visuParentClass=VisuParentClassVisualizationMarker,
    members=[
        ItemParameter(type=TString, destination=DestMain, fromParent=True,
            pythonName='name',
            defaultValue=NoDefaultValue,
            description=r"marker's unique name"),
        ItemParameter(type=TIndex(ItemNode), destination=DestComp+DestParam,
            pythonName='nodeNumber',
            defaultValue=DVInvalidIndex,
            description=r'node number to which marker is attached to'),
        ItemFunctionDef('GetNodeNumber',
            implementation='return parameters.nodeNumber;',
            description='general access to node number'),
        ItemFunctionDef('SetNodeNumber',
            implementation='parameters.nodeNumber = nodeNumber;'),
        ItemTypes('Marker', ['Node', 'Position', 'JacobianDerivativeAvailable'],
            description=r'return marker type (for node treatment in computation)'),
        ItemFunctionDef('GetDimension',
            implementation='return 3;'),
        ItemFunctionDef('GetPosition'),
        ItemFunctionDef('GetVelocity'),
        ItemFunctionDef('ComputeMarkerData'),
        ItemFunctionDef('ComputeMarkerDataJacobianDerivative'),
        ItemFunctionDef('GetVelocity_q'),
        ItemFunction(type='const char*', destination=DestMain, cFlags=CFConst,
            pythonName='GetTypeName',
            implementation='return "NodePosition";',
            description=r"Get type name of marker (without keyword 'Marker'...!); could also be realized via a string -> type conversion?"),
        ItemFunction(type=TIndex, destination=DestComp, cFlags=CFConst,
            pythonName='GetODE2Size', args='const CSystemData& cSystemData, MarkerTemp& temp',
            description=r'number of ODE2 coordinates of the node, 0 for a ground node (#2745)'),
        ItemFunction(type=Tvoid, destination=DestComp, cFlags=CFConst,
            pythonName='AddGeneralizedForce', args='const CSystemData& cSystemData, const Vector3D& force, MarkerTemp& temp, LinkedDataVector& ode2Lhs',
            description=r'add J_pos^T force of the node to ode2Lhs, without the marker data (#2745)'),
        ItemParameter(type=TBool, destination=DestVisu, fromParent=True,
            pythonName='show',
            defaultValue=True,
            description=r'set true, if item is shown in visualization and false if it is not shown'),
        ItemFunctionDef('UpdateGraphics'),
        ],
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   MarkerNodeRigid   +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
definitions.append(ItemDefinition(
    className='MarkerNodeRigid',
    cParentClass=ParentClassCMarker,
    requestedNodeTypes=[['Position', 'Position2D'], ['Orientation', 'Orientation2D']],
    overallDescription=r'A rigid-body (position+orientation) node-marker attached to a rigid-body node. It provides position and orientation (rotation), as well as the according derivatives. It can be used for most connectors, joints or loads where either position, position and orientation, or orientation are required.',
    classType=ClassTypeMarker,
    miniExample=r"""    #position and orientation of a rigid body node: a torque spins the body up
    inertia = InertiaCuboid(density=1000, sideLengths=[0.4,0.2,0.1])
    node = mbs.AddNode(NodeRigidBodyRxyz(referenceCoordinates=[0.5,0.2,0.1, 0,0,0]))
    mbs.AddObject(ObjectRigidBody(nodeNumber=node, mass=inertia.Mass(),
                                  inertia=inertia.GetInertia6D()))
    mNode = mbs.AddMarker(MarkerNodeRigid(nodeNumber=node))
    mbs.AddLoad(LoadTorqueVector(markerNumber=mNode, loadVector=[0,0,1]))

    mbs.Assemble()
    mbs.SolveDynamic()

    #angle = M/(2*J_zz)*t^2 at t=1
    Jzz = inertia.GetInertia6D()[2]
    exu.sys['testResult'] = mbs.GetNodeOutput(node, exu.OutputVariableType.Rotation)[2]*2*Jzz #1
    """,
    miniExamplePerformanceTest={'numberOfSteps': 547540},
    examples=['TestModels/connectors/connectorRigidBodySpringDamperTest.py'],
    detailedDescription=r"""    #### Marker quantities

    | quantity | symbol | as computed |
    |---|---|---|
    | position | $\LU{0}{\pv}_m$ | the position of the node |
    | velocity | $\LU{0}{\vv}_m$ | the velocity of the node |
    | rotation matrix | $\LU{0m}{\Rot} = \LU{0n}{\Rot} \LU{nm}{\Rot}$ | the rotation matrix of the node, turned by the rotation $\LU{nm}{\Rot}$ of `localHT` |
    | angular velocity | $\LU{m}{\tomega} = \LU{nm}{\Rot}\tp \LU{n}{\tomega}$ | the angular velocity of the node, in the marker frame |

    The translation of `localHT` must be zero: the marker is at the node.

    #### Jacobians

    $$
    \LU{0}{\Jm_{pos}} = \frac{\partial \LU{0}{\pv}}{\partial \qv} , \quad
    \LU{0}{\Jm_{rot}} = \frac{\partial \LU{0}{\tomega}}{\partial \dot\qv} ,
    $$

    with respect to the coordinates of the node; for a rigid body node $\LU{0}{\Jm_{rot}}$ is the
    velocity transformation $\LU{0}{\Gm}$ of its rotation parameters in the rotation columns, see the
    page of the node. For a slope node the orientation is that of its slope vector(s).
    """,
    mainParentClass=MainParentClassMainMarker,
    visuParentClass=VisuParentClassVisualizationMarker,
    members=[
        ItemParameter(type=TString, destination=DestMain, fromParent=True,
            pythonName='name',
            defaultValue=NoDefaultValue,
            description=r"marker's unique name"),
        ItemParameter(type=TIndex(ItemNode), destination=DestComp+DestParam,
            pythonName='nodeNumber',
            defaultValue=DVInvalidIndex,
            description=r'node number to which marker is attached to'),
        ItemParameter(type=THomogeneousTransformation, destination=DestComp+DestParam,
            pythonName='localHT',
            defaultValue=CppValue('HomogeneousTransformation()', 'None', 'None (identity)'),
            description=r"""$\LU{n}{\Hm}_{m}$the frame of the marker in the node frame, as homogeneous transformation: its rotation turns the marker frame against the node; its translation must be zero for now; a 4x4 matrix, its 16 values row by row or an exu.HT; None: the node frame"""),
        ItemFunctionDef('GetNodeNumber',
            implementation='return parameters.nodeNumber;',
            description='general access to node number'),
        ItemFunctionDef('SetNodeNumber',
            implementation='parameters.nodeNumber = nodeNumber;'),
        ItemTypes('Marker', ['Node', 'Position', 'Orientation', 'JacobianDerivativeAvailable', 'JacobianDerivativeNonZero'],
            description=r'return marker type (for node treatment in computation)'),
        ItemFunctionDef('GetDimension',
            implementation='return 3;'),
        ItemFunctionDef('GetPosition'),
        ItemFunctionDef('GetVelocity'),
        ItemFunctionDef('GetRotationMatrix',
            description='return configuration dependent rotation matrix of node; returns always a 3D Matrix'),
        ItemFunctionDef('GetAngularVelocity'),
        ItemFunctionDef('GetAngularVelocityLocal',
            description='return configuration dependent local (=body-fixed) angular velocity of node; returns always a 3D Vector'),
        ItemFunctionDef('ComputeMarkerData'),
        ItemFunctionDef('ComputeMarkerDataJacobianDerivative'),
        ItemFunctionDef('GetVelocity_q'),
        ItemFunctionDef('GetRadialKinematics'),
        ItemFunction(type=TIndex, destination=DestComp, cFlags=CFConst,
            pythonName='GetKinematicsRigid', args='const CSystemData& cSystemData, MarkerRigid<Real>& kinematics, MarkerTemp& temp',
            description=r'frame and velocities of the node, without the Jacobians; a rigid body node keeps its rotation and G matrices in temp for AddGeneralizedForceTorque, other nodes go through the marker data (#2745)'),
        ItemFunction(type=Tvoid, destination=DestComp, cFlags=CFConst,
            pythonName='AddGeneralizedForceTorque', args='const CSystemData& cSystemData, const Vector3D& force, const Vector3D& torque, MarkerTemp& temp, LinkedDataVector& ode2Lhs',
            description=r'add J_pos^T force + J_rot^T torque to ode2Lhs, the coordinates of the node (#2745)'),
        ItemFunctionDef('CheckPreAssembleConsistency'),
        ItemFunction(type='const char*', destination=DestMain, cFlags=CFConst,
            pythonName='GetTypeName',
            implementation='return "NodeRigid";',
            description=r"Get type name of marker (without keyword 'Marker'...!); could also be realized via a string -> type conversion?"),
        ItemParameter(type=TBool, destination=DestVisu, fromParent=True,
            pythonName='show',
            defaultValue=True,
            description=r'set true, if item is shown in visualization and false if it is not shown'),
        ItemFunctionDef('UpdateGraphics'),
        ],
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   MarkerNodeCoordinate   ++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
definitions.append(ItemDefinition(
    className='MarkerNodeCoordinate',
    drawing=r'The item draws nothing.',
    cParentClass=ParentClassCMarker,
    overallDescription=r"""A node-Marker attached to a ABRV:ODE2 coordinate of a node; this marker allows to connect a coordinate-based constraint or connector to a nodal coordinate (also NodeGround); for ABRV:ODE1 coordinates use `MarkerNodeODE1Coordinate`.""",
    classType=ClassTypeMarker,
    miniExample=r"""    #one coordinate of a node: a coordinate spring between the ground node and a 1D mass
    node = mbs.AddNode(Node1D(referenceCoordinates=[0]))
    mbs.AddObject(ObjectMass1D(nodeNumber=node, mass=1))
    mCoord = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=node, coordinate=0))
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0))
    mbs.AddObject(ObjectConnectorCoordinateSpringDamper(markerNumbers=[mGround, mCoord], stiffness=100))
    mbs.AddLoad(LoadCoordinate(markerNumber=mCoord, load=10))

    mbs.Assemble()
    mbs.SolveStatic()

    #the spring is stretched by F/k
    exu.sys['testResult'] = mbs.GetNodeOutput(node, exu.OutputVariableType.Coordinates) #0.1
    """,
    miniExamplePerformanceTest={'numberOfSteps': 1414030},
    examples=['Examples/notebooks/tutorialSpringDamper.py', 'Examples/coordinateSpringDamper.py', 'Examples/SliderCrank.py', 'Examples/plotSensorExamples.py', 'Examples/SpringDamperMassUserFunction.py'],
    detailedDescription=r"""    #### Marker quantities

    | quantity | symbol | as computed |
    |---|---|---|
    | coordinate | $c = q_i$ | the **current** ABRV:ODE2 coordinate `coordinate` $= i$ of the node, **without** its reference value (default) |
    | | $c = q\cRef_i + q_i$ | with `includeReferenceCoordinate = True`: the coordinate **including** its reference value |
    | its velocity | $\dot c = \dot q_i$ | the time derivative of that coordinate |

    #### Jacobians

    $\Jm = \ev_i\tp$, a row of the unit matrix: a force $f$ acts on coordinate $i$ only, $Q_i = f$.

    On a node without ABRV:ODE2 coordinates - `NodePointGround` - the coordinate is zero, or its reference
    coordinate with `includeReferenceCoordinate = True`, and the Jacobian empty, so nothing acts: this is the ground
    side of a `CoordinateSpringDamper` or a `CoordinateConstraint`.
    """,
    mainParentClass=MainParentClassMainMarker,
    visuParentClass=VisuParentClassVisualizationMarker,
    members=[
        ItemParameter(type=TString, destination=DestMain, fromParent=True,
            pythonName='name',
            defaultValue=NoDefaultValue,
            description=r"marker's unique name"),
        ItemParameter(type=TIndex(ItemNode), destination=DestComp+DestParam,
            pythonName='nodeNumber',
            defaultValue=DVInvalidIndex,
            description=r'node number to which marker is attached to'),
        ItemParameter(type=TIndex(minimum=0), destination=DestComp+DestParam, cFlags=CFMustBeGiven,
            pythonName='coordinate',
            defaultValue=DVInvalidIndex,
            description=r'coordinate of node to which marker is attached to'),
        ItemParameter(type=Tbool, destination=DestComp+DestParam,
            pythonName='includeReferenceCoordinate',
            defaultValue=False,
            description=r'if True, the value of the marker is the coordinate plus its reference value, e.g. the absolute position of a NodePoint coordinate, as for the coordinate of a NodePointGround; if False, the coordinate alone, as the displacement of a NodePoint; the velocity and the Jacobian are the same in both cases'),
        ItemFunctionDef('GetNodeNumber',
            implementation='return parameters.nodeNumber;'),
        ItemFunctionDef('SetNodeNumber',
            implementation='parameters.nodeNumber = nodeNumber;'),
        ItemFunctionDef('GetCoordinateNumber',
            implementation='return parameters.coordinate;'),
        ItemTypes('Marker', ['Node', 'Coordinate', 'JacobianDerivativeAvailable'],
            description=r'return marker type (for node treatment in computation)'),
        ItemFunctionDef('GetDimension',
            implementation='return 1;'),
        ItemFunctionDef('GetPosition'),
        ItemFunctionDef('ComputeMarkerData'),
        ItemFunctionDef('ComputeMarkerDataJacobianDerivative'),
        ItemFunctionDef('GetVelocity_q'),
        ItemFunction(type=TIndex, destination=DestComp, cFlags=CFConst,
            pythonName='GetKinematicsCoordinate', args='const CSystemData& cSystemData, MarkerCoordinate<Real>& kinematics, MarkerTemp& temp',
            description=r'the coordinate and its velocity, read from the node, without the marker data (#2745)'),
        ItemFunction(type=Tvoid, destination=DestComp, cFlags=CFConst,
            pythonName='AddGeneralizedForceCoordinate', args='const CSystemData& cSystemData, Real force, MarkerTemp& temp, LinkedDataVector& ode2Lhs',
            description=r'add the force to the coordinate (#2745)'),
        ItemFunction(type='const char*', destination=DestMain, cFlags=CFConst,
            pythonName='GetTypeName',
            implementation='return "NodeCoordinate";',
            description=r"Get type name of marker (without keyword 'Marker'...!); could also be realized via a string -> type conversion?"),
        ItemFunctionDef('CheckPreAssembleConsistency'),
        ItemFunctionDef('UpdateGraphics',
            implementation=';'),
        ],
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   MarkerNodeCoordinates   +++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
definitions.append(ItemDefinition(
    className='MarkerNodeCoordinates',
    drawing=r'The item draws nothing.',
    cParentClass=ParentClassCMarker,
    overallDescription=r"""A node-Marker attached to all ABRV:ODE2 coordinates of a node. IN CONTRAST to MarkerNodeCoordinate, the marker coordinates INCLUDE the reference values by default (`includeReferenceCoordinates`)! For ABRV:ODE1 coordinates use `MarkerNodeODE1Coordinates`.""",
    classType=ClassTypeMarker,
    miniExample=r"""    #all coordinates of two nodes, tied by a coordinate vector constraint X1 qB - X0 qA = offset; the
    #coordinates INCLUDE the reference values, so qB - qA = [1,0,0] keeps the two points where they are
    nA = mbs.AddNode(NodePoint(referenceCoordinates=[0,0,0]))
    nB = mbs.AddNode(NodePoint(referenceCoordinates=[1,0,0]))
    mbs.AddObject(ObjectMassPoint(nodeNumber=nA, mass=1))
    mbs.AddObject(ObjectMassPoint(nodeNumber=nB, mass=1))
    mA = mbs.AddMarker(MarkerNodeCoordinates(nodeNumber=nA))
    mB = mbs.AddMarker(MarkerNodeCoordinates(nodeNumber=nB))
    mbs.AddObject(ObjectConnectorCoordinateVector(markerNumbers=[mA, mB], scalingMarker0=np.eye(3),
                                                 scalingMarker1=np.eye(3), offset=[1,0,0]))
    mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=nA)), loadVector=[2,0,0]))

    mbs.Assemble()
    mbs.SolveDynamic()

    #both masses move together: a = F/(2m) = 1, x = a/2*t^2 at t=1
    exu.sys['testResult'] = mbs.GetNodeOutput(nB, exu.OutputVariableType.Displacement)[0] #0.5
    """,
    miniExamplePerformanceTest={'numberOfSteps': 757100},
    detailedDescription=r"""    #### Marker quantities

    | quantity | symbol | as computed |
    |---|---|---|
    | coordinates | $\cv = \qv\cRef + \qv$ | **all** ABRV:ODE2 coordinates of the node, **including** their reference values (default) |
    | | $\cv = \qv$ | with `includeReferenceCoordinates = False`: the coordinates alone |
    | their velocities | $\dot\cv = \dot\qv$ | the time derivatives |

    Unlike `MarkerNodeCoordinate`, the values include the reference values by default.

    #### Jacobians

    The unit matrix of the size of the node's coordinates: a vector of forces acts on the coordinates
    one by one. On a node without ABRV:ODE2 coordinates the values and the Jacobian are
    empty.
    """,
    mainParentClass=MainParentClassMainMarker,
    visuParentClass=VisuParentClassVisualizationMarker,
    members=[
        ItemParameter(type=TString, destination=DestMain, fromParent=True,
            pythonName='name',
            defaultValue=NoDefaultValue,
            description=r"marker's unique name"),
        ItemParameter(type=TIndex(ItemNode), destination=DestComp+DestParam,
            pythonName='nodeNumber',
            defaultValue=DVInvalidIndex,
            description=r'node number to which marker is attached to'),
        ItemParameter(type=Tbool, destination=DestComp+DestParam,
            pythonName='includeReferenceCoordinates',
            defaultValue=True,
            description=r'if True (default), the values of the marker are the coordinates plus their reference values, e.g. the absolute position of a NodePoint; if False, the coordinates alone, as the displacement of a NodePoint, as for MarkerNodeCoordinate; the velocities and the Jacobian are the same in both cases'),
        ItemFunctionDef('GetNodeNumber',
            implementation='return parameters.nodeNumber;'),
        ItemFunctionDef('SetNodeNumber',
            implementation='parameters.nodeNumber = nodeNumber;'),
        ItemTypes('Marker', ['Node', 'Coordinates', 'JacobianDerivativeAvailable'],
            description=r'return marker type (for node treatment in computation)'),
        ItemFunctionDef('GetDimension',
            implementation='return cSystemData.GetCNodes()[parameters.nodeNumber]->GetNumberOfODE2Coordinates();'),
        ItemFunctionDef('GetPosition'),
        ItemFunctionDef('ComputeMarkerData'),
        ItemFunctionDef('ComputeMarkerDataJacobianDerivative'),
        ItemFunction(type='const char*', destination=DestMain, cFlags=CFConst,
            pythonName='GetTypeName',
            implementation='return "NodeCoordinates";',
            description=r"Get type name of marker (without keyword 'Marker'...!); could also be realized via a string -> type conversion?"),
        ItemFunctionDef('CheckPreAssembleConsistency'),
        ItemFunctionDef('UpdateGraphics',
            implementation=';'),
        ],
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   MarkerNodeODE1Coordinate   ++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
definitions.append(ItemDefinition(
    className='MarkerNodeODE1Coordinate',
    drawing=r'The item draws nothing.',
    cParentClass=ParentClassCMarker,
    overallDescription=r'A node-Marker attached to a ABRV:ODE1 coordinate of a node.',
    classType=ClassTypeMarker,
    miniExample=r"""    #a coordinate of a first-order system: a constant input to q_t = -q + f
    node = mbs.AddNode(NodeGenericODE1(numberOfODE1Coordinates=1, referenceCoordinates=[0],
                                       initialCoordinates=[0]))
    mbs.AddObject(ObjectGenericODE1(nodeNumbers=[node], systemMatrix=[[-1]]))
    mCoord = mbs.AddMarker(MarkerNodeODE1Coordinate(nodeNumber=node, coordinate=0))
    mbs.AddLoad(LoadCoordinate(markerNumber=mCoord, load=1))

    mbs.Assemble()
    mbs.SolveDynamic(solverType=exu.DynamicSolverType.RK44)

    #q(1) = 1 - exp(-1)
    exu.sys['testResult'] = mbs.GetNodeOutput(node, exu.OutputVariableType.Coordinates) #0.632
    """,
    miniExamplePerformanceTest={'numberOfSteps': 1564820},
    detailedDescription=r"""    #### Marker quantities

    | quantity | symbol | as computed |
    |---|---|---|
    | coordinate | $c = y_i$ | the **current** ABRV:ODE1 coordinate `coordinate` $= i$ of the node |
    | | $c = y\cRef_i + y_i$ | with `includeReferenceCoordinate = True`: the coordinate **including** its reference value |

    There is no velocity: an ABRV:ODE1 coordinate has no time derivative of its own in the solver.

    #### Jacobians

    $\Jm = \ev_i\tp$, a row of the unit matrix. On a node without ABRV:ODE1 coordinates the value is zero
    and the Jacobian empty.
    """,
    mainParentClass=MainParentClassMainMarker,
    visuParentClass=VisuParentClassVisualizationMarker,
    members=[
        ItemParameter(type=TString, destination=DestMain, fromParent=True,
            pythonName='name',
            defaultValue=NoDefaultValue,
            description=r"marker's unique name"),
        ItemParameter(type=TIndex(ItemNode), destination=DestComp+DestParam,
            pythonName='nodeNumber',
            defaultValue=DVInvalidIndex,
            description=r'node number to which marker is attached to'),
        ItemParameter(type=TIndex(minimum=0), destination=DestComp+DestParam, cFlags=CFMustBeGiven,
            pythonName='coordinate',
            defaultValue=DVInvalidIndex,
            description=r'coordinate of node to which marker is attached to'),
        ItemParameter(type=Tbool, destination=DestComp+DestParam,
            pythonName='includeReferenceCoordinate',
            defaultValue=False,
            description=r'if True, the value of the marker is the coordinate plus its reference value, e.g. the absolute position of a NodePoint coordinate, as for the coordinate of a NodePointGround; if False, the coordinate alone, as the displacement of a NodePoint; the velocity and the Jacobian are the same in both cases'),
        ItemFunctionDef('GetNodeNumber',
            implementation='return parameters.nodeNumber;'),
        ItemFunctionDef('SetNodeNumber',
            implementation='parameters.nodeNumber = nodeNumber;'),
        ItemFunctionDef('GetCoordinateNumber',
            implementation='return parameters.coordinate;'),
        ItemTypes('Marker', ['Node', 'Coordinate', 'ODE1', 'JacobianDerivativeAvailable'],
            description=r'return marker type (for node treatment in computation)'),
        ItemFunctionDef('GetDimension',
            implementation='return 1;'),
        ItemFunctionDef('GetPosition'),
        ItemFunctionDef('ComputeMarkerData'),
        ItemFunctionDef('ComputeMarkerDataJacobianDerivative'),
        ItemFunction(type='const char*', destination=DestMain, cFlags=CFConst,
            pythonName='GetTypeName',
            implementation='return "NodeODE1Coordinate";',
            description=r"Get type name of marker (without keyword 'Marker'...!); could also be realized via a string -> type conversion?"),
        ItemFunctionDef('CheckPreAssembleConsistency'),
        ItemFunctionDef('UpdateGraphics',
            implementation=';'),
        ],
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   MarkerNodeRotationCoordinate   ++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
definitions.append(ItemDefinition(
    className='MarkerNodeRotationCoordinate',
    drawing=r'The item draws nothing.',
    cParentClass=ParentClassCMarker,
    #checked by Assemble, as all requestedNodeTypes (#2817)
    requestedNodeTypes=[['Orientation']],
    overallDescription=r'A node-Marker attached to a a node containing rotation; the Marker measures a rotation coordinate (Tait-Bryan angles) or angular velocities on the velocity level.',
    classType=ClassTypeMarker,
    miniExample=r"""    #a rotation coordinate of a rigid body node, held by a coordinate constraint
    inertia = InertiaCuboid(density=1000, sideLengths=[0.4,0.2,0.1])
    node = mbs.AddNode(NodeRigidBodyRxyz(referenceCoordinates=[0,0,0, 0,0,0]))
    mbs.AddObject(ObjectRigidBody(nodeNumber=node, mass=inertia.Mass(),
                                  inertia=inertia.GetInertia6D()))
    mRotZ = mbs.AddMarker(MarkerNodeRotationCoordinate(nodeNumber=node, rotationCoordinate=2))
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0))
    oHold = mbs.AddObject(ObjectConnectorCoordinate(markerNumbers=[mGround, mRotZ]))
    mbs.AddLoad(LoadTorqueVector(markerNumber=mbs.AddMarker(MarkerNodeRigid(nodeNumber=node)), loadVector=[0,0,2]))

    mbs.Assemble()
    mbs.SolveDynamic()

    #the constraint holds the rotation about z against the torque: its force is the reaction torque
    exu.sys['testResult'] = mbs.GetObjectOutput(oHold, exu.OutputVariableType.Force) #2
    """,
    miniExamplePerformanceTest={'numberOfSteps': 467030},
    detailedDescription=r"""    #### Marker quantities

    | quantity | symbol | as computed |
    |---|---|---|
    | rotation | $\varphi_i$ | the Tait-Bryan angle $i$ = `rotationCoordinate` (0: about $x$, 1: $y$, 2: $z$), computed from the rotation matrix of the node |
    | its velocity | $\omega_i$ | component $i$ of the global angular velocity of the node |

    The angle is **recomputed from the rotation matrix**, whatever the rotation parameters of the node
    are, so it lies in $(-\pi,\,\pi]$ and jumps after a full turn; and $\omega_i$ is the time derivative
    of $\varphi_i$ only while the rotations about the other two axes are small. Use the marker for
    rotations that stay in that range - a spring about one axis of a nearly planar motion - and a
    `MarkerBodiesRelativeRotationCoordinate` or an Euler angle coordinate otherwise.

    #### Jacobians

    Row $i$ of the rotation Jacobian of the node, $\Jm = \partial \omega_i / \partial \dot\qv$.
    """,
    mainParentClass=MainParentClassMainMarker,
    visuParentClass=VisuParentClassVisualizationMarker,
    members=[
        ItemParameter(type=TString, destination=DestMain, fromParent=True,
            pythonName='name',
            defaultValue=NoDefaultValue,
            description=r"marker's unique name"),
        ItemParameter(type=TIndex(ItemNode), destination=DestComp+DestParam,
            pythonName='nodeNumber',
            defaultValue=DVInvalidIndex,
            description=r'node number to which marker is attached to'),
        ItemParameter(type=TIndex(minimum=0), destination=DestComp+DestParam, cFlags=CFMustBeGiven,
            pythonName='rotationCoordinate',
            defaultValue=DVInvalidIndex,
            description=r'rotation coordinate: 0=x, 1=y, 2=z'),
        ItemFunctionDef('GetNodeNumber',
            implementation='return parameters.nodeNumber;'),
        ItemFunctionDef('SetNodeNumber',
            implementation='parameters.nodeNumber = nodeNumber;'),
        ItemFunction(type=TIndex, destination=DestComp, cFlags=CFConst, isVirtual=False,
            pythonName='GetRotationCoordinateNumber',
            implementation='return parameters.rotationCoordinate;',
            description=r'access to coordinate index'),
        ItemTypes('Marker', ['Node', 'Coordinate'],
            description=r'return marker type (for node treatment in computation)'),
        ItemFunctionDef('GetDimension',
            implementation='return 1;'),
        ItemFunctionDef('GetPosition'),
        ItemFunctionDef('ComputeMarkerData'),
        ItemFunction(type=TIndex, destination=DestComp, cFlags=CFConst,
            pythonName='GetKinematicsCoordinate', args='const CSystemData& cSystemData, MarkerCoordinate<Real>& kinematics, MarkerTemp& temp',
            description=r'the rotation coordinate and its angular velocity, and the rotation Jacobian of the node into temp for AddGeneralizedForceCoordinate, without the marker data (#2745)'),
        ItemFunction(type=Tvoid, destination=DestComp, cFlags=CFConst,
            pythonName='AddGeneralizedForceCoordinate', args='const CSystemData& cSystemData, Real force, MarkerTemp& temp, LinkedDataVector& ode2Lhs',
            description=r'add the torque about the axis of the rotation coordinate, projected by its row of the rotation Jacobian (#2745)'),
        ItemFunction(type='const char*', destination=DestMain, cFlags=CFConst,
            pythonName='GetTypeName',
            implementation='return "NodeRotationCoordinate";',
            description=r"Get type name of marker (without keyword 'Marker'...!); could also be realized via a string -> type conversion?"),
        ItemFunctionDef('CheckPreAssembleConsistency'),
        ItemFunctionDef('UpdateGraphics',
            implementation=';'),
        ],
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   MarkerBodiesRelativeTranslationCoordinate   +++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
definitions.append(ItemDefinition(
    className='MarkerBodiesRelativeTranslationCoordinate',
    cParentClass=ParentClassCMarker,
    overallDescription=r'A coordinate-based Marker attached to two rigid bodies or beams which computes the relative translation between the bodies according to the given axis. This marker can be used together with coordinate-based constraints and connectors (e.g., CoordinateSpringDamper and CoordinateConstraint). NOTE: it is assumed that the two bodies can only move along the given axis (e.g., constrained by a prismatic joint) -- otherwise results may be unexpected. NOTE: this approach is not compatible with FFRF-based flexible bodies and currently requires and intermediate rigid body.',
    classType=ClassTypeMarker,
    miniExample=r"""    #the translation of body 1 relative to body 0 along an axis of body 0, held by a coordinate constraint
    inertia = InertiaCuboid(density=1000, sideLengths=[0.4,0.2,0.1])
    node = mbs.AddNode(NodeRigidBodyRxyz(referenceCoordinates=[0,0,0, 0,0,0]))
    body = mbs.AddObject(ObjectRigidBody(nodeNumber=node, mass=inertia.Mass(),
                                         inertia=inertia.GetInertia6D()))
    mRel = mbs.AddMarker(MarkerBodiesRelativeTranslationCoordinate(bodyNumbers=[oGround, body], axis0=[1,0,0]))
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0))
    mbs.AddObject(ObjectConnectorCoordinate(markerNumbers=[mGround, mRel], offset=0.3))

    mbs.Assemble()
    mbs.SolveDynamic()

    #the body is held 0.3 along x of the ground
    exu.sys['testResult'] = mbs.GetNodeOutput(node, exu.OutputVariableType.Position)[0] #0.3
    """,
    miniExamplePerformanceTest={'numberOfSteps': 434380},
    detailedDescription=r"""    The marker consists of two bodies, body $b_0$ and body $b_1$ with respective global marker positions $\LU{0}{\pv}_{m0}$ and $\LU{0}{\pv}_{m1}$,
    depending on local positions $\LU{m_0}{\pv}_0$ and $\LU{m_1}{\pv}_1$, 
    and marker orientations $\LU{0,m_0}{\Rot}_{m0}$ and $\LU{0,m_1}{\Rot}_{m1}$.
    The global axis is computed as 


    $$
                        \LU{0}{\av}_0 = \LU{0,m_0}{\Rot}_{m0} \LU{m_0}{\av}_0
                        $$

    The relative translation marker computes the relative translation from the equation


    $$
                        t =  \LU{0}{\av}_0\tp (\pv_{m1} - \pv_{m0}) - x_\mathrm{off}
                        $$

    The translational velocity, which may be used in coordinate spring-dampers or for velocity-level constraints, is computed as


    $$
                        \dot t = \LU{0}{\av}_0\tp (\dot \pv_{m1} - \dot \pv_{m0}) + \LU{0}{\dot \av}_0\tp (\pv_{m1} - \pv_{m0})
                        $$

    Jacobians are computed according to the relative translational velocity, ignoring the $\dot \av_0$ part.
    Using this approach, coordinate constraints can be added to mechanisms to purely add internal drives, not affecting global momenta.
    Furthermore, coupling to a relative rotation marker MarkerBodiesRelativeRotationCoordinate can be used to 
    create advanced mechanisms and gears.

    It is a coordinate marker: coordinate connectors, coordinate constraints and `LoadCoordinate` use it.
    Body 0 must provide position and orientation, body 1 a position, both at a local point - a rigid body,
    and for body 1 also a mass point; `Assemble()` refuses other bodies.
""",
    mainParentClass=MainParentClassMainMarker,
    visuParentClass=VisuParentClassVisualizationMarker,
    members=[
        ItemParameter(type=TString, destination=DestMain, fromParent=True,
            pythonName='name',
            defaultValue=NoDefaultValue,
            description=r"marker's unique name"),
        ItemParameter(type=TArrayIndex(ItemObject), destination=DestComp+DestParam,
            pythonName='bodyNumbers',
            defaultValue='ArrayIndex({ EXUstd::InvalidIndex, EXUstd::InvalidIndex })',
            description=r"""$[b_0,b_1]\tp$list of body numbers for which relative coordinate is computed"""),
        ItemParameter(type=TVectorND(3), destination=DestComp+DestParam,
            pythonName='localPosition0',
            defaultValue=DVZeroVector3D,
            description=r"""$\LU{m_0}{\pv}_0$local position on body 0; i.e. local (body-fixed) position where position is measured and force is applied to"""),
        ItemParameter(type=TVectorND(3), destination=DestComp+DestParam,
            pythonName='localPosition1',
            defaultValue=DVZeroVector3D,
            description=r"""$\LU{m_1}{\pv}_1$local position on body 1; i.e. local (body-fixed) position where position is measured and force is applied to"""),
        ItemParameter(type=TVectorND(3), destination=DestComp+DestParam,
            pythonName='axis0',
            defaultValue='Vector3D({1.,0.,0.})',
            description=r"""$\LU{m_0}{\av}_0$axis defined in body 0, along which the relative translation is measured"""),
        ItemParameter(type=TReal, destination=DestComp+DestParam,
            pythonName='offset',
            defaultValue=0.,
            description=r"""$x_\mathrm{off}$translation offset [SI:m] subtracted from the translation; can be used to change the zero position"""),
        ItemFunctionDef('GetObjectNumber',
            implementation='return parameters.bodyNumbers[localIndex];'),
        ItemFunctionDef('SetObjectNumber',
            args='Index objectNumber, Index localIndex = 0',
            implementation='parameters.bodyNumbers[localIndex] = objectNumber;'),
        ItemFunctionDef('GetNumberOfObjects',
            implementation='return 2;'),
        ItemTypes('Marker', ['Body', 'Object', 'Coordinate'],
            description=r'return marker type (for body treatment in computation)'),
        ItemFunctionDef('GetDimension',
            implementation='return 1;'),
        ItemFunctionDef('GetPosition'),
        ItemFunctionDef('GetVelocity'),
        ItemFunctionDef('GetRotationMatrix',
            description='return configuration dependent rotation matrix of node; returns always a 3D Matrix'),
        ItemFunctionDef('GetAngularVelocity'),
        ItemFunctionDef('GetAngularVelocityLocal',
            description='return configuration dependent local (=body-fixed) angular velocity of node; returns always a 3D Vector'),
        ItemFunctionDef('ComputeMarkerData'),
        ItemFunctionDef('ComputeMarkerDataJacobianDerivative'),
        ItemFunction(type='const char*', destination=DestMain, cFlags=CFConst,
            pythonName='GetTypeName',
            implementation='return "BodiesRelativeTranslationCoordinate";',
            description=r"Get type name of marker (without keyword 'Marker'...!); could also be realized via a string -> type conversion?"),
        ItemFunctionDef('CheckPreAssembleConsistency'),
        ItemParameter(type=TBool, destination=DestVisu, fromParent=True,
            pythonName='show',
            defaultValue=True,
            description=r'set true, if item is shown in visualization and false if it is not shown'),
        ItemFunctionDef('UpdateGraphics'),
        ],
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   MarkerBodiesRelativeRotationCoordinate   ++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
definitions.append(ItemDefinition(
    className='MarkerBodiesRelativeRotationCoordinate',
    cParentClass=ParentClassCMarker,
    overallDescription=r'A coordinate-based Marker attached to two rigid bodies or beams which computes the relative rotation between the bodies according to the given axis; this marker can be used together with coordinate-based constraints and connectors (e.g., CoordinateSpringDamper and CoordinateConstraint). NOTE: it is assumed that the two bodies can only rotate about the given axis (e.g., constrained by a revolute joint) -- otherwise results may be unexpected. NOTE: this approach is not compatible with FFRF-based flexible bodies and currently requires and intermediate rigid body.',
    classType=ClassTypeMarker,
    miniExample=r"""    #the rotation of body 1 relative to body 0 about an axis of body 0, held by a coordinate constraint;
    #the data node continues the angle beyond +-pi
    inertia = InertiaCuboid(density=1000, sideLengths=[0.4,0.2,0.1])
    node = mbs.AddNode(NodeRigidBodyRxyz(referenceCoordinates=[0,0,0, 0,0,0]))
    body = mbs.AddObject(ObjectRigidBody(nodeNumber=node, mass=inertia.Mass(),
                                         inertia=inertia.GetInertia6D()))
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=1, initialCoordinates=[0]))
    mRel = mbs.AddMarker(MarkerBodiesRelativeRotationCoordinate(bodyNumbers=[oGround, body], axis0=[0,0,1],
                                                               nodeNumber=nData))
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0))
    oHold = mbs.AddObject(ObjectConnectorCoordinate(markerNumbers=[mGround, mRel]))
    mbs.AddLoad(LoadTorqueVector(markerNumber=mbs.AddMarker(MarkerNodeRigid(nodeNumber=node)), loadVector=[0,0,2]))

    mbs.Assemble()
    mbs.SolveDynamic()

    #the constraint holds the relative rotation about z against the torque: its force is the reaction torque
    exu.sys['testResult'] = mbs.GetObjectOutput(oHold, exu.OutputVariableType.Force) #2
    """,
    miniExamplePerformanceTest={'numberOfSteps': 349140},
    detailedDescription=r"""    With a data node, the marker gives the joint coordinate over any number of turns, for the control and the
    drive of a joint; the routes to measure and to control the rotation of a joint: {ref}`sec-joint-rotations`.

    The marker consists of two bodies, body $b_0$ and body $b_1$ with respective global marker positions $\LU{0}{\pv}_{m0}$ and $\LU{0}{\pv}_{m1}$,
    depending on local positions $\LU{m_0}{\pv}_0$ and $\LU{m_1}{\pv}_1$, 
    and marker orientations $\LU{0,m_0}{\Rot}_{m0} = \LU{0,b_0}{\Rot}_{b0} \LU{b_0,m_0}{\Rot}$ and
    $\LU{0,m_1}{\Rot}_{m1} = \LU{0,b_1}{\Rot}_{b1} \LU{b_1,m_1}{\Rot}$, the orientations of the bodies turned by
    `localRotation0` and `localRotation1`.
    From the given axis `axis0`, we compute an orthonormal basis (orthonormal to axis0) relative to marker $m_0$,


    $$
                        \LU{m_0,b}{\Rot}_b = \left[\LU{m_0}{\xv}_b, \LU{m_0}{\yv}_b, \LU{m_0}{\av}_0\right]
                        $$

    The relative rotation marker computes the relative rotation according to


    $$
                        \LU{m_0,m_1}{\Rot}_{rel} = \LU{m_0,0}{\Rot}_{m0} \LU{0,m_1}{\Rot}_{m1}
                        $$

    This relative rotation, which represents a rotation about axis $\LU{m_0}{\av}_0$ is then transformed into the orthonormal basis,


    $$
                        \LU{b}{\Rot}_{rel} = \LU{b,m_0}{\Rot}_b \LU{m_0,m_1}{\Rot}_{rel} \LU{m_0,b}{\Rot}_b
                        $$

    and contains the desired rotation about the z-axis, which can be extracted as


    $$
                        \varphi = \mathrm{atan2}(\LU{b}{\Rot}_{rel}[1,0],\LU{b}{\Rot}_{rel}[0,0]) - x_\mathrm{off}
                        $$

    The global axis is computed as 


    $$
                        \LU{0}{\av}_0 = \LU{0,m_0}{\Rot}_{m0} \LU{m_0}{\av}_0
                        $$
    
    Using the angular velocities at the two bodies, $\LU{m_0}{\tomega_0}$ and  $\LU{m_1}{\tomega_1}$, the relative angular velocity, which may be used in coordinate spring-dampers or for velocity-level constraints, 
    is simply computed as


    $$
                        \dot \varphi = \LU{0}{\av}_0\tp \left( \LU{0,m_1}{\Rot}_{m1} \LU{m_1}{\tomega_1} - 
                                                \LU{0,m_0}{\Rot}_{m0} \LU{m_0}{\tomega_0} \right)
                        $$

    Jacobians are computed according to the relative rotation velocity.
    Using this approach, coordinate constraints can be added to mechanisms to purely add internal drives, not affecting global momenta.
    Furthermore, coupling to a relative translation can be used to create advanced mechanisms and gears.

    It is a coordinate marker: coordinate connectors, coordinate constraints and `LoadCoordinate` use it.
    Both bodies must provide position and orientation at a local point, as a rigid body does; `Assemble()`
    refuses other bodies.
""",
    mainParentClass=MainParentClassMainMarker,
    visuParentClass=VisuParentClassVisualizationMarker,
    members=[
        ItemParameter(type=TString, destination=DestMain, fromParent=True,
            pythonName='name',
            defaultValue=NoDefaultValue,
            description=r"marker's unique name"),
        ItemParameter(type=TArrayIndex(ItemObject), destination=DestComp+DestParam,
            pythonName='bodyNumbers',
            defaultValue='ArrayIndex({ EXUstd::InvalidIndex, EXUstd::InvalidIndex })',
            description=r"""$[b_0,b_1]\tp$list of body numbers for which relative coordinate is computed"""),
        ItemParameter(type=TIndex(ItemNode), destination=DestComp+DestParam,
            pythonName='nodeNumber',
            defaultValue=DVInvalidIndex,
            description=r"""node number of NodeGenericData with 1 coordinate which contains previous angle for continuation of angles (initialize accordingly if needed); if node is not supplied, angles will have jump outside $\pm \pi$"""),
        ItemParameter(type=TVectorND(3), destination=DestComp+DestParam,
            pythonName='localPosition0',
            defaultValue=DVZeroVector3D,
            description=r"""$\LU{m_0}{\pv}_0$local position on body 0; i.e. local (body-fixed) position where position is measured and force is applied to"""),
        ItemParameter(type=TVectorND(3), destination=DestComp+DestParam,
            pythonName='localPosition1',
            defaultValue=DVZeroVector3D,
            description=r"""$\LU{m_1}{\pv}_1$local position on body 1; i.e. local (body-fixed) position where position is measured and force is applied to"""),
        ItemParameter(type=TVectorND(3), destination=DestComp+DestParam,
            pythonName='axis0',
            defaultValue='Vector3D({1.,0.,0.})',
            description=r"""$\LU{m_0}{\av}_0$axis defined in the frame of marker 0 (body 0 turned by localRotation0), along which the relative rotation is measured"""),
        ItemParameter(type=TMatrixND(3, 3), destination=DestComp+DestParam,
            pythonName='localRotation0',
            defaultValue='EXUmath::unitMatrix3D',
            description=r"""$\LU{b_0,m_0}{\Rot}$rotation of the frame of marker 0 relative to body 0; the relative rotation is measured between the two marker frames, e.g. the frames of a robot joint whose links have other frames"""),
        ItemParameter(type=TMatrixND(3, 3), destination=DestComp+DestParam,
            pythonName='localRotation1',
            defaultValue='EXUmath::unitMatrix3D',
            description=r"""$\LU{b_1,m_1}{\Rot}$rotation of the frame of marker 1 relative to body 1"""),
        ItemParameter(type=TReal, destination=DestComp+DestParam,
            pythonName='offset',
            defaultValue=0.,
            description=r"""$x_\mathrm{off}$rotation offset [SI:1] subtracted from the measured rotation; can be used to change the zero rotation"""),
        ItemFunctionDef('GetObjectNumber',
            implementation='return parameters.bodyNumbers[localIndex];'),
        ItemFunctionDef('SetObjectNumber',
            args='Index objectNumber, Index localIndex = 0',
            implementation='parameters.bodyNumbers[localIndex] = objectNumber;'),
        ItemFunctionDef('GetNumberOfObjects',
            implementation='return 2;'),
        ItemFunctionDef('GetNodeNumber',
            implementation='return parameters.nodeNumber;'),
        ItemFunctionDef('SetNodeNumber',
            implementation='parameters.nodeNumber = nodeNumber;'),
        ItemTypes('Marker', ['Body', 'Object', 'Node', 'Coordinate', 'HasPostNewton'],
            description=r'return marker type (for body treatment in computation)'),
        ItemFunctionDef('GetDimension',
            implementation='return 1;'),
        ItemFunctionDef('GetPosition'),
        ItemFunctionDef('GetVelocity'),
        ItemFunctionDef('GetRotationMatrix',
            description='return configuration dependent rotation matrix of node; returns always a 3D Matrix'),
        ItemFunctionDef('GetAngularVelocity'),
        ItemFunctionDef('GetAngularVelocityLocal',
            description='return configuration dependent local (=body-fixed) angular velocity of node; returns always a 3D Vector'),
        ItemFunctionDef('ComputeMarkerData'),
        ItemFunctionDef('ComputeMarkerDataJacobianDerivative'),
        ItemFunctionDef('PostNewtonStep'),
        ItemFunction(type='const char*', destination=DestMain, cFlags=CFConst,
            pythonName='GetTypeName',
            implementation='return "BodiesRelativeRotationCoordinate";',
            description=r"Get type name of marker (without keyword 'Marker'...!); could also be realized via a string -> type conversion?"),
        ItemFunctionDef('CheckPreAssembleConsistency'),
        ItemParameter(type=TBool, destination=DestVisu, fromParent=True,
            pythonName='show',
            defaultValue=True,
            description=r'set true, if item is shown in visualization and false if it is not shown'),
        ItemFunctionDef('UpdateGraphics'),
        ],
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   MarkerRelativeTranslationCoordinate   +++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
definitions.append(ItemDefinition(
    className='MarkerRelativeTranslationCoordinate',
    cParentClass=ParentClassCMarker,
    overallDescription=r'A coordinate marker of two rigid markers which gives the translation of marker 1 relative to marker 0 along an axis of the frame of marker 0, for coordinate connectors and constraints, e.g. as the joint coordinate of a prismatic joint between markers of a rigid body, a node or a superelement. It assumes that the markers move relative to each other only along this axis, e.g. held by a prismatic joint.',
    classType=ClassTypeMarker,
    miniExample=r"""    #the translation of a body relative to the ground along x, held by a coordinate constraint
    inertia = InertiaCuboid(density=1000, sideLengths=[0.4,0.2,0.1])
    node = mbs.AddNode(NodeRigidBodyRxyz(referenceCoordinates=[0,0,0, 0,0,0]))
    body = mbs.AddObject(ObjectRigidBody(nodeNumber=node, mass=inertia.Mass(),
                                         inertia=inertia.GetInertia6D()))
    m0 = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround))
    m1 = mbs.AddMarker(MarkerNodeRigid(nodeNumber=node))
    mRel = mbs.AddMarker(MarkerRelativeTranslationCoordinate(markerNumbers=[m0, m1], axis0=[1,0,0]))
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0))
    mbs.AddObject(ObjectConnectorCoordinate(markerNumbers=[mGround, mRel], offset=0.3))

    mbs.Assemble()
    mbs.SolveDynamic()

    #the body is held 0.3 along x of the ground
    exu.sys['testResult'] = mbs.GetNodeOutput(node, exu.OutputVariableType.Position)[0] #0.3
    """,
    miniExamplePerformanceTest={'numberOfSteps': 400000},
    detailedDescription=r"""    The marker takes the positions $\LU{0}{\pv}_{m0}$, $\LU{0}{\pv}_{m1}$ and the rotation matrix
    $\LU{0,m_0}{\Rot}_{m0}$ of its two markers. The global axis is


    $$
                        \LU{0}{\av}_0 = \LU{0,m_0}{\Rot}_{m0} \LU{m_0}{\av}_0
                        $$

    and the relative translation is


    $$
                        t =  \LU{0}{\av}_0\tp (\pv_{m1} - \pv_{m0}) - x_\mathrm{off}
                        $$

    Its velocity, for coordinate spring-dampers or constraints at the velocity level, is


    $$
                        \dot t = \LU{0}{\av}_0\tp (\dot \pv_{m1} - \dot \pv_{m0}) + \LU{0}{\dot \av}_0\tp (\pv_{m1} - \pv_{m0})
                        $$

    The Jacobian is that of the relative velocity along the axis, without the $\dot \av_0$ part, in the columns of the
    coordinates of marker 0 followed by those of marker 1; a connector on the marker acts on exactly these
    coordinates. The same quantity between two bodies: MarkerBodiesRelativeTranslationCoordinate.

    It is a coordinate marker: coordinate connectors, coordinate constraints and `LoadCoordinate` use it.
    Both markers must give position and orientation with their Jacobians (MarkerBodyRigid, MarkerNodeRigid,
    MarkerSuperElementRigid, MarkerKinematicTreeRigid) and be added before it; `Assemble()` refuses others.
""",
    mainParentClass=MainParentClassMainMarker,
    visuParentClass=VisuParentClassVisualizationMarker,
    members=[
        ItemParameter(type=TString, destination=DestMain, fromParent=True,
            pythonName='name',
            defaultValue=NoDefaultValue,
            description=r"marker's unique name"),
        ItemParameter(type=TArrayIndex(ItemMarker), destination=DestComp+DestParam,
            pythonName='markerNumbers',
            defaultValue='ArrayIndex({ EXUstd::InvalidIndex, EXUstd::InvalidIndex })',
            description=r"""$[m_0,m_1]\tp$the two rigid markers between which the relative translation is measured"""),
        ItemParameter(type=TVectorND(3), destination=DestComp+DestParam,
            pythonName='axis0',
            defaultValue='Vector3D({1.,0.,0.})',
            description=r"""$\LU{m_0}{\av}_0$unit axis in the frame of marker 0, along which the relative translation is measured"""),
        ItemParameter(type=TReal, destination=DestComp+DestParam,
            pythonName='offset',
            defaultValue=0.,
            description=r"""$x_\mathrm{off}$translation offset [SI:m] subtracted from the translation; can be used to change the zero position"""),
        ItemParameter(type=TArrayIndex, destination=DestComp, cFlags=CFMutable+CFNoInterface,
            pythonName='globalODE2Coordinates',
            defaultValue='ArrayIndex()',
            description=r'the global ODE2 coordinates of marker 0 followed by those of marker 1, computed at Assemble'),
        ItemParameter(type=TIndex, destination=DestComp, cFlags=CFMutable+CFNoInterface,
            pythonName='numberOfCoordinates0',
            defaultValue='0',
            description=r'the number of the coordinates of marker 0 in globalODE2Coordinates'),
        ItemFunctionDef('GetNumberOfMarkers',
            implementation='return 2;'),
        ItemFunctionDef('GetMarkerNumber', args='Index localIndex',
            implementation='return parameters.markerNumbers[localIndex];'),
        ItemFunctionDef('AssembleCoordinates'),
        ItemFunctionDef('GetODE2CoordinateSubset',
            implementation='return &globalODE2Coordinates;'),
        ItemTypes('Marker', ['Coordinate'],
            description=r'return marker type (for body treatment in computation)'),
        ItemFunctionDef('GetDimension',
            implementation='return 1;'),
        ItemFunctionDef('GetPosition'),
        ItemFunctionDef('GetVelocity'),
        ItemFunctionDef('GetRotationMatrix',
            description='the rotation matrix of marker 0'),
        ItemFunctionDef('GetAngularVelocity'),
        ItemFunctionDef('GetAngularVelocityLocal',
            description='the local angular velocity of marker 0'),
        ItemFunctionDef('ComputeMarkerData'),
        ItemFunctionDef('ComputeMarkerDataJacobianDerivative'),
        ItemFunction(type='const char*', destination=DestMain, cFlags=CFConst,
            pythonName='GetTypeName',
            implementation='return "RelativeTranslationCoordinate";',
            description=r"Get type name of marker (without keyword 'Marker'...!); could also be realized via a string -> type conversion?"),
        ItemFunctionDef('CheckPreAssembleConsistency'),
        ItemParameter(type=TBool, destination=DestVisu, fromParent=True,
            pythonName='show',
            defaultValue=True,
            description=r'set true, if item is shown in visualization and false if it is not shown'),
        ItemFunctionDef('UpdateGraphics'),
        ],
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   MarkerRelativeRotationCoordinate   ++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
definitions.append(ItemDefinition(
    className='MarkerRelativeRotationCoordinate',
    cParentClass=ParentClassCMarker,
    overallDescription=r'A coordinate marker of two rigid markers which gives the rotation of the frame of marker 1 relative to the frame of marker 0 about an axis, for coordinate connectors and constraints, e.g. as the joint coordinate of a revolute joint between markers of a rigid body, a node or a superelement. It assumes that the frames rotate relative to each other only about this axis, e.g. held by a revolute joint.',
    classType=ClassTypeMarker,
    miniExample=r"""    #the rotation of a body relative to the ground about z, held by a coordinate constraint;
    #the data node continues the angle beyond +-pi
    inertia = InertiaCuboid(density=1000, sideLengths=[0.4,0.2,0.1])
    node = mbs.AddNode(NodeRigidBodyRxyz(referenceCoordinates=[0,0,0, 0,0,0]))
    body = mbs.AddObject(ObjectRigidBody(nodeNumber=node, mass=inertia.Mass(),
                                         inertia=inertia.GetInertia6D()))
    m0 = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround))
    m1 = mbs.AddMarker(MarkerNodeRigid(nodeNumber=node))
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=1, initialCoordinates=[0]))
    mRel = mbs.AddMarker(MarkerRelativeRotationCoordinate(markerNumbers=[m0, m1], axis0=[0,0,1],
                                                         nodeNumber=nData))
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0))
    oHold = mbs.AddObject(ObjectConnectorCoordinate(markerNumbers=[mGround, mRel]))
    mbs.AddLoad(LoadTorqueVector(markerNumber=m1, loadVector=[0,0,2]))

    mbs.Assemble()
    mbs.SolveDynamic()

    #the constraint holds the relative rotation about z against the torque: its force is the reaction torque
    exu.sys['testResult'] = mbs.GetObjectOutput(oHold, exu.OutputVariableType.Force) #2
    """,
    miniExamplePerformanceTest={'numberOfSteps': 350000},
    detailedDescription=r"""    With a data node, the marker gives the joint coordinate over any number of turns, for the control and the
    drive of a joint; the routes to measure and to control the rotation of a joint: {ref}`sec-joint-rotations`.

    The marker takes the rotation matrices $\LU{0,m_0}{\Rot}_{m0}$ and $\LU{0,m_1}{\Rot}_{m1}$ of its two markers,
    turned by `localRotation0` and `localRotation1` into the frames $f_0$ and $f_1$ between which the rotation is
    measured, $\LU{0,f_0}{\Rot}_{f0} = \LU{0,m_0}{\Rot}_{m0} \LU{m_0,f_0}{\Rot}$ and
    $\LU{0,f_1}{\Rot}_{f1} = \LU{0,m_1}{\Rot}_{m1} \LU{m_1,f_1}{\Rot}$. With an orthonormal basis whose first axis is
    `axis0`,


    $$
                        \LU{f_0,b}{\Rot}_b = \left[\LU{f_0}{\av}_0, \LU{f_0}{\yv}_b, \LU{f_0}{\zv}_b\right]
                        $$

    the relative rotation, transformed into this basis, is


    $$
                        \LU{b}{\Rot}_{rel} = \LU{b,f_0}{\Rot}_b \, \LU{f_0,0}{\Rot}_{f0} \LU{0,f_1}{\Rot}_{f1} \, \LU{f_0,b}{\Rot}_b
                        $$

    and its angle about the axis is


    $$
                        \varphi = \mathrm{atan2}(\LU{b}{\Rot}_{rel}[2,1],\LU{b}{\Rot}_{rel}[1,1]) - x_\mathrm{off}
                        $$

    With the global axis $\LU{0}{\av}_0 = \LU{0,f_0}{\Rot}_{f0} \LU{f_0}{\av}_0$ and the global angular velocities
    $\LU{0}{\tomega}_{m0}$, $\LU{0}{\tomega}_{m1}$ of the markers, the angular velocity about the axis, for coordinate
    spring-dampers or constraints at the velocity level, is


    $$
                        \dot \varphi = \LU{0}{\av}_0\tp \left( \LU{0}{\tomega}_{m1} - \LU{0}{\tomega}_{m0} \right)
                        $$

    The Jacobian is that of $\dot \varphi$, in the columns of the coordinates of marker 0 followed by those of marker
    1; a connector on the marker acts on exactly these coordinates. The same quantity between two bodies:
    MarkerBodiesRelativeRotationCoordinate.

    It is a coordinate marker: coordinate connectors, coordinate constraints and `LoadCoordinate` use it.
    Both markers must give position and orientation with their Jacobians (MarkerBodyRigid, MarkerNodeRigid,
    MarkerSuperElementRigid, MarkerKinematicTreeRigid) and be added before it; `Assemble()` refuses others.
""",
    mainParentClass=MainParentClassMainMarker,
    visuParentClass=VisuParentClassVisualizationMarker,
    members=[
        ItemParameter(type=TString, destination=DestMain, fromParent=True,
            pythonName='name',
            defaultValue=NoDefaultValue,
            description=r"marker's unique name"),
        ItemParameter(type=TArrayIndex(ItemMarker), destination=DestComp+DestParam,
            pythonName='markerNumbers',
            defaultValue='ArrayIndex({ EXUstd::InvalidIndex, EXUstd::InvalidIndex })',
            description=r"""$[m_0,m_1]\tp$the two rigid markers between which the relative rotation is measured"""),
        ItemParameter(type=TIndex(ItemNode), destination=DestComp+DestParam,
            pythonName='nodeNumber',
            defaultValue=DVInvalidIndex,
            description=r"""node number of NodeGenericData with 1 coordinate which contains the previous angle for the continuation of the angle (initialize it if needed); without a node, the angle jumps outside $\pm \pi$"""),
        ItemParameter(type=TVectorND(3), destination=DestComp+DestParam,
            pythonName='axis0',
            defaultValue='Vector3D({1.,0.,0.})',
            description=r"""$\LU{f_0}{\av}_0$unit axis in frame $f_0$ (marker 0 turned by localRotation0), about which the relative rotation is measured"""),
        ItemParameter(type=TMatrixND(3, 3), destination=DestComp+DestParam,
            pythonName='localRotation0',
            defaultValue='EXUmath::unitMatrix3D',
            description=r"""$\LU{m_0,f_0}{\Rot}$rotation of frame $f_0$ relative to marker 0; e.g. the joint frame where the frame of the marker is another"""),
        ItemParameter(type=TMatrixND(3, 3), destination=DestComp+DestParam,
            pythonName='localRotation1',
            defaultValue='EXUmath::unitMatrix3D',
            description=r"""$\LU{m_1,f_1}{\Rot}$rotation of frame $f_1$ relative to marker 1"""),
        ItemParameter(type=TReal, destination=DestComp+DestParam,
            pythonName='offset',
            defaultValue=0.,
            description=r"""$x_\mathrm{off}$rotation offset [SI:1] subtracted from the measured rotation; can be used to change the zero rotation"""),
        ItemParameter(type=TArrayIndex, destination=DestComp, cFlags=CFMutable+CFNoInterface,
            pythonName='globalODE2Coordinates',
            defaultValue='ArrayIndex()',
            description=r'the global ODE2 coordinates of marker 0 followed by those of marker 1, computed at Assemble'),
        ItemParameter(type=TIndex, destination=DestComp, cFlags=CFMutable+CFNoInterface,
            pythonName='numberOfCoordinates0',
            defaultValue='0',
            description=r'the number of the coordinates of marker 0 in globalODE2Coordinates'),
        ItemFunctionDef('GetNumberOfMarkers',
            implementation='return 2;'),
        ItemFunctionDef('GetMarkerNumber', args='Index localIndex',
            implementation='return parameters.markerNumbers[localIndex];'),
        ItemFunctionDef('GetNodeNumber',
            implementation='return parameters.nodeNumber;'),
        ItemFunctionDef('SetNodeNumber',
            implementation='parameters.nodeNumber = nodeNumber;'),
        ItemFunctionDef('AssembleCoordinates'),
        ItemFunctionDef('GetODE2CoordinateSubset',
            implementation='return &globalODE2Coordinates;'),
        ItemTypes('Marker', ['Node', 'Coordinate', 'HasPostNewton'],
            description=r'return marker type (for body treatment in computation)'),
        ItemFunctionDef('GetDimension',
            implementation='return 1;'),
        ItemFunctionDef('GetPosition'),
        ItemFunctionDef('GetVelocity'),
        ItemFunctionDef('GetRotationMatrix',
            description='the rotation matrix of frame f0'),
        ItemFunctionDef('GetAngularVelocity'),
        ItemFunctionDef('GetAngularVelocityLocal',
            description='the local angular velocity of marker 0'),
        ItemFunctionDef('ComputeMarkerData'),
        ItemFunctionDef('ComputeMarkerDataJacobianDerivative'),
        ItemFunctionDef('PostNewtonStep'),
        ItemFunction(type='const char*', destination=DestMain, cFlags=CFConst,
            pythonName='GetTypeName',
            implementation='return "RelativeRotationCoordinate";',
            description=r"Get type name of marker (without keyword 'Marker'...!); could also be realized via a string -> type conversion?"),
        ItemFunctionDef('CheckPreAssembleConsistency'),
        ItemParameter(type=TBool, destination=DestVisu, fromParent=True,
            pythonName='show',
            defaultValue=True,
            description=r'set true, if item is shown in visualization and false if it is not shown'),
        ItemFunctionDef('UpdateGraphics'),
        ],
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   MarkerSuperElementPosition   ++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
definitions.append(ItemDefinition(
    className='MarkerSuperElementPosition',
    drawing=r'At the weighted position of its mesh nodes, deformed with `bodies.deformationScaleFactor`.',
    drawingSettings=['bodies.deformationScaleFactor'],
    cParentClass=ParentClassCMarker,
    addIncludesC='class CObjectSuperElement;\n#include "System/SuperElementMarkerInterface.h" //the interface of the superelement markers (#3450)\n',
    overallDescription=r'A position marker attached to a SuperElement, such as ObjectFFRF, ObjectGenericODE2 and ObjectFFRFreducedOrder. The marker acts on the mesh (interface) nodes, not on the underlying nodes of the object. On a superelement whose mesh nodes are nodes of the object (ObjectSolidFEM, ObjectGenericODE2, ObjectFFRF), the marker depends on the coordinates of its mesh nodes and of the reference frame only: a connector or load on it is differentiated by these coordinates, and its Jacobians (mbs.ComputeItem) have these columns, those of the reference frame first, then those of the mesh nodes in the order of meshNodeNumbers. On ObjectFFRFreducedOrder, the weighted sum over the mesh nodes is computed once at Assemble as a weighted sum of the modes (`precomputeMarkerModes`), so that the cost per evaluation does not grow with the number of mesh nodes.',
    classType=ClassTypeMarker,
    detailedDescription=r"""    **Definition of marker quantities**:

    | intermediate variables | symbol | description |
    |---|---|---|
    | number of mesh nodes | $n_m$ | size of `meshNodeNumbers` and `weightingFactors` which are marked; this must not be the number of mesh nodes in the marked object |
    | mesh node number | $i = k_i$ | abbreviation |
    | mesh node points | $\LU{0}{\pv}_{i}$ | position of mesh node $k_i$ in object $n_b$ |
    | mesh node velocities | $\LU{0}{\vv}_{i}$ | velocity of mesh node $i$ in object $n_b$ |
    | marker position | $\LU{0}{\pv}_{m} = \sum_i w_i \cdot \LU{0}{\pv_i}$ | current global position which is provided by marker |
    | marker velocity | $\LU{0}{\vv}_{m} = \sum_i w_i \cdot \LU{0}{\vv_i}$ | current global velocity which is provided by marker |

    

    #### Marker quantities

    The marker provides a 'position' jacobian, which is the derivative of the marker velocity w.r.t. the 
    object velocity coordinates $\dot \qv_{n_b}$,


    $$
                        \Jm_{m,pos} = \frac{\partial \LU{0}{\vv}_{m}}{\partial \dot \qv_{n_b}}
                              = \sum_i w_i \cdot \Jm_{i,pos}
                        $$

    in which $\Jm_{i,pos}$ denotes the position jacobian of mesh node $i$,


    $$
                        \Jm_{i,pos} = \frac{\partial \LU{0}{\vv}_{i}}{\partial \dot \qv_{n_b}}
                        $$

    The jacobian $\Jm_{i,pos}$ usually contains mostly zeros for `ObjectGenericODE2`, because the jacobian only affects one single node.
    In `ObjectFFRFreducedOrder`, the jacobian may affect all reduced coordinates.

    Note that $\Jm_{m,pos}$ is computed by the superelement. For `ObjectFFRFreducedOrder` with `precomputeMarkerModes`, the
    weighted sum of the rows of the mode basis of the marker nodes is computed once at Assemble.
""",
    mainParentClass=MainParentClassMainMarker,
    miniExample=r"""    #set up a mechanical system with two nodes; it has the structure: |~~M0~~M1
    #==>further examples see objectGenericODE2Test.py, objectFFRFTest2.py, etc.
    nMass0 = mbs.AddNode(NodePoint(referenceCoordinates=[0,0,0]))
    nMass1 = mbs.AddNode(NodePoint(referenceCoordinates=[1,0,0]))
    mGround = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oGround, localPosition = [1,0,0]))

    mass = 0.5 * np.eye(3)      #mass of nodes
    stif = 5000 * np.eye(3)     #stiffness of nodes
    damp = 50 * np.eye(3)      #damping of nodes
    Z = 0. * np.eye(3)          #matrix with zeros
    #build mass, stiffness and damping matrices (:
    M = np.block([[mass,         0.*np.eye(3)],
                  [0.*np.eye(3), mass        ] ])
    K = np.block([[2*stif, -stif],
                  [ -stif,  stif] ])
    D = np.block([[2*damp, -damp],
                  [ -damp,  damp] ])
    
    oGenericODE2 = mbs.AddObject(ObjectGenericODE2(nodeNumbers=[nMass0,nMass1], 
                                                   massMatrix=M, 
                                                   stiffnessMatrix=K,
                                                   dampingMatrix=D))
    
    #EXAMPLE for single node marker on super element body, mesh node 1; compare results to ObjectGenericODE2 example!!! 
    mSuperElement = mbs.AddMarker(MarkerSuperElementPosition(bodyNumber=oGenericODE2, meshNodeNumbers=[1], weightingFactors=[1]))
    mbs.AddLoad(Force(markerNumber = mSuperElement, loadVector = [10, 0, 0])) 

    #assemble and solve system for default parameters
    mbs.Assemble()
    
    mbs.SolveDynamic(solverType = exu.DynamicSolverType.TrapezoidalIndex2)

    #check result at default integration time
    exu.sys['testResult'] = mbs.GetNodeOutput(nMass1, exu.OutputVariableType.Position)[0]
""",
    miniExamplePerformanceTest={'numberOfSteps': 581100},
    visuParentClass=VisuParentClassVisualizationMarker,
    members=[
        ItemParameter(type=TString, destination=DestMain, fromParent=True,
            pythonName='name',
            defaultValue=NoDefaultValue,
            description=r"marker's unique name"),
        ItemParameter(type=TIndex(ItemObject), destination=DestComp+DestParam,
            pythonName='bodyNumber',
            defaultValue=DVInvalidIndex,
            description=r'$n_b$body number to which marker is attached to'),
        ItemParameter(type=TArrayIndex, destination=DestComp+DestParam,
            pythonName='meshNodeNumbers',
            defaultValue='ArrayIndex()',
            description=r"""$[k_0,\,\ldots,\,k_{n_m-1}]\tp$a list of $n_m$ mesh node numbers of superelement (=interface nodes) which are used to compute the body-fixed marker position; the related nodes must provide 3D position information, such as NodePoint, NodePoint2D, NodeRigidBody[..]; in order to retrieve the global node number, the generic body needs to convert local into global node numbers"""),
        ItemParameter(type=TVector, destination=DestComp+DestParam,
            pythonName='weightingFactors',
            defaultValue='Vector()',
            description=r"""$[w_{0},\,\ldots,\,w_{n_m-1}]\tp$a list of $n_m$ weighting factors per node to compute the final local position; the sum of these weights shall be 1, such that a summation of all nodal positions times weights gives the average position of the marker"""),
        ItemParameter(type=TSuperElementMarkerInterface, destination=DestComp, cFlags=CFMutable+CFNoInterface,
            pythonName='markerInterface',
            defaultValue='SuperElementMarkerInterface()',
            description=r'what the marker needs of the mesh nodes that depends only on the reference configuration, computed at Assemble (#3450)'),
        ItemFunctionDef('ParametersHaveChanged',
            implementation='markerInterface.isInitialized = false;'),
        ItemFunctionDef('PostAssemble'),
        ItemFunctionDef('AssembleCoordinates'),
        ItemFunctionDef('GetODE2CoordinateSubset',
            implementation='return markerInterface.HasCoordinateSubset() ? &markerInterface.globalODE2Coordinates : nullptr;'),
        ItemFunction(type='const SuperElementMarkerInterface&', destination=DestComp, cFlags=CFConst, isVirtual=False,
            pythonName='ValidMarkerInterface', args='const CObjectSuperElement& cObject, SuperElementMarkerInterface& temp',
            description=r'the interface computed at Assemble, or computed into temp if a parameter changed since (#3450)'),
        ItemFunctionDef('GetObjectNumber',
            implementation='return parameters.bodyNumber;'),
        ItemFunctionDef('SetObjectNumber',
            args='Index objectNumber, Index localIndex = 0',
            implementation='parameters.bodyNumber = objectNumber;'),
        ItemFunctionDef('GetNumberOfObjects',
            implementation='return 1;'),
        ItemTypes('Marker', ['Body', 'Object', 'Position', 'SuperElement'],
            description=r'return marker type (for node treatment in computation)'),
        ItemFunctionDef('GetDimension',
            implementation='return 3;'),
        ItemFunctionDef('GetPosition'),
        ItemFunctionDef('GetVelocity'),
        ItemFunctionDef('ComputeMarkerData'),
        ItemFunctionDef('GetRadialKinematics'),
        ItemFunction(type=Tvoid, destination=DestComp, cFlags=CFConst,
            pythonName='GetKinematicsJacobianPosition', args='const CSystemData& cSystemData, MarkerPosition<Real>& kinematics, MarkerTemp& temp',
            description=r'position and velocity, and the position Jacobian into temp, without the marker data (#2745)'),
        ItemFunction(type=TIndex, destination=DestComp, cFlags=CFConst,
            pythonName='GetODE2Size', args='const CSystemData& cSystemData, MarkerTemp& temp',
            description=r'number of ODE2 coordinates of the superelement, without forming the Jacobian (#2745)'),
        ItemFunction(type=Tvoid, destination=DestComp, cFlags=CFConst,
            pythonName='AddGeneralizedForce', args='const CSystemData& cSystemData, const Vector3D& force, MarkerTemp& temp, LinkedDataVector& ode2Lhs',
            description=r'add J_pos^T force to ode2Lhs; the Jacobian formed here, so that the kinematics alone do not form it (#2745)'),
        ItemFunction(type='const char*', destination=DestMain, cFlags=CFConst,
            pythonName='GetTypeName',
            implementation='return "SuperElementPosition";',
            description=r"Get type name of marker (without keyword 'Marker'...!); could also be realized via a string -> type conversion?"),
        ItemFunctionDef('CheckPreAssembleConsistency'),
        ItemParameter(type=TBool, destination=DestVisu, fromParent=True,
            pythonName='show',
            defaultValue=True,
            description=r'set true, if item is shown in visualization and false if it is not shown'),
        ItemParameter(type=TBool, destination=DestVisu,
            pythonName='showMarkerNodes',
            defaultValue=True,
            description=r'set true, if all nodes are shown (similar to marker, but with less intensity)'),
        ItemFunctionDef('UpdateGraphics'),
        ],
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   MarkerSuperElementRigid   +++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
definitions.append(ItemDefinition(
    className='MarkerSuperElementRigid',
    deprecatedValues={'rotationMode': {0: Deprecated('1.13.796', 2029, advice='rotationMode = Alternative, or BestFit for large rotations of the interface')}},
    drawing=r'At the weighted position of its mesh nodes, deformed with `bodies.deformationScaleFactor`, with its frame.',
    drawingSettings=['bodies.deformationScaleFactor'],
    cParentClass=ParentClassCMarker,
    addIncludesC='class CObjectSuperElement;\n#include "System/SuperElementMarkerInterface.h" //the interface of the superelement markers (#3450)\n',
    overallDescription=r'A position and orientation (rigid-body) marker attached to a SuperElement, such as ObjectFFRF, ObjectGenericODE2 and ObjectFFRFreducedOrder. The marker acts on the mesh nodes, not on the underlying nodes of the object. On a superelement whose mesh nodes are nodes of the object (ObjectSolidFEM, ObjectGenericODE2, ObjectFFRF), the marker depends on the coordinates of its mesh nodes and of the reference frame only: a connector or load on it is differentiated by these coordinates, and its Jacobians (mbs.ComputeItem) have these columns, those of the reference frame first, then those of the mesh nodes in the order of meshNodeNumbers. On ObjectFFRFreducedOrder, the weighted sums over the mesh nodes are computed once at Assemble as weighted sums of the modes (`precomputeMarkerModes`), so that the cost per evaluation does not grow with the number of mesh nodes. Note that in contrast to the MarkerSuperElementPosition, this marker needs a set of interface nodes which are not aligned at one line, such that these node points can represent a rigid body motion. Note that definitions of marker positions are slightly different from MarkerSuperElementPosition.',
    classType=ClassTypeMarker,
    miniExample=r"""    #a rigid body marker on four mesh nodes of a super element, here four free mass points of a
    #ObjectGenericODE2; the marker averages their motion, a force on it is shared by the weights
    nodes = [mbs.AddNode(NodePoint(referenceCoordinates=p)) for p in [[0,0,0],[1,0,0],[1,1,0],[0,1,0]]]
    oSuper = mbs.AddObject(ObjectGenericODE2(nodeNumbers=nodes, massMatrix=np.eye(12)))
    mSuper = mbs.AddMarker(MarkerSuperElementRigid(bodyNumber=oSuper, meshNodeNumbers=[0,1,2,3],
                                                   weightingFactors=[0.25]*4))
    mbs.AddLoad(LoadForceVector(markerNumber=mSuper, loadVector=[4,0,0]))

    mbs.Assemble()
    mbs.SolveDynamic()

    #each node gets F/4: x = F/(4m)/2*t^2 at t=1
    exu.sys['testResult'] = mbs.GetNodeOutput(nodes[0], exu.OutputVariableType.Displacement)[0] #0.5
    """,
    miniExamplePerformanceTest={'numberOfSteps': 121470},
    detailedDescription=r"""    **Definition of marker quantities**:

    | intermediate variables | symbol | description |
    |---|---|---|
    | number of mesh nodes | $n_m$ | size of `meshNodeNumbers` and `weightingFactors` which are marked; this must not be the number of mesh nodes in the marked object |
    | mesh node number | $i = k_i$ | abbreviation, runs over all marker mesh nodes |
    | mesh node local displacement | $\LU{r}{\uv^{(i)}}$ | current local (within reference frame $r$) displacement of mesh node $k_i$ in object $n_b$ |
    | mesh node local position | $\LU{r}{\pv^{(i)}} = \LU{r}{\xv^{(i)}\cRef} + \LU{r}{\uv^{(i)}}$ | current local (within reference frame $r$, which is the body frame $b$ ,e.g., in `ObjectFFRFreducedOrder`) position of mesh node $k_i$ in object $n_b$ |
    | mesh node local reference position | $\LU{r}{\xv^{(i)}\cRef}$ | local (within reference frame $r$) reference position of mesh node $k_i$ in object $n_b$, see e.g. `ObjectFFRFreducedOrder` |
    | averaged local reference position | $\LU{r}{\xv^\mathrm{avg}\cRef} = \sum_i w_i \LU{r}{\xv^{(i)}\cRef}$ | midpoint reference position of marker; averaged local reference positions of all mesh nodes $k_i$, using weighting for averaging; may not coincide with center point of your idealized joint surface (e.g., midpoint of cylinder), see {numref}`fig-markersuperelementrigid-sketch` |
    | marker centered mesh node local reference position | $\LU{r}{\pv^{(i)}\cRef} = \LU{r}{\xv^{(i)}\cRef}- \LU{r}{\xv^\mathrm{avg}\cRef}$ | local reference position of mesh node $k_i$ relative to the center position of marker |
    | mesh node local velocity | $\LU{r}{\vv^{(i)}}$ | current local (within reference frame $r$) velocity of mesh node $k_i$ in object $n_b$ |
    | super element reference point | $\LU{0}{\pv}_r$ ($=\LU{0}{\pv}\indt$ in `ObjectFFRFreduced- Order`) | current position (origin) of super element's floating frame (r), which is zero, if the object does not provide a reference frame (such as GenericODE2) |
    | super element rotation matrix | $\LU{0r}{\Rot}$ | current rigid body transformation matrix of super element's floating frame (r), which is the identity matrix, if the object does not provide a reference frame (such as GenericODE2) |
    | super element angular velocity | $\LU{r}{\tomega_r}$ | current local angular velocity of super element's floating frame (r), which is zero, if the object does not provide a reference frame (such as GenericODE2) |
    | interface rotation matrix | $\LU{0i}{\Rot} = \LU{0r}{\Rot} \cdot \mathbf{exp}(\LU{r}{\ttheta}_{m})$ | the rotation of the interface: of the floating frame and of the mesh nodes in it (the best fit for `rotationMode = BestFit`) |
    | marker position | $\LU{0}{\pv}_{m} \!=\! \LU{0}{\pv}_r + \LU{0r}{\Rot} \sum_i w_i \cdot \LU{r}{\pv^{(i)}} + \LU{0i}{\Rot} \LU{i}{\ov}$ | current global position which is provided by marker; $\LU{i}{\ov}$ is the translation of `localHT`, a point fixed to the interface, which turns with it |
    | marker velocity | $\LU{0}{\vv}_{m} = \LU{0}{\dot \pv}_r $ $+ \LU{0r}{\Rot} \left( \LU{r}{\tilde \tomega_r} \sum_i w_i \cdot \LU{r}{\pv^{(i)}} + \sum_i w_i \cdot \LU{r}{\dot \uv^{(i)}} \right)$ $+ \LU{0}{\tilde \tomega_m} \LU{0i}{\Rot} \LU{i}{\ov}$ | current global velocity which is provided by marker, with the global angular velocity $\LU{0}{\tomega_m}$ of the interface |
    | marker rotation matrix | $\LU{0r}{\Rot}_{m} = \LU{0r}{\Rot} \cdot \mathbf{exp}(\LU{r}{\ttheta}_{m}) \LU{rm}{\Rot}$ | current rotation matrix, which transforms the local marker coordinates and adds the rigid body transformation of floating frames $\LU{0r}{\Rot}$; uses exponential map for SO3, assumes that $\ttheta$ represents a rotation vector; $\LU{rm}{\Rot}$ is the rotation of `localHT`, which also turns the local angular velocity |
    | marker local rotation | $\LU{r}{\ttheta}_{m}$ | current local linearized rotations (rotation vector); for the computation, see below for the standard and alternative approach |
    | marker local angular velocity | $\LU{r}{\tomega}_{m}$ | local angular velocity due to mesh node velocity only; for the computation, see below for the standard and alternative approach |
    | marker global angular velocity | $\LU{0}{\tomega}_{m} = \LU{0}{\tomega_{r}} + \LU{0r}{\Rot} \LU{r}{\tomega}_{m}$ | current global angular velocity |

    The rotation of the marker relative to the frame is the exponential map $\mathbf{exp}(\LU{r}{\ttheta}_{m})$ of the
    rotation vector of the standard or the alternative approach, and its angular velocity is the rate of it,
    $\mathbf{T}_{\exp}(\LU{r}{\ttheta}_{m})\tp \LU{r}{\dot \ttheta}_{m}$ in the frame $r$ and
    $\mathbf{T}_{\exp}(\LU{r}{\ttheta}_{m}) \LU{r}{\dot \ttheta}_{m}$ in the frame of the marker, with the tangent
    operator $\mathbf{T}_{\exp}$ of the exponential map; the rotation Jacobian is the one of this angular velocity.
    In the formulas below, $\LU{r}{\tomega}_{m}$ is the rate $\LU{r}{\dot \ttheta}_{m}$ of the
    rotation vector, which $\mathbf{T}_{\exp}\tp$ turns into the angular velocity. The best fit (`rotationMode =
    BestFit`) gives the rotation matrix directly.

    Which mode fits: on bodies with a reference frame (`ObjectFFRFreducedOrder`, `ObjectFFRF`), where the
    interface turns little relative to the frame, the alternative approach (the default) is the most accurate and
    stable one; on superelements without a reference frame (`ObjectSolidFEM`, `ObjectGenericODE2`), where the marker
    carries the whole rotation of the interface, the best fit, since the rotation vector of the alternative approach is
    a linearization about the reference geometry and loses the effect of a moment at large rotations. The standard
    approach gives half the bending rotation of a flat face.

    

    #### Marker background

    The marker allows to realize a multi-point constraint (assuming that the marker is used in a joint constraint), 
    connecting to averaged nodal displacements and rotations (also known as RBE3 in NASTRAN), see e.g. [CITE:HeirmanDesmet2010]. 
    However, using Craig-Bampton RBE2 modes, will create RBE2 multi-point constraints for `ObjectFFRFreducedOrder` objects.

    For more information on the various quantities and their coordinate systems, see table above and {numref}`fig-markersuperelementrigid-sketch`.
    

    (fig-markersuperelementrigid-sketch)=
    ```{figure} /docs/figures/MarkerSuperElementRigid.*
    :width: 400

    Sketch of marker nodes, exemplary node $i$, reference coordinates and marker coordinate system; note the difference of the center of the marker 'surface' (rectangle) marked with the red cross, and the averaged of the averaged local reference position.
    ```


    #### Marker quantities

    The marker provides a 'position' jacobian, which is the derivative of the global marker velocity w.r.t. the 
    object velocity coordinates $\dot \qv_{n_b}$,


    $$
                        \LU{0}{\Jm_{m,pos}} = \frac{\partial \LU{0}{\vv}_{m}}{\dot \qv_{n_b}} \, ;
                        $$

    with a translation $\LU{i}{\ov}$ of `localHT` it contains the term $-\left(\LU{0i}{\Rot} \LU{i}{\ov}\right)\tilde{}\; \LU{0}{\Jm_{m,rot}}$ of
    the rotation Jacobian, which the cases below leave out.

    In case of `ObjectGenericODE2`, assuming pure displacement based nodes,
    the jacobian will consist of zeros and unit matrices $\Im$ ,


    $$
                        \LU{0}{\Jm_{m,pos}^{GenericODE2}} = \frac{\partial \LU{0}{\vv}_{m}}{\dot \qv_{n_b}} 
                              = \left[ \Null,\; \ldots,\; \Null,\; w_0 \Im,\; \Null,\; \ldots,\; \Null,\; w_1 \Im,\; \Null,\; \ldots,\; \Null \right]\, ,
                        $$

    in which the $\Im$ matrices are placed at the according indices of marker nodes.

    In case of `ObjectFFRFreducedOrder`, this jacobian is computed as weighted sum 
    of the position jacobians, see `ObjectFFRFreducedOrder`,


    $$
                        \LU{0}{\Jm_{m,pos}^{FFRFreduced}} = \frac{\partial \LU{0}{\vv}_{m}}{\dot \qv_{n_b}}
                              = \sum_i w_i \LU{0}{\Jm^{(i)}_\mathrm{pos}}
                              = \left[\Im, \; -\LU{0r}{\Rot} \left(\sum_i w_i \LU{r}{\pv^{(i)}} \right)\tilde{}\; \LU{r}{\Gm},\;
                                      \sum_i w_i \LU{0r}{\Rot} \vr{\LU{r}{\tPsi_{r=3i}\tp}}{\LU{r}{\tPsi_{r=3i+1}\tp}}{\LU{r}{\tPsi_{r=3i+2}\tp}} \right] \, .
                        $$

    In `ObjectFFRFreducedOrder`, the jacobian usually affects all reduced coordinates.
    

    #### Standard approach for computation of rotation (`rotationMode = Standard`, deprecated)

    As compared to `MarkerSuperElementPosition`, `MarkerSuperElementRigid` also links the marker to the orientation of 
    the set of nodes provided. For this reason, the check performed in `mbs.assemble()` will take care that the nodes are capable
    to describe rotations.
    The first approach, here called as a standard, follows the idea that displacements contribute to rotation are weighted by their quadratic distance, 
    cf. [CITE:HeirmanDesmet2010], and gives the (small rotation) rotation vector


    $$
                        \LU{r}{\ttheta}_{m} = \frac{\sum_i w_i \LU{r}{\pv_{ref}^{(i)}} \times \LU{r}{\uv^{(i)}}}{\sum_i w_i |\LU{r}{\pv_{ref}^{(i)}}|^2}
                        $$

    Note that $\pv_{ref}^{(i)}$ is not the reference position in the `ObjectFFRFreducedOrder` object, but it is relative to the midpoint reference position
    all marker nodes, given in $\LU{r}{\xv^\mathrm{avg}\cRef}$.
    Accordingly, the marker local angular velocity can be calculated as


    $$
                        \LU{r}{\tomega}_{m} = \LU{r}{\dot \ttheta}_{m} = \frac{\sum_i w_i \LU{r}{\tilde \pv_{ref}^{(i)}} \LU{r}{\vv_i}}{\sum_i w_i |\LU{r}{\pv_{ref}^{(i)}}|^2}
                        $$

    The marker also provides a `rotation' jacobian, which is the derivative of the marker angular velocity $\LU{0}{\tomega}_{m}$ w.r.t. the 
    object velocity coordinates $\dot \qv_{n_b}$,


    $$
                        \LU{0}{\Jm_{m,rot}} = \frac{\partial \LU{0}{\tomega}_{m}}{\partial \dot \qv_{n_b}}
                                          = \frac{\partial \LU{0r}{\Rot}(\LU{r}{\tomega_{r}} + \LU{r}{\tomega}_{m})}{\partial \dot \qv_{n_b}}
                                          = \LU{0r}{\Rot} \left(\frac{\partial \LU{r}{\tomega}_{r}}{\partial \dot \qv_{n_b}} + 
                                                           \frac{\sum_i w_i \LU{r}{\tilde \pv_{ref}^{(i)}} \LU{r}{\Jm_{pos}^{(i)}}}{\sum_i w_i |\LU{r}{\pv_{ref}^{(i)}}|^2} \right)
                        $$

    In case of `ObjectFFRFreducedOrder`, this jacobian is computed as


    $$
    \LU{0}{\Jm_{m,rot}^{FFRFreduced}} = \left[\Null,\; \LU{0r}{\Rot} \LU{r}{\Gm_{local}},\; 
                                                    \LU{0r}{\Rot} \frac{\sum_i w_i \LU{r}{\tilde \pv_{ref}^{(i)}} \LU{r}{\Jm_{pos,f}^{(i)}}}{\sum_i w_i |\LU{r}{\pv_{ref}^{(i)}}|^2} \right]
    $$ (eq-markersuperelementrigid-jacrotstandard)

    in which you should know that
    
    - we used $\frac{\partial \LU{r}{\tomega_{r}} }{\partial \dot \ttheta_r} = \LU{r}{\Gm_{local}}$,
    - $\ttheta_{r}$ represent the rotation parameters for the rigid body node of `ObjectFFRFreducedOrder`,
    - $\LU{r}{\Jm_{pos,f}^{(i)}}$ is the **local** jacobian, which only includes the flexible part of the local jacobian for a single mesh node, $\LU{r}{\Jm_{pos}^{(i)}}$ (note the small $r$ on the upper left), as defined in `ObjectFFRFreducedOrder`.

    For further quantities also consult the according description in `ObjectFFRFreducedOrder`.




    #### Alternative computation of rotation (`rotationMode = Alternative`, the default)

    The alternative approach improves the averaging of the motion of the marker nodes with respect to rotations.

    In the alternative approach, the weighting matrix $\Wm$ 
    has the interpretation of an inertia tensor built from nodes using weights equal to node masses.
    In such an interpretation, the 'local angular momentum' w.r.t. the marker (averaged) position can be computed as 


    $$
    \Wm \LU{r}{\tomega}_{m} = \sum_i w_i \LU{r}{\tilde \pv_{ref}^{(i)}} \left(\LU{r}{\vv^{(i)}} - \LU{r}{\vv^\mathrm{avg}}\right)= 
           -\sum_i  \left( w_i \LU{r}{\tilde \pv_{ref}^{(i)}} \LU{r}{\tilde \pv_{ref}^{(i)}} \right) \LU{r}{\tomega}_{m}
    $$ (eq-markersuperelementrigid-omegaandwm)

    which implicitly defines the weighting matrix $\Wm$, which must be invertable (but it is only a $3 \times 3$ matrix!),


    $$
                        \Wm = -\sum_i  w_i \LU{r}{\tilde \pv_{ref}^{(i)}} \LU{r}{\tilde \pv_{ref}^{(i)}}
                        $$

    Furthermore, we need to introduce the averaged velocity of the marker averaged reference position, using $\LU{r}{\dot \uv^{(i)}} = \LU{r}{\vv^{(i)}}$, which is defined as


    $$
                        \LU{r}{\vv^\mathrm{avg}} = \sum_i  w_i \LU{r}{\vv^{(i)}} \, ,
                        $$

    similar to the averaged local reference position $\LU{r}{\xv^\mathrm{avg}\cRef}$ given in the table above, see also {numref}`fig-markersuperelementrigid-sketch`.

    In the alternative approach, thus the marker local rotations read


    $$
                        \LU{r}{\ttheta}_{m,alt} = \Wm^{-1} \sum_i w_i \LU{r}{\tilde \pv_{ref}^{(i)}} \left( \LU{r}{\uv^{(i)}} - \LU{r}{\xv^\mathrm{avg}\cRef} \right) \, ,
                        $$

    and the marker local angular velocity is defined as


    $$
                        \LU{r}{\tomega}_{m,alt} = \Wm^{-1} \sum_i w_i \LU{r}{\tilde \pv_{ref}^{(i)}} \left( \LU{r}{\vv^{(i)}} - \LU{r}{\vv^\mathrm{avg}} \right) \, .
                        $$

    Note that, the average velocity $\LU{r}{\vv^\mathrm{avg}}$ would cancel out in a symmetric mesh, but would cause spurious 
    angular velocities in unsymmetric (w.r.t. the axis of rotation) distribition of mesh nodes. 
    This could even lead to spurious rotations or angular velocities in pure translatoric motion.

    In the alternative mode, the Jacobian for the rotation / angular velocity is defined as


    $$
                        \LU{0}{\Jm_{m,rot,alt}} = \frac{\partial \LU{0}{\tomega}_{m}}{\partial \dot \qv_{n_b}}
                                          = \frac{\partial \LU{0r}{\Rot}(\LU{r}{\tomega_{r}} + \LU{r}{\tomega}_{m})}{\partial \dot \qv_{n_b}}
                                          = \LU{0r}{\Rot} \left(\frac{\partial \LU{r}{\tomega}_{r}}{\partial \dot \qv_{n_b}}  + 
                                                                \Wm^{-1} \sum_i w_i \LU{r}{\tilde \pv_{ref}^{(i)}} \LU{r}{\Jm_{pos}^{(i)}}\right)
                        $$

    In case of `ObjectFFRFreducedOrder`, this jacobian is computed as


    $$
                        \LU{0}{\Jm_{m,rot,alt}^{FFRFreduced}} = \left[\Null,\; \LU{0r}{\Rot} \LU{r}{\Gm_{local}},\; 
                                                                        \LU{0r}{\Rot} \Wm^{-1} \sum_i w_i \LU{r}{\tilde \pv_{ref}^{(i)}} \LU{r}{\Jm_{pos,f}^{(i)}} \right]
                        $$

    see also the descriptions given after {eq}`eq-markersuperelementrigid-jacrotstandard` in the 'standard' approach.

    #### Best-fit rotation (`rotationMode = BestFit`)

    The rotation of the marker relative to the reference frame is the rotation $\Rm$ of the polar decomposition
    $\Hm = \Rm \Sm$ of


    $$
                        \Hm = \sum_i w_i \left( \LU{r}{\pv^{(i)}} - \sum_j w_j \LU{r}{\pv^{(j)}} \right) \LU{r}{\pv_{ref}^{(i)}}\tp \, ,
                        $$

    the rotation that fits the current positions $\LU{r}{\pv^{(i)}}$ of the mesh nodes best in the weighted least-squares
    sense, for rotations of any size; with $\Rm = \Im$ in the reference configuration. Its angular velocity is exactly the
    rate of $\Rm$,


    $$
                        \LU{r}{\tomega}_{m,fit} = \left(\mathrm{tr}(\Sm)\, \Im - \Rm \Sm \Rm\tp \right)^{-1} \sum_i w_i
                        \left(\Rm \LU{r}{\pv_{ref}^{(i)}}\right) \times \left( \LU{r}{\vv^{(i)}} - \LU{r}{\vv^\mathrm{avg}} \right) \, ,
                        $$

    and the Jacobian is the one of the alternative approach with $\Wm$ replaced by
    $\mathrm{tr}(\Sm)\, \Im - \Rm \Sm \Rm\tp$ and $\LU{r}{\pv_{ref}^{(i)}}$ by $\Rm \LU{r}{\pv_{ref}^{(i)}}$. In the
    reference configuration it equals the alternative approach. On `ObjectFFRFreducedOrder` with
    `precomputeMarkerModes = True`, $\Hm$ is linear in the modal coordinates $\qv_m$, $\Hm = \Hm_0 + \sum_k q_{m,k} \Hm_k$,
    with the $3 \times 3$ matrices $\Hm_k$ of the modes computed at Assemble; the angular velocity and the Jacobian
    follow from $\Rm \Hm_k\tp$, so that the cost grows with the number of modes only.



     **EXAMPLE for marker on body 4, mesh nodes 10,11,12,13**:


    `MarkerSuperElementRigid(bodyNumber = 4, meshNodeNumber = [10, 11, 12, 13], weightingFactors = [0.25, 0.25, 0.25, 0.25], referencePosition=[0,0,0])`



     For detailed examples, see `TestModels`.
""",
    mainParentClass=MainParentClassMainMarker,
    visuParentClass=VisuParentClassVisualizationMarker,
    members=[
        ItemParameter(type=TString, destination=DestMain, fromParent=True,
            pythonName='name',
            defaultValue=NoDefaultValue,
            description=r"marker's unique name"),
        ItemParameter(type=TIndex(ItemObject), destination=DestComp+DestParam,
            pythonName='bodyNumber',
            defaultValue=DVInvalidIndex,
            description=r'$n_b$body number to which marker is attached to'),
        ItemParameter(type=TVectorND(3), destination=DestComp+DestParam,
            pythonName='offset',
            defaultValue=CppValue('Vector3D({0.,0.,0.})', 'None', 'None (zero)'),
            deprecated=Deprecated('1.13.802', 2031, advice='use localHT, e.g. localHT=HTtranslate(offset): the translation of localHT, which offset sets, turns with the interface'),
            description=r"""$\LU{r}{\ov_{ref}}$the translation of localHT: the position of the marker against the weighted position of the mesh nodes, in the frame of the interface""",
            partOfHT='localHT'),
        ItemParameter(type=THomogeneousTransformation, destination=DestComp+DestParam,
            pythonName='localHT',
            defaultValue=CppValue('HomogeneousTransformation()', 'None', 'None (identity)'),
            description=r"""$\LU{r}{\Hm}_{m}$the frame of the marker against the frame of the interface, which the marker computes from the mesh nodes (the weighted position and the rotation of rotationMode), as homogeneous transformation: its translation is a point fixed to the interface and turns with it, its rotation turns the marker frame; a 4x4 matrix, its 16 values row by row or an exu.HT; None: not given"""),
        ItemParameter(type=TArrayIndex, destination=DestComp+DestParam,
            pythonName='meshNodeNumbers',
            defaultValue='ArrayIndex()',
            description=r"""$[k_0,\,\ldots,\,k_{n_m-1}]\tp$a list of $n_m$ mesh node numbers of superelement (=interface nodes) which are used to compute the body-fixed marker position and orientation; the related nodes must provide 3D position information, such as NodePoint, NodePoint2D, NodeRigidBody[..]; in order to retrieve the global node number, the generic body needs to convert local into global node numbers"""),
        ItemParameter(type=TVector, destination=DestComp+DestParam,
            pythonName='weightingFactors',
            defaultValue='Vector()',
            description=r"""$[w_{0},\,\ldots,\,w_{n_m-1}]\tp$a list of $n_m$ weighting factors per node to compute the final local position and orientation; these factors could be based on surface integrals of the constrained mesh faces"""),
        ItemParameter(type=TMarkerRotationMode, destination=DestComp+DestParam,
            pythonName='rotationMode',
            defaultValue='MarkerRotationMode::Alternative',
            description=r'how the rotation of the marker follows from its mesh nodes, see MarkerRotationMode: Alternative (the default), for bodies with a reference frame such as ObjectFFRFreducedOrder; BestFit, for large rotations of the interface on superelements without a reference frame such as ObjectSolidFEM; the integers 0 (Standard), 1 (Alternative) and 2 (BestFit) are accepted as well'),
        ItemParameter(type=TMarkerRotationMode, destination=DestComp+DestParam,
            pythonName='useAlternativeApproach',
            deprecated=Deprecated('1.13.796', 2031),
            defaultValue=NoDefaultValue,
            description=r'rotationMode'),
        ItemParameter(type=TIndex, destination=DestComp+DestParam,
            pythonName='rotationsExponentialMap',
            defaultValue=2,
            deprecated=Deprecated('1.13.796', 2031, advice='leave it out: the rotation is the exponential map and its angular velocity the rate of it'),
            description=r'2, the default, is the exponential map for the rotation and its rate for the angular velocity and the rotation Jacobian (3 is the same); 0 linearized rotations and angular velocities, 1 the exponential map with linearized angular velocities, 4 to 6 other variants of the tangent map, none of them consistent'),
        ItemParameter(type=TSuperElementMarkerInterface, destination=DestComp, cFlags=CFMutable+CFNoInterface,
            pythonName='markerInterface',
            defaultValue='SuperElementMarkerInterface()',
            description=r'what the marker needs of the mesh nodes that depends only on the reference configuration, computed at Assemble (#3450)'),
        ItemFunctionDef('ParametersHaveChanged',
            implementation='markerInterface.isInitialized = false;'),
        ItemFunctionDef('PostAssemble'),
        ItemFunctionDef('AssembleCoordinates'),
        ItemFunctionDef('GetODE2CoordinateSubset',
            implementation='return markerInterface.HasCoordinateSubset() ? &markerInterface.globalODE2Coordinates : nullptr;'),
        ItemFunction(type='const SuperElementMarkerInterface&', destination=DestComp, cFlags=CFConst, isVirtual=False,
            pythonName='ValidMarkerInterface', args='const CObjectSuperElement& cObject, SuperElementMarkerInterface& temp',
            description=r'the interface computed at Assemble, or computed into temp if a parameter changed since (#3450)'),
        ItemFunctionDef('GetObjectNumber',
            implementation='return parameters.bodyNumber;'),
        ItemFunctionDef('SetObjectNumber',
            args='Index objectNumber, Index localIndex = 0',
            implementation='parameters.bodyNumber = objectNumber;'),
        ItemFunctionDef('GetNumberOfObjects',
            implementation='return 1;'),
        ItemTypes('Marker', ['Body', 'Object', 'Position', 'Orientation', 'SuperElement'],
            description=r'return marker type (for node treatment in computation)'),
        ItemFunctionDef('GetDimension',
            implementation='return 3;'),
        ItemFunctionDef('GetPosition'),
        ItemFunctionDef('GetVelocity'),
        ItemFunctionDef('GetRotationMatrix',
            description='return configuration dependent rotation matrix of node; returns always a 3D Matrix'),
        ItemFunctionDef('GetAngularVelocity'),
        ItemFunctionDef('GetAngularVelocityLocal',
            description='return configuration dependent local (=body-fixed) angular velocity of node; returns always a 3D Vector'),
        ItemFunctionDef('ComputeMarkerData'),
        ItemFunctionDef('GetRadialKinematics'),
        ItemFunction(type=Tvoid, destination=DestComp, cFlags=CFConst,
            pythonName='GetKinematicsJacobianRigid', args='const CSystemData& cSystemData, MarkerRigid<Real>& kinematics, MarkerTemp& temp',
            description=r'frame and velocities, and the position and rotation Jacobians into temp, without the marker data (#2745)'),
        ItemFunction(type=TIndex, destination=DestComp, cFlags=CFConst,
            pythonName='GetKinematicsRigid', args='const CSystemData& cSystemData, MarkerRigid<Real>& kinematics, MarkerTemp& temp',
            description=r'frame and velocities, without the Jacobians, which AddGeneralizedForceTorque forms (#2745)'),
        ItemFunction(type=Tvoid, destination=DestComp, cFlags=CFConst,
            pythonName='AddGeneralizedForceTorque', args='const CSystemData& cSystemData, const Vector3D& force, const Vector3D& torque, MarkerTemp& temp, LinkedDataVector& ode2Lhs',
            description=r'add J_pos^T force + J_rot^T torque to ode2Lhs; the Jacobians formed here (#2745)'),
        ItemFunction(type='const char*', destination=DestMain, cFlags=CFConst,
            pythonName='GetTypeName',
            implementation='return "SuperElementRigid";',
            description=r"Get type name of marker (without keyword 'Marker'...!); could also be realized via a string -> type conversion?"),
        ItemFunctionDef('CheckPreAssembleConsistency'),
        ItemFunction(type=Tvoid, destination=DestComp, cFlags=CFConst, isVirtual=False,
            pythonName='GetWeightedRotations',
            args='const CSystemData& cSystemData, Vector3D& weightedRotations, ConfigurationType configuration = ConfigurationType::Current',
            description=r'the weighted rotation of the mesh nodes, in the frame of the superelement'),
        ItemFunction(type=Tvoid, destination=DestComp, cFlags=CFConst, isVirtual=False,
            pythonName='GetWeightedAngularVelocity',
            args='const CSystemData& cSystemData, Vector3D& weightedAngularVelocity, ConfigurationType configuration = ConfigurationType::Current',
            description=r'the angular velocity of the marker relative to the frame of the superelement, in that frame: the rate of the rotation (#3613)'),
        ItemFunction(type=Tvoid, destination=DestComp, cFlags=CFConst, isVirtual=False,
            pythonName='ComputeRotationMatrix',
            args='const Matrix3D& frameRotationMatrix, const Vector3D& weightedRotations, Matrix3D& rotationMatrix',
            description=r'the rotation matrix of the marker from the rotation of the floating frame and the weighted rotations, as rotationsExponentialMap chooses'),
        ItemParameter(type=TBool, destination=DestVisu, fromParent=True,
            pythonName='show',
            defaultValue=True,
            description=r'set true, if item is shown in visualization and false if it is not shown'),
        ItemParameter(type=TBool, destination=DestVisu,
            pythonName='showMarkerNodes',
            defaultValue=True,
            description=r'set true, if all nodes are shown (similar to marker, but with less intensity)'),
        ItemFunctionDef('UpdateGraphics'),
        ],
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   MarkerSuperElementInterface   +++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
definitions.append(ItemDefinition(
    className='MarkerSuperElementInterface',
    deprecatedValues={'rotationMode': {0: Deprecated('1.13.796', 2029, advice='rotationMode = Alternative, or BestFit for large rotations of the interface')}},
    drawing=r'Its frame at the weighted position of its mesh nodes, without the deformation scale factor.',
    drawingSettings=[],
    cParentClass=ParentClassCMarker,
    addIncludesC='class CObjectSuperElement;\n#include "Autogenerated/markers/CMarkerSuperElementRigid.h" //the pose is that of MarkerSuperElementRigid\n'
        '//! the number of fields of a marker: those of a MarkerSuperElementInterface, 0 for any other marker, whose vectorValue\n'
        '//! in the MarkerData may hold the values of another marker; for the connectors on interfaces\n'
        'Index NumberOfInterfaceFields(const CSystemData& cSystemData, Index markerNumber);\n',
    overallDescription=r'An interface of a mesh on ObjectFFRFreducedOrder, ObjectSolidFEM or ObjectGenericODE2: the pose of a MarkerSuperElementRigid on its mesh nodes plus the amplitudes of polynomial fields of the interface - its in-plane stretch and shear, its warping, the bending of its cross-section -, for ObjectConnectorInterfaceSpringDamper, which joins two interfaces with their deformation. The fields come from FEMmodel.GetInterface, which also computes the modes of the interface elements FlexibleIE and PolynomialIE of ComputeHurtyCraigBamptonModes.',
    classType=ClassTypeMarker,
    miniExample=r"""    from exudyn.FEM import FEMmodel, ObjectFFRFreducedOrderInterface, HCBstaticModeSelection
    #a block of tetrahedra reduced with a flexible interface element at each end
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[1, 0.2, 0.2], divisions=[4, 1, 1])
    fem.ComputeMassAndStiffnessMatrices(MaterialSolidBasic(density=1000, youngsModulus=1e6, poissonsRatio=0.3))
    ends = [fem.GetNodesInPlane([0, 0, 0], [1, 0, 0]), fem.GetNodesInPlane([1, 0, 0], [1, 0, 0])]
    fem.ComputeHurtyCraigBamptonModes(ends, 2, computationMode=HCBstaticModeSelection.FlexibleIE,
                                      interfaceFields=['stretch'])
    body = ObjectFFRFreducedOrderInterface(fem).AddObjectFFRFreducedOrder(mbs)
    tip = fem.interfaces[1]
    mTip = mbs.AddMarker(MarkerSuperElementInterface(bodyNumber=body['oFFRFreducedOrder'], meshNodeNumbers=tip['nodes'],
                                                     weightingFactors=tip['weights'], interfaceFields=tip['fields']))
    mbs.Assemble()
    #the tip face is in its reference configuration: no stretch
    exu.sys['testResult'] = sum(abs(mbs.GetMarkerOutput(mTip, exu.OutputVariableType.Coordinates))) #0
    """,
    detailedDescription=r"""    #### The pose and the field amplitudes

    The position, the rotation and the velocities are those of a MarkerSuperElementRigid with the same mesh nodes,
    weights, `rotationMode` and `localHT`. Besides, the marker gives the amplitudes $\av$ of the $k$ fields
    $\tPhi_j$ of the interface, the weighted projections of the displacements of its mesh nodes in the body frame,

    $$
    a_j = \sum_i w_i\, \tPhi_j^{(i)} \cdot \LU{b}{\uv^{(i)}} , \quad j = 0, \ldots, k-1 ,
    $$

    with the field values $\tPhi_j^{(i)}$ of `interfaceFields`. With fields orthonormal to the rigid motions in the
    inner product weighted by $w_i$, as FEMmodel.GetInterface computes them, the amplitudes do not see a rigid
    motion of the interface. On ObjectFFRFreducedOrder, $\LU{b}{\uv^{(i)}} = \tPsi^{(i)} \qv_m$ with the modal
    coordinates $\qv_m$, so that $\av = \Am \qv_m$ with a constant matrix $\Am$, computed at Assemble; their Jacobian
    by the coordinates of the body has $\Am$ in the columns of the modal coordinates and zeros in those of the rigid
    body node. On ObjectSolidFEM and ObjectGenericODE2, which have no frame and whose mesh nodes are their nodes, the
    displacements are those relative to the best-fit rigid motion
    of the interface, $\uv^{(i)} = \Rot\tp (\xv^{(i)} - \bar\xv) - (\mathbf{X}^{(i)} - \bar{\mathbf{X}})$, with the rotation $\Rot$ of
    `rotationMode` BestFit (required there) and the weighted means $\bar\xv$, $\bar{\mathbf{X}}$ of the current and the reference
    positions; the Jacobian is $w_i \tPhi_j^{(i)T} \Rot\tp$ in the columns of the mesh nodes, without the derivative of
    $\Rot$, which the fields, orthogonal to the rotations, do not see to first order. The amplitudes and their velocities
    are the coordinates of the marker (OutputVariableType Coordinates, Coordinates_t).

    #### The fields between the nodes

    With `interfaceLength` $L_I > 0$, the marker knows the coordinates $(u, v)$ of the interface, along the in-plane
    axes $\ev_1$, $\ev_2$ of `interfaceAxes` from the weighted center of its nodes, over $L_I$; with
    `interfaceFieldCoefficients`, its fields are polynomials in them,
    $\tPhi_j(u, v) = \sum_{a + b \le d} \cv_{j,ab}\, u^a v^b$, which ObjectConnectorInterfaceSpringDamper evaluates
    at any integration point. FEMmodel.GetInterface gives the axes, the length and the coefficients, the
    least-squares fit of the fields at the nodes, exact for a plane interface.

    #### What it is for

    ObjectConnectorInterfaceSpringDamper joins two such markers by a layer over the interface, ObjectJointInterface by
    their poses and their amplitudes, so that two reduced bodies
    cut at an interface deform as one body; the modes of `HCBstaticModeSelection.FlexibleIE` with the same fields carry
    the deformation of the interface. Any connector on a Position and Orientation marker takes it as a rigid marker,
    and ObjectConnectorCoordinateVector its amplitudes.
""",
    mainParentClass=MainParentClassMainMarker,
    visuParentClass=VisuParentClassVisualizationMarker,
    members=[
        ItemParameter(type=TString, destination=DestMain, fromParent=True,
            pythonName='name',
            defaultValue=NoDefaultValue,
            description=r"marker's unique name"),
        ItemParameter(type=TIndex(ItemObject), destination=DestComp+DestParam,
            pythonName='bodyNumber',
            defaultValue=DVInvalidIndex,
            description=r'$n_b$the ObjectFFRFreducedOrder, ObjectSolidFEM or ObjectGenericODE2 to which the marker is attached'),
        ItemParameter(type=TArrayIndex, destination=DestComp+DestParam,
            pythonName='meshNodeNumbers',
            defaultValue='ArrayIndex()',
            description=r"""$[k_0,\,\ldots,\,k_{n_m-1}]\tp$the $n_m$ mesh nodes of the interface, e.g. interface['nodes'] of FEMmodel.GetInterface"""),
        ItemParameter(type=TVector, destination=DestComp+DestParam,
            pythonName='weightingFactors',
            defaultValue='Vector()',
            description=r"""$[w_{0},\,\ldots,\,w_{n_m-1}]\tp$the weights of the mesh nodes, with the sum 1, e.g. interface['weights']"""),
        ItemParameter(type=TNumpyMatrix, destination=DestComp+DestParam,
            pythonName='interfaceFields',
            defaultValue='Matrix()',
            description=r"""$[\tPhi_0,\,\ldots,\,\tPhi_{k-1}]$the $k$ fields of the interface as columns, $3 n_m$ rows - x, y, z of each mesh node in the body frame -, e.g. interface['fields']; no columns: the marker gives no amplitudes"""),
        ItemParameter(type=TNumpyMatrix, destination=DestComp+DestParam,
            pythonName='interfaceFieldCoefficients',
            defaultValue='Matrix()',
            description=r"""the fields as polynomials in the coordinates $(u, v)$ of the interface, $3k$ rows - row $3j + c$ the component $c$ of field $j$ in the body frame - and a column per monomial $u^a v^{e-a}$, $e = 0, \ldots, d$, $a = e, \ldots, 0$, e.g. interface['coefficients']; for ObjectConnectorInterfaceSpringDamper, which evaluates the fields between the nodes"""),
        ItemParameter(type=TMatrixND(3, 3), destination=DestComp+DestParam,
            pythonName='interfaceAxes',
            defaultValue='EXUmath::unitMatrix3D',
            description=r"""$[\ev_1,\, \ev_2,\, \nv]$the in-plane axes and the normal of the interface as columns, in the body frame, e.g. interface['axes']"""),
        ItemParameter(type=TReal(minimum=0), destination=DestComp+DestParam,
            pythonName='interfaceLength',
            defaultValue=0.,
            description=r"""$L_I$the length of the interface, the unit of $u$ and $v$, e.g. interface['length']; 0: no coordinates $(u, v)$, the marker cannot be evaluated between its nodes"""),
        ItemParameter(type=THomogeneousTransformation, destination=DestComp+DestParam,
            pythonName='localHT',
            defaultValue=CppValue('HomogeneousTransformation()', 'None', 'None (identity)'),
            description=r"""the frame of the marker against the frame of the interface, as in MarkerSuperElementRigid"""),
        ItemParameter(type=TMarkerRotationMode, destination=DestComp+DestParam,
            pythonName='rotationMode',
            defaultValue='MarkerRotationMode::Alternative',
            description=r'how the rotation of the marker follows from its mesh nodes, as in MarkerSuperElementRigid; Alternative, the default, for ObjectFFRFreducedOrder, BestFit for ObjectSolidFEM and ObjectGenericODE2'),
        ItemParameter(type=TCMarkerSuperElementRigid, destination=DestComp, cFlags=CFMutable+CFNoInterface,
            pythonName='rigidMarker',
            defaultValue='CMarkerSuperElementRigid()',
            description=r'the MarkerSuperElementRigid of the pose, with the parameters of this marker'),
        ItemParameter(type=TResizableMatrix, destination=DestComp, cFlags=CFMutable+CFNoInterface,
            pythonName='nodeCoordinates',
            defaultValue='ResizableMatrix()',
            description=r'$(u_i, v_i)$the coordinates of the mesh nodes in the interface, $n_m$ x 2, computed at Assemble if interfaceLength > 0'),
        ItemParameter(type=TResizableMatrix, destination=DestComp, cFlags=CFMutable+CFNoInterface,
            pythonName='fieldModes',
            defaultValue='ResizableMatrix()',
            description=r'$\Am$the amplitudes of the modes, k x (number of modes), computed at Assemble'),
        ItemFunctionDef('ParametersHaveChanged'),
        ItemFunctionDef('PostAssemble'),
        ItemFunctionDef('AssembleCoordinates'),
        ItemFunctionDef('GetODE2CoordinateSubset',
            implementation='return rigidMarker.GetODE2CoordinateSubset();'),
        ItemFunctionDef('GetObjectNumber',
            implementation='return parameters.bodyNumber;'),
        ItemFunctionDef('SetObjectNumber',
            args='Index objectNumber, Index localIndex = 0',
            implementation='parameters.bodyNumber = objectNumber;'),
        ItemFunctionDef('GetNumberOfObjects',
            implementation='return 1;'),
        ItemTypes('Marker', ['Body', 'Object', 'Position', 'Orientation', 'SuperElement', 'Coordinates'],
            description=r'return marker type (for node treatment in computation)'),
        ItemFunctionDef('GetDimension',
            implementation='return 3;'),
        ItemFunctionDef('GetPosition',
            implementation='rigidMarker.GetPosition(cSystemData, position, configuration);'),
        ItemFunctionDef('GetVelocity',
            implementation='rigidMarker.GetVelocity(cSystemData, velocity, configuration);'),
        ItemFunctionDef('GetRotationMatrix',
            implementation='rigidMarker.GetRotationMatrix(cSystemData, rotationMatrix, configuration);'),
        ItemFunctionDef('GetAngularVelocity',
            implementation='rigidMarker.GetAngularVelocity(cSystemData, angularVelocity, configuration);'),
        ItemFunctionDef('GetAngularVelocityLocal',
            implementation='rigidMarker.GetAngularVelocityLocal(cSystemData, angularVelocity, configuration);'),
        ItemFunctionDef('ComputeMarkerData'),
        ItemFunction(type=Tvoid, destination=DestComp, cFlags=CFConst,
            pythonName='GetKinematicsJacobianRigid', args='const CSystemData& cSystemData, MarkerRigid<Real>& kinematics, MarkerTemp& temp',
            implementation='rigidMarker.GetKinematicsJacobianRigid(cSystemData, kinematics, temp);',
            description=r'as MarkerSuperElementRigid'),
        ItemFunction(type=TIndex, destination=DestComp, cFlags=CFConst,
            pythonName='GetKinematicsRigid', args='const CSystemData& cSystemData, MarkerRigid<Real>& kinematics, MarkerTemp& temp',
            implementation='return rigidMarker.GetKinematicsRigid(cSystemData, kinematics, temp);',
            description=r'as MarkerSuperElementRigid'),
        ItemFunction(type=Tvoid, destination=DestComp, cFlags=CFConst,
            pythonName='AddGeneralizedForceTorque', args='const CSystemData& cSystemData, const Vector3D& force, const Vector3D& torque, MarkerTemp& temp, LinkedDataVector& ode2Lhs',
            implementation='rigidMarker.AddGeneralizedForceTorque(cSystemData, force, torque, temp, ode2Lhs);',
            description=r'as MarkerSuperElementRigid'),
        ItemFunction(type=Tvoid, destination=DestComp, isVirtual=False,
            pythonName='SetRigidMarker', args='',
            description=r'the parameters of this marker into the MarkerSuperElementRigid of the pose'),
        ItemFunction(type=Tvoid, destination=DestComp, cFlags=CFConst, isVirtual=False,
            pythonName='EvaluateFields', args='Real u, Real v, ResizableMatrix& fields',
            description=r'the fields at (u, v) from interfaceFieldCoefficients, 3 x k, in the body frame'),
        ItemFunction(type=Tvoid, destination=DestComp, cFlags=CFConst, isVirtual=False,
            pythonName='GetAmplitudes', args='const CSystemData& cSystemData, ResizableVector& amplitudes, ResizableVector& amplitudes_t, ConfigurationType configuration',
            description=r'the field amplitudes and their velocities'),
        ItemFunction(type='const char*', destination=DestMain, cFlags=CFConst,
            pythonName='GetTypeName',
            implementation='return "SuperElementInterface";',
            description=r"Get type name of marker (without keyword 'Marker'...!)"),
        ItemFunctionDef('CheckPreAssembleConsistency'),
        ItemParameter(type=TBool, destination=DestVisu, fromParent=True,
            pythonName='show',
            defaultValue=True,
            description=r'set true, if item is shown in visualization and false if it is not shown'),
        ItemFunctionDef('UpdateGraphics'),
        ],
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   MarkerKinematicTreeRigid   ++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
definitions.append(ItemDefinition(
    className='MarkerKinematicTreeRigid',
    cParentClass=ParentClassCMarker,
    overallDescription=r'A position and orientation (rigid-body) marker attached to a kinematic tree. The marker is attached to the ObjectKinematicTree object and additionally needs a link number as well as a local position, similar to the SensorKinematicTree. The marker allows to attach loads (LoadForceVector and LoadTorqueVector) at arbitrary links or position. It also allows to attach connectors (e.g., spring dampers or actuators) to the kinematic tree. Finally, joint constraints can be attached, which allows for realization of closed loop structures. NOTE, however, that it is less efficient to attach many markers to a kinematic tree, therefor for forces or joint control use the structures available in kinematic tree whenever possible.',
    classType=ClassTypeMarker,
    miniExample=r"""    #a rigid body marker on link 0 of a kinematic tree with one prismatic joint along x
    nTree = mbs.AddNode(NodeGenericODE2(referenceCoordinates=[0.], initialCoordinates=[0.],
                                        initialCoordinates_t=[0.], numberOfODE2Coordinates=1))
    oTree = mbs.AddObject(ObjectKinematicTree(nodeNumber=nTree, jointTypes=[exu.JointType.PrismaticX], linkParents=[-1],
                                              jointTransformations=exu.Matrix3DList([np.eye(3)]),
                                              jointOffsets=exu.Vector3DList([[0,0,0]]),
                                              linkInertiasCOM=exu.Matrix3DList([np.eye(3)]),
                                              linkCOMs=exu.Vector3DList([[0,0,0]]), linkMasses=[2.]))
    mLink = mbs.AddMarker(MarkerKinematicTreeRigid(objectNumber=oTree, linkNumber=0, localHT=exu.HT(translation=[0.5,0,0])))
    mbs.AddLoad(LoadForceVector(markerNumber=mLink, loadVector=[1,0,0]))

    mbs.Assemble()
    mbs.SolveDynamic()

    #q = F/(2m)*t^2 at t=1
    exu.sys['testResult'] = mbs.GetNodeOutput(nTree, exu.OutputVariableType.Coordinates) #0.25
    """,
    miniExamplePerformanceTest={'numberOfSteps': 638920},
    detailedDescription=r"""    #### Marker quantities

    The link frame of link $n_l$ - its position $\LU{0}{\pv}_{l}$, rotation $\LU{0l}{\Rot}$, velocity
    $\LU{l}{\vv}_{l}$ and angular velocity $\LU{l}{\tomega}_{l}$ in link coordinates - comes from the joint
    transformations of `ObjectKinematicTree`, evaluated from the base to the link.

    | marker quantity | symbol | description |
    |---|---|---|
    | marker position | $\LU{0}{\pv}_{m} = \LU{0}{\pv}_{l} + \LU{0l}{\Rot} \LU{l}{\bv}$ | global position of the local position $\LU{l}{\bv}$ on link $n_l$ |
    | marker velocity | $\LU{0}{\vv}_{m} = \LU{0l}{\Rot} \left(\LU{l}{\vv}_{l} + \LU{l}{\tomega}_{l} \times \LU{l}{\bv} \right)$ | global velocity |
    | marker rotation matrix | $\LU{0m}{\Rot} = \LU{0l}{\Rot} \LU{lm}{\Rot}$ | the rotation of the link frame, turned by the rotation $\LU{lm}{\Rot}$ of `localHT`; the local position does not rotate the marker |
    | marker angular velocity | $\LU{0}{\tomega}_{m} = \LU{0l}{\Rot} \LU{l}{\tomega}_{l}$ | global; the local angular velocity is $\LU{lm}{\Rot}\tp \LU{l}{\tomega}_{l}$ |

    With a floating base, the marker velocity is $\Jm_{pos}\dot\qv$, with the columns of the base coordinates in
    $\Jm_{pos}$; it equals the velocity of the table while the Euler parameters of the base have unit norm, and stays
    consistent with the Jacobian when they do not, as in the stages of an explicit solver.

    #### Jacobians

    The Jacobians have one column per link of the tree, $\qv$ being the joint coordinates. Only the link
    $n_l$ and its parents down to the base have non-zero columns; for such a link $j$, with its joint axis
    $\av_j$ and the origin $\LU{0}{\pv}_j$ of its joint frame, both global,

    $$
    \text{revolute:} \quad \Jm_{pos,j} = \av_j \times \left(\LU{0}{\pv}_{m} - \LU{0}{\pv}_j\right) , \quad \Jm_{rot,j} = \av_j ;
    \qquad
    \text{prismatic:} \quad \Jm_{pos,j} = \av_j , \quad \Jm_{rot,j} = \Null .
    $$

    A force and a torque on the marker act on the joint coordinates as
    $\Qm = \Jm_{pos}\tp \LU{0}{\fv} + \Jm_{rot}\tp \LU{0}{\ttau}$.

    The derivatives of the Jacobians by the joint coordinates, for the Jacobian of a connector, follow from
    the chain: a revolute joint $k$ above $j$ turns the columns of $j$ about $\av_k$, a prismatic one leaves
    them; a joint $k$ at or below $j$ moves the marker position by its column, which changes $\Jm_{pos,j}$ of a
    revolute joint $j$. They give $\partial(\Jm_{pos}\tp \LU{0}{\fv} + \Jm_{rot}\tp \LU{0}{\ttau})/\partial\qv$
    and the derivatives of the marker velocity and angular velocity by $\qv$, so that connectors on the marker
    have their local Jacobian.

    With a floating base (`baseNodeNumber` of the tree), the link frames are in the frame of the base node, and the
    Jacobians have the columns of its coordinates after those of the joints: the translation $\Im$ and, for
    rotation coordinate $k$ with $\av_k = \LU{0b}{\Rot}\,\LU{b}{\Gm}\,\ev_k$ of the base, $\Jm_{pos,k} = \av_k \times
    (\LU{0}{\pv}_{m} - \LU{0}{\pv}_b)$ and $\Jm_{rot,k} = \av_k$. The derivatives of the Jacobians by the coordinates of the
    base are not given, so that the connectors on the marker have the Jacobian of the system then.
    """,
    mainParentClass=MainParentClassMainMarker,
    visuParentClass=VisuParentClassVisualizationMarker,
    members=[
        ItemParameter(type=TString, destination=DestMain, fromParent=True,
            pythonName='name',
            defaultValue=NoDefaultValue,
            description=r"marker's unique name"),
        ItemParameter(type=TIndex(ItemObject), destination=DestComp+DestParam,
            pythonName='objectNumber',
            defaultValue=DVInvalidIndex,
            description=r'$n_b$body number to which marker is attached to'),
        ItemParameter(type=TIndex(minimum=0), destination=DestComp+DestParam, cFlags=CFMustBeGiven,
            pythonName='linkNumber',
            defaultValue=DVInvalidIndex,
            description=r'$n_l$number of link in KinematicTree to which marker is attached to'),
        ItemParameter(type=TVectorND(3), destination=DestComp+DestParam,
            pythonName='localPosition',
            defaultValue=CppValue('Vector3D({0.,0.,0.})', 'None', 'None (zero)'),
            deprecated=Deprecated('1.13.326', 2031, advice='use localHT, e.g. localHT=exu.HT(translation=localPosition), which gives the position and the rotation of the marker frame'),
            description=r"""$\LU{l}{\bv}$local (link-fixed) position of marker at link $n_l$, using the link ($n_l$) coordinate system; the translation of localHT""",
            partOfHT='localHT'),
        ItemParameter(type=THomogeneousTransformation, destination=DestComp+DestParam,
            pythonName='localHT',
            defaultValue=CppValue('HomogeneousTransformation()', 'None', 'None (identity)'),
            description=r"""$\LU{l}{\Hm}_{m}$the frame of the marker in the link frame, as homogeneous transformation: its translation is localPosition, its rotation turns the marker frame against the link; a 4x4 matrix, its 16 values row by row or an exu.HT; None: not given; given together with localPosition, both must agree"""),
        ItemFunctionDef('GetObjectNumber',
            implementation='return parameters.objectNumber;'),
        ItemFunctionDef('SetObjectNumber',
            args='Index objectNumber, Index localIndex = 0',
            implementation='parameters.objectNumber = objectNumber;'),
        ItemFunctionDef('GetNumberOfObjects',
            implementation='return 1;'),
        ItemTypes('Marker', ['Body', 'Object', 'Position', 'Orientation', 'KinematicTree', 'JacobianDerivativeAvailable', 'JacobianDerivativeNonZero'],
            description=r'return marker type (for node treatment in computation)'),
        ItemFunctionDef('GetDimension',
            implementation='return 3;'),
        ItemFunctionDef('GetPosition'),
        ItemFunctionDef('GetVelocity'),
        ItemFunctionDef('GetRotationMatrix',
            description='return configuration dependent rotation matrix of node; returns always a 3D Matrix'),
        ItemFunctionDef('GetAngularVelocity'),
        ItemFunctionDef('GetAngularVelocityLocal',
            description='return configuration dependent local (=body-fixed) angular velocity of node; returns always a 3D Vector'),
        ItemFunctionDef('ComputeMarkerData'),
        ItemFunctionDef('ComputeMarkerDataJacobianDerivative'),
        ItemFunctionDef('GetVelocity_q'),
        ItemFunctionDef('HasJacobianDerivative'),
        ItemFunction(type='const char*', destination=DestMain, cFlags=CFConst,
            pythonName='GetTypeName',
            implementation='return "KinematicTreeRigid";',
            description=r"Get type name of marker (without keyword 'Marker'...!); could also be realized via a string -> type conversion?"),
        ItemFunctionDef('CheckPreAssembleConsistency'),
        ItemParameter(type=TBool, destination=DestVisu, fromParent=True,
            pythonName='show',
            defaultValue=True,
            description=r'set true, if item is shown in visualization and false if it is not shown'),
        ItemFunctionDef('UpdateGraphics'),
        ],
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   MarkerObjectODE2Coordinates   +++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
definitions.append(ItemDefinition(
    className='MarkerObjectODE2Coordinates',
    drawing=r'The item draws nothing.',
    cParentClass=ParentClassCMarker,
    overallDescription=r'A Marker attached to all coordinates of an object (currently only body is possible), e.g. to apply special constraints or loads on all coordinates. The measured coordinates INCLUDE reference + current coordinates.',
    classType=ClassTypeMarker,
    miniExample=r"""    #all coordinates of an object, here of a ObjectGenericODE2 with two free coordinates, tied by a
    #coordinate vector constraint X1 q - X0 q_ground = offset, which is q0 - q1 = 0
    node = mbs.AddNode(NodeGenericODE2(numberOfODE2Coordinates=2, referenceCoordinates=[0,0],
                                       initialCoordinates=[0,0], initialCoordinates_t=[0,0]))
    oGeneric = mbs.AddObject(ObjectGenericODE2(nodeNumbers=[node], massMatrix=np.eye(2)))
    mAll = mbs.AddMarker(MarkerObjectODE2Coordinates(objectNumber=oGeneric))
    mNone = mbs.AddMarker(MarkerNodeCoordinates(nodeNumber=nGround)) #the ground node has no coordinates
    mbs.AddObject(ObjectConnectorCoordinateVector(markerNumbers=[mNone, mAll], scalingMarker0=np.zeros((1,0)),
                                                 scalingMarker1=[[1,-1]], offset=[0]))
    mbs.AddLoad(LoadCoordinate(markerNumber=mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=node, coordinate=0)), load=2))

    mbs.Assemble()
    mbs.SolveDynamic()

    #both coordinates move together: a = F/2 = 1, q1 = a/2*t^2 at t=1
    exu.sys['testResult'] = mbs.GetNodeOutput(node, exu.OutputVariableType.Coordinates)[1] #0.5
    """,
    miniExamplePerformanceTest={'numberOfSteps': 905650},
    detailedDescription=r"""    #### Marker quantities

    | quantity | symbol | as computed |
    |---|---|---|
    | coordinates | $\cv = \qv\cRef + \qv$ | all ABRV:ODE2 coordinates of the body, node after node in the order of its nodes, **including** their reference values |
    | their velocities | $\dot\cv$ | the time derivatives |

    #### Jacobians

    The unit matrix of the size of the body's coordinates. On a body without coordinates (ground) the
    values and the Jacobian are empty.
    """,
    mainParentClass=MainParentClassMainMarker,
    visuParentClass=VisuParentClassVisualizationMarker,
    members=[
        ItemParameter(type=TString, destination=DestMain, fromParent=True,
            pythonName='name',
            defaultValue=NoDefaultValue,
            description=r"marker's unique name"),
        ItemParameter(type=TIndex(ItemObject), destination=DestComp+DestParam,
            pythonName='objectNumber',
            defaultValue=DVInvalidIndex,
            description=r'body number to which marker is attached to'),
        ItemFunctionDef('GetObjectNumber',
            implementation='return parameters.objectNumber;'),
        ItemFunctionDef('SetObjectNumber',
            args='Index objectNumber, Index localIndex = 0',
            implementation='parameters.objectNumber = objectNumber;'),
        ItemFunctionDef('GetNumberOfObjects',
            implementation='return 1;'),
        ItemTypes('Marker', ['Body', 'Object', 'Coordinates', 'JacobianDerivativeAvailable'],
            description=r'return marker type (for node treatment in computation)'),
        ItemFunctionDef('GetDimension'),
        ItemFunctionDef('GetPosition',
            implementation='position = Vector3D({0,0,0});'),
        ItemFunctionDef('ComputeMarkerData'),
        ItemFunctionDef('ComputeMarkerDataJacobianDerivative'),
        ItemFunction(type='const char*', destination=DestMain, cFlags=CFConst,
            pythonName='GetTypeName',
            implementation='return "ObjectODE2Coordinates";',
            description=r"Get type name of marker (without keyword 'Marker'...!); could also be realized via a string -> type conversion?"),
        ItemFunctionDef('CheckPreAssembleConsistency'),
        ItemFunction(type=Tvoid, destination=DestComp, cFlags=CFConst, isVirtual=False,
            pythonName='GetObjectODE2Coordinates',
            args='const CSystemData& cSystemData, Vector& objectCoordinates, Vector& objectCoordinates_t',
            description=r"""return the ABRV:ODE2 coordinate vectors (and derivative) of the attached object"""),
        ItemFunctionDef('UpdateGraphics',
            implementation=''),
        ],
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   MarkerBodyCable2DShape   ++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
definitions.append(ItemDefinition(
    className='MarkerBodyCable2DShape',
    drawing=r'Circles at the points of the cable it acts on.',
    addProtectedC=r"""    static constexpr Index maxNumberOfSegments = 12; //maximum number of contact segments
""",
    cParentClass=ParentClassCMarker,
    overallDescription=r'A special Marker attached to a 2D ANCF beam finite element with cubic interpolation and 8 coordinates.',
    classType=ClassTypeMarker,
    miniExample=r"""    from exudyn.beams import GenerateBeamElementsAlongLine
    #the shape of an ANCF cable element as line segments, for contact: a cantilever falls onto a circle
    cable = ObjectANCFCable2D(massPerLength=1, bendingStiffness=10, axialStiffness=1e4,
                              bendingDamping=0.1)
    beamInfo = GenerateBeamElementsAlongLine(mbs, positionStart=[0,0,0], positionEnd=[1,0,0],
                            numberOfElements=4, beamTemplate=cable, gravity=[0,-9.81,0],
                            groundConstraintsStart=[1,1,0,1])
    nodes, elements = beamInfo['nodes'], beamInfo['elements']
    mCircle = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oGround, localPosition=[0.8,-0.2,0]))
    nSegments = 4
    for e in elements:
        mShape = mbs.AddMarker(MarkerBodyCable2DShape(bodyNumber=e, numberOfSegments=nSegments))
        nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=nSegments, initialCoordinates=[0.1]*nSegments))
        mbs.AddObject(ObjectContactCircleCable2D(markerNumbers=[mCircle, mShape], nodeNumber=nData,
                                                 numberOfContactSegments=nSegments, circleRadius=0.1,
                                                 contactStiffness=1e4))

    mbs.Assemble()
    mbs.SolveDynamic()

    #the tip rests beyond the circle, whose top is at y=-0.1
    exu.sys['testResult'] = mbs.GetNodeOutput(nodes[-1], exu.OutputVariableType.Position)[1]
    """,
    miniExamplePerformanceTest={'numberOfSteps': 57080},
    detailedDescription=r"""    #### Attached to

    A planar ANCF cable element, `ObjectANCFCable2D` or `ObjectALEANCFCable2D`; the marker is made for
    the contact of a circle with the cable (`ObjectContactCircleCable2D`,
    `ObjectContactFrictionCircleCable2D`), which divides the element into `numberOfSegments` segments.
    `Assemble()` refuses it on any other body.

    #### Marker quantities

    The positions and velocities of the `numberOfSegments`+1 equidistant points of the element, at the
    distance `verticalOffset` from the axis in the local $y$-direction, as pairs $(x,\,y)$; and the
    length of the element and, for the ALE element, its axial coordinate, which the contact needs.

    #### Jacobians

    For each point, the two rows of the shape functions of the element, $\partial \LU{0}{\pv}_j /
    \partial \qv$: a force at a segment point acts on the element's coordinates through them.
    """,
    mainParentClass=MainParentClassMainMarker,
    visuParentClass=VisuParentClassVisualizationMarker,
    members=[
        ItemParameter(type=TString, destination=DestMain, fromParent=True,
            pythonName='name',
            defaultValue=NoDefaultValue,
            description=r"marker's unique name"),
        ItemParameter(type=TIndex(ItemObject), destination=DestComp+DestParam,
            pythonName='bodyNumber',
            defaultValue=DVInvalidIndex,
            description=r'body number to which marker is attached to'),
        ItemParameter(type=TIndex(greaterThan=0), destination=DestComp+DestParam,
            pythonName='numberOfSegments',
            defaultValue=3,
            description=r'number of number of segments; each segment is a line and is associated to a data (history) variable; must be same as in according contact element'),
        ItemParameter(type=TReal, destination=DestComp+DestParam,
            pythonName='verticalOffset',
            defaultValue=0.,
            description=r'vertical offset from beam axis in positive (local) Y-direction; this offset accounts for consistent computation of positions and velocities at the surface of the beam'),
        ItemFunctionDef('GetObjectNumber',
            implementation='return parameters.bodyNumber;'),
        ItemFunctionDef('SetObjectNumber',
            args='Index bodyNumber, Index localIndex = 0',
            implementation='parameters.bodyNumber = bodyNumber;'),
        ItemFunctionDef('GetNumberOfObjects',
            implementation='return 1;'),
        ItemTypes('Marker', ['Body', 'Object', 'Coordinate', 'JacobianDerivativeAvailable'],
            description=r'return marker type (for node treatment in computation)'),
        ItemFunctionDef('GetDimension',
            implementation='return 2;'),
        ItemFunctionDef('GetPosition',
            description='return position of marker -> axis-midpoint of ANCF cable'),
        ItemFunctionDef('ComputeMarkerData'),
        ItemFunctionDef('ComputeMarkerDataJacobianDerivative'),
        ItemFunction(type='const char*', destination=DestMain, cFlags=CFConst,
            pythonName='GetTypeName',
            implementation='return "BodyCable2DShape";',
            description=r"Get type name of marker (without keyword 'Marker'...!); could also be realized via a string -> type conversion?"),
        ItemParameter(type=TBool, destination=DestVisu, fromParent=True,
            pythonName='show',
            defaultValue=True,
            description=r'set true, if item is shown in visualization and false if it is not shown'),
        ItemFunctionDef('CheckPreAssembleConsistency'),
        ItemFunctionDef('UpdateGraphics'),
        ],
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   MarkerBodyCable2DCoordinates   ++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
definitions.append(ItemDefinition(
    className='MarkerBodyCable2DCoordinates',
    drawing=r'Circles at the points of the cable it acts on.',
    cParentClass=ParentClassCMarker,
    overallDescription=r'A special Marker attached to the coordinates of a 2D ANCF beam finite element with cubic interpolation.',
    classType=ClassTypeMarker,
    miniExample=r"""    from exudyn.beams import GenerateBeamElementsAlongLine
    #the coordinates of ANCF cable elements for a sliding joint: a mass point slides along a clamped, stiff cable
    cable = ObjectANCFCable2D(massPerLength=1, bendingStiffness=1e4, axialStiffness=1e6)
    beamInfo = GenerateBeamElementsAlongLine(mbs, positionStart=[0,0,0], positionEnd=[2,0,0],
                            numberOfElements=4, beamTemplate=cable,
                            groundConstraintsStart=[1,1,1,1], groundConstraintsEnd=[1,1,1,1])
    nodes, elements = beamInfo['nodes'], beamInfo['elements']
    nMass = mbs.AddNode(NodePoint2D(referenceCoordinates=[0.6,0]))
    mbs.AddObject(ObjectMassPoint2D(nodeNumber=nMass, mass=1))
    mMass = mbs.AddMarker(MarkerNodePosition(nodeNumber=nMass))
    mbs.AddLoad(LoadForceVector(markerNumber=mMass, loadVector=[1,0,0]))

    cableMarkers = [mbs.AddMarker(MarkerBodyCable2DCoordinates(bodyNumber=e)) for e in elements]
    offsets = [0.5*i for i in range(4)] #the element length is 0.5
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=2, initialCoordinates=[1, 0.6])) #element 1, sliding coordinate
    mbs.AddObject(ObjectJointSliding2D(markerNumbers=[mMass, cableMarkers[1]], slidingMarkerNumbers=cableMarkers,
                                       slidingMarkerOffsets=offsets, nodeNumber=nData))

    mbs.Assemble()
    mbs.SolveDynamic()

    #the mass slides: x = 0.6 + F/(2m)*t^2 at t=1, the stiff cable deflects little
    exu.sys['testResult'] = mbs.GetNodeOutput(nMass, exu.OutputVariableType.Position)[0] #1.1
    """,
    miniExamplePerformanceTest={'numberOfSteps': 78860},
    detailedDescription=r"""    #### Attached to

    A planar ANCF cable element, `ObjectANCFCable2D` or `ObjectALEANCFCable2D`; the marker is made for
    the joints that slide along a cable, `ObjectJointSliding2D` and `ObjectJointALEMoving2D`, which
    evaluate the shape functions themselves. `Assemble()` refuses it on any other body.

    #### Marker quantities

    The 8 nodal coordinates of the element - position and slope of both nodes, **including** their
    reference values - and their velocities, and the length of the element.

    #### Jacobians

    The unit matrix of the 8 coordinates: the joint computes the action on each coordinate.
    """,
    mainParentClass=MainParentClassMainMarker,
    visuParentClass=VisuParentClassVisualizationMarker,
    members=[
        ItemParameter(type=TString, destination=DestMain, fromParent=True,
            pythonName='name',
            defaultValue=NoDefaultValue,
            description=r"marker's unique name"),
        ItemParameter(type=TIndex(ItemObject), destination=DestComp+DestParam,
            pythonName='bodyNumber',
            defaultValue=DVInvalidIndex,
            description=r'body number to which marker is attached to'),
        ItemFunctionDef('GetObjectNumber',
            implementation='return parameters.bodyNumber;'),
        ItemFunctionDef('SetObjectNumber',
            args='Index bodyNumber, Index localIndex = 0',
            implementation='parameters.bodyNumber = bodyNumber;'),
        ItemFunctionDef('GetNumberOfObjects',
            implementation='return 1;'),
        ItemTypes('Marker', ['Body', 'Object', 'Coordinate', 'JacobianDerivativeAvailable'],
            description=r'return marker type (for node treatment in computation)'),
        ItemFunctionDef('GetDimension',
            implementation='return 2;'),
        ItemFunctionDef('GetPosition',
            description='return position of marker -> axis-midpoint of ANCF cable'),
        ItemFunctionDef('ComputeMarkerData'),
        ItemFunctionDef('ComputeMarkerDataJacobianDerivative'),
        ItemFunction(type='const char*', destination=DestMain, cFlags=CFConst,
            pythonName='GetTypeName',
            implementation='return "BodyCable2DCoordinates";',
            description=r"Get type name of marker (without keyword 'Marker'...!); could also be realized via a string -> type conversion?"),
        ItemParameter(type=TBool, destination=DestVisu, fromParent=True,
            pythonName='show',
            defaultValue=True,
            description=r'set true, if item is shown in visualization and false if it is not shown'),
        ItemFunctionDef('CheckPreAssembleConsistency'),
        ItemFunctionDef('UpdateGraphics'),
        ],
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   MarkerBodyUser   ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

def MarkerBodyUser_positionUserFunction(mbs: MainSystem, t: Real, itemNumber: Index, qRef: Vector, qTotal: Vector, q_t: Vector,
                                        parameters: Vector) -> Vector3D:
    r"""A user function, which computes the global position of the marker from the coordinates of its bodies.

    Args:
        mbs: provides MainSystem mbs to which the marker belongs
        t: time of the configuration asked for
        itemNumber: integer number of the marker in mbs
        qRef: $\in \Rcal^n$ the reference coordinates of the nodes of the bodies, body by body in the order of bodyNumbers and of the nodes of each body
        qTotal: $\in \Rcal^n$ the total coordinates of these nodes - reference plus displacement coordinates - of the configuration asked for
        q_t: $\in \Rcal^n$ the velocity coordinates of these nodes; zero in the reference configuration
        parameters: $\in \Rcal^{n_p}$ the parameters of the marker, see parameters; empty if not given
    Returns:
        $\in \Rcal^{3}$ the global position of the marker
    """

def MarkerBodyUser_matrixUserFunction(mbs: MainSystem, t: Real, itemNumber: Index, qRef: Vector, qTotal: Vector, q_t: Vector,
                                      parameters: Vector) -> MatrixContainer:
    r"""A user function of the marker that returns a matrix: the position Jacobian $\Jm_{pos} = \partial \vv / \partial \dot\qv$ (3 x n), the rotation matrix (3 x 3) or the rotation Jacobian $\Jm_{rot} = \partial \LU{0}{\tomega} / \partial \dot\qv$ (3 x n, global angular velocity).

    Args:
        mbs: provides MainSystem mbs to which the marker belongs
        t: time of the configuration asked for
        itemNumber: integer number of the marker in mbs
        qRef: $\in \Rcal^n$ the reference coordinates of the nodes of the bodies, body by body in the order of bodyNumbers and of the nodes of each body
        qTotal: $\in \Rcal^n$ the total coordinates of these nodes - reference plus displacement coordinates - of the configuration asked for
        q_t: $\in \Rcal^n$ the velocity coordinates of these nodes; zero in the reference configuration
        parameters: $\in \Rcal^{n_p}$ the parameters of the marker, see parameters; empty if not given
    Returns:
        the matrix, as numpy array or list of lists
    """

definitions.append(ItemDefinition(
    className='MarkerBodyUser',
    addIncludesC=r"""class MainSystem; //AUTO; for std::function / userFunction; avoid including MainSystem.h
""",
    addProtectedC=r"""    //! the coordinates of the nodes of the bodies, body by body: reference, total and velocity coordinates of a configuration
    void GatherCoordinates(const CSystemData& cSystemData, ConfigurationType configuration, Vector& qRef, Vector& q, Vector& q_t) const;
    //! the number of the marker in the system, for the user functions
    Index GetMarkerNumber(const CSystemData& cSystemData) const;
    //! a matrix user function, its size checked
    template<class TUserFunction>
    void EvaluateMatrixUserFunction(const CSystemData& cSystemData, const TUserFunction& function, const char* name, Index rows, Index columns,
        Matrix& value, Real t, const Vector& qRef, const Vector& coordinates, const Vector& coordinates_t) const;
""",
    cParentClass=ParentClassCMarker,
    overallDescription=r"""A marker on any number of bodies whose position, and with providedMarkerType Position | Orientation its rotation, are computed by Python user functions from the coordinates of the nodes of these bodies, e.g. a point between several bodies or nodes, or a point of a mesh. Loads, connectors, joints and sensors use it as a position or rigid marker; a connector or joint on it needs its Jacobian functions.""",
    classType=ClassTypeMarker,
    miniExample=r"""    #a marker at the midpoint of two mass points, held by a spring to the ground
    nA = mbs.AddNode(NodePoint(referenceCoordinates=[-0.5,0,0], initialCoordinates=[0,0.1,0]))
    nB = mbs.AddNode(NodePoint(referenceCoordinates=[0.5,0,0], initialCoordinates=[0,0.1,0]))
    bA = mbs.AddObject(MassPoint(nodeNumber=nA, mass=1))
    bB = mbs.AddObject(MassPoint(nodeNumber=nB, mass=1))
    def UFposition(mbs, t, itemNumber, qRef, qTotal, q_t, parameters):
        return 0.5*(qTotal[0:3] + qTotal[3:6])
    def UFpositionJacobian(mbs, t, itemNumber, qRef, qTotal, q_t, parameters):
        return 0.5*np.hstack((np.eye(3), np.eye(3)))
    mMid = mbs.AddMarker(MarkerBodyUser(bodyNumbers=[bA, bB], positionUserFunction=UFposition,
                                        positionJacobianUserFunction=UFpositionJacobian))
    mGround = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oGround))
    k = 100
    mbs.AddObject(CartesianSpringDamper(markerNumbers=[mGround, mMid], stiffness=[k,k,k]))

    mbs.Assemble()
    mbs.SolveDynamic()

    #the midpoint oscillates with omega = sqrt(k/(2 m)), from 0.1: 0.1*cos(omega) at t=1
    exu.sys['testResult'] = mbs.GetMarkerOutput(mMid, exu.OutputVariableType.Position)[1]
    """,
    miniExamplePerformanceTest={'numberOfSteps': 1000},
    detailedDescription=r"""    #### Coordinates and user functions

    The marker acts on the coordinates of the nodes of its bodies, body by body in the order of `bodyNumbers`, and for
    each body in the order of its nodes - $\qv \in \Rcal^n$, as a connector on the marker gets them. The user
    functions get the reference coordinates `qRef`, the total coordinates `qTotal` (reference plus displacement), the
    velocities `q_t` and the `parameters`, as those of NodeUser and ObjectUserBody do.

    | user function | gives | needed for |
    |---|---|---|
    | `positionUserFunction` | $\LU{0}{\pv}(\qv)$ | always |
    | `positionJacobianUserFunction` | $\Jm_{pos} = \partial \LU{0}{\pv} / \partial \qv \in \Rcal^{3 \times n}$ | the velocity, forces; required at Assemble if a connector or joint is on the marker |
    | `rotationMatrixUserFunction` | $\LU{0m}{\Rot}(\qv)$ | providedMarkerType Position \| Orientation: joints, torques |
    | `rotationJacobianUserFunction` | $\Jm_{rot} = \partial \LU{0}{\tomega} / \partial \dot\qv \in \Rcal^{3 \times n}$ | the angular velocity, torques; required at Assemble if a connector or joint on the marker requests the orientation |

    The velocity is $\Jm_{pos} \dot \qv$, the angular velocity $\Jm_{rot} \dot \qv$. A force $\fv$ on the marker gives
    the generalized forces $\Jm_{pos}\tp \fv$, a torque $\Jm_{rot}\tp \mv$.

    #### Marker type

    `providedMarkerType` says what the marker provides, besides Body and Object: `exu.MarkerType.Position`, the
    default, or `exu.MarkerType.Position | exu.MarkerType.Orientation` for a rigid marker. Position | Orientation needs
    the rotationMatrixUserFunction, and a rotation function given with Position alone is refused at Assemble; a joint
    or a torque on a marker of type Position is refused as on any position marker. The user functions
    are called serially, in the main thread; the marker and what depends on it are drawn in the main thread. What
    needs a Jacobian function that is not given raises, the Jacobians are not approximated; the Jacobians of
    connectors on the marker are computed numerically.
    """,
    mainParentClass=MainParentClassMainMarker,
    visuParentClass=VisuParentClassVisualizationMarker,
    members=[
        ItemParameter(type=TString, destination=DestMain, fromParent=True,
            pythonName='name',
            defaultValue=NoDefaultValue,
            description=r"marker's unique name"),
        ItemParameter(type=TArrayIndex(ItemObject), destination=DestComp+DestParam,
            pythonName='bodyNumbers',
            defaultValue='ArrayIndex()',
            description=r"""$[b_0,\,b_1,\,\ldots]\tp$the bodies whose coordinates the user functions get, at least one"""),
        ItemParameter(type=TMarkerType, destination=DestComp+DestParam,
            pythonName='providedMarkerType',
            defaultValue='Marker::Position',
            description=r"""what the marker provides besides Body and Object: exu.MarkerType.Position, or exu.MarkerType.Position | exu.MarkerType.Orientation with the rotationMatrixUserFunction"""),
        ItemParameter(type=TNumpyVector, destination=DestComp+DestParam,
            pythonName='parameters',
            defaultValue='Vector()',
            description=r"""$\pv_{par} \in \Rcal^{n_p}$the parameters of the marker, of any length, passed to the user functions; see exudyn.advancedUtilities.ParameterLayout"""),
        ItemParameter(destination=DestComp+DestParam,
            pythonName='positionUserFunction',
            defaultValue=0,
            description=r"""$\LU{0}{\pv}(\qv)$A Python user function which computes the global position of the marker; it must be given""",
            userFunction=MarkerBodyUser_positionUserFunction),
        ItemParameter(destination=DestComp+DestParam,
            pythonName='positionJacobianUserFunction',
            defaultValue=0,
            description=r"""$\Jm_{pos}(\qv) \in \Rcal^{3\times n}$A Python user function which computes the position Jacobian; required if a connector or joint is on the marker, else when it is needed""",
            userFunction=MarkerBodyUser_matrixUserFunction),
        ItemParameter(destination=DestComp+DestParam,
            pythonName='rotationMatrixUserFunction',
            defaultValue=0,
            description=r"""$\LU{0m}{\Rot}(\qv) \in \Rcal^{3\times 3}$A Python user function which computes the rotation matrix of the marker; given exactly for providedMarkerType Position | Orientation""",
            userFunction=MarkerBodyUser_matrixUserFunction),
        ItemParameter(destination=DestComp+DestParam,
            pythonName='rotationJacobianUserFunction',
            defaultValue=0,
            description=r"""$\Jm_{rot}(\qv) \in \Rcal^{3\times n}$A Python user function which computes the rotation Jacobian (of the global angular velocity); required if a connector or joint on the marker requests the orientation, else when it is needed""",
            userFunction=MarkerBodyUser_matrixUserFunction),
        ItemFunctionDef('GetObjectNumber',
            implementation='return parameters.bodyNumbers[localIndex];'),
        ItemFunctionDef('SetObjectNumber',
            args='Index objectNumber, Index localIndex = 0',
            implementation='parameters.bodyNumbers[localIndex] = objectNumber;'),
        ItemFunctionDef('GetNumberOfObjects',
            implementation='return parameters.bodyNumbers.NumberOfItems();'),
        ItemTypes('Marker', ['Body', 'Object', 'Position', 'Orientation'],
            description=r'Body and Object, and what providedMarkerType gives: Position, or Position and Orientation',
            implementation='return (Marker::Type)(Marker::Body + Marker::Object + parameters.providedMarkerType);'),
        ItemFunctionDef('GetDimension',
            implementation='return 3;'),
        ItemFunctionDef('GetPosition'),
        ItemFunctionDef('GetVelocity'),
        ItemFunctionDef('GetRotationMatrix'),
        ItemFunctionDef('GetAngularVelocity'),
        ItemFunctionDef('GetAngularVelocityLocal'),
        ItemFunctionDef('ComputeMarkerData'),
        ItemFunction(type=TBool, destination=DestComp, cFlags=CFConst,
            pythonName='AccessFunctionsCallUserFunctions', implementation='return true;',
            description=r'the marker and what depends on it are drawn in the main thread (#3003)'),
        ItemFunction(type='const char*', destination=DestMain, cFlags=CFConst,
            pythonName='GetTypeName',
            implementation='return "BodyUser";',
            description=r"Get type name of marker (without keyword 'Marker'...!); could also be realized via a string -> type conversion?"),
        ItemFunctionDef('CheckPreAssembleConsistency'),
        ItemFunction(type=Tvoid, destination=DestComp, cFlags=CFConst, isVirtual=False,
            pythonName='EvaluatePosition',
            args='const CSystemData& cSystemData, Vector3D& position, Real t, const Vector& qRef, const Vector& coordinates, const Vector& coordinates_t',
            description=r'call of positionUserFunction; implemented in evaluateUserFunctions.cpp'),
        ItemFunction(type=Tvoid, destination=DestComp, cFlags=CFConst, isVirtual=False,
            pythonName='EvaluatePositionJacobian',
            args='const CSystemData& cSystemData, Matrix& value, Real t, const Vector& qRef, const Vector& coordinates, const Vector& coordinates_t',
            description=r'call of positionJacobianUserFunction, which raises if it is not given; implemented in evaluateUserFunctions.cpp'),
        ItemFunction(type=Tvoid, destination=DestComp, cFlags=CFConst, isVirtual=False,
            pythonName='EvaluateRotationMatrix',
            args='const CSystemData& cSystemData, Matrix3D& value, Real t, const Vector& qRef, const Vector& coordinates, const Vector& coordinates_t',
            description=r'call of rotationMatrixUserFunction; implemented in evaluateUserFunctions.cpp'),
        ItemFunction(type=Tvoid, destination=DestComp, cFlags=CFConst, isVirtual=False,
            pythonName='EvaluateRotationJacobian',
            args='const CSystemData& cSystemData, Matrix& value, Real t, const Vector& qRef, const Vector& coordinates, const Vector& coordinates_t',
            description=r'call of rotationJacobianUserFunction, which raises if it is not given; implemented in evaluateUserFunctions.cpp'),
        ItemParameter(type=TBool, destination=DestVisu, fromParent=True,
            pythonName='show',
            defaultValue=True,
            description=r'set true, if item is shown in visualization and false if it is not shown'),
        ItemFunctionDef('UpdateGraphics'),
        ],
    ))
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   MarkerNodeUser   ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

def MarkerNodeUser_coordinateUserFunction(mbs: MainSystem, t: Real, itemNumber: Index, qRef: Vector, qTotal: Vector, q_t: Vector,
                                          parameters: Vector) -> Real:
    r"""A user function, which computes the coordinate of the marker from the coordinates of its nodes.

    Args:
        mbs: provides MainSystem mbs to which the marker belongs
        t: time of the configuration asked for
        itemNumber: integer number of the marker in mbs
        qRef: $\in \Rcal^n$ the reference coordinates of the nodes, in the order of nodeNumbers
        qTotal: $\in \Rcal^n$ the total coordinates of these nodes - reference plus displacement coordinates - of the configuration asked for
        q_t: $\in \Rcal^n$ the velocity coordinates of these nodes; zero in the reference configuration
        parameters: $\in \Rcal^{n_p}$ the parameters of the marker, see parameters; empty if not given
    Returns:
        the coordinate of the marker, a scalar
    """

def MarkerNodeUser_coordinateJacobianUserFunction(mbs: MainSystem, t: Real, itemNumber: Index, qRef: Vector, qTotal: Vector, q_t: Vector,
                                                  parameters: Vector) -> Vector:
    r"""A user function, which computes the Jacobian of the coordinate of the marker, $\partial c / \partial \qv$.

    Args:
        mbs: provides MainSystem mbs to which the marker belongs
        t: time of the configuration asked for
        itemNumber: integer number of the marker in mbs
        qRef: $\in \Rcal^n$ the reference coordinates of the nodes, in the order of nodeNumbers
        qTotal: $\in \Rcal^n$ the total coordinates of these nodes - reference plus displacement coordinates - of the configuration asked for
        q_t: $\in \Rcal^n$ the velocity coordinates of these nodes; zero in the reference configuration
        parameters: $\in \Rcal^{n_p}$ the parameters of the marker, see parameters; empty if not given
    Returns:
        $\in \Rcal^n$ the derivative of the coordinate by each coordinate of the nodes
    """

definitions.append(ItemDefinition(
    className='MarkerNodeUser',
    drawing=r'The item draws nothing.',
    addIncludesC=r"""class MainSystem; //AUTO; for std::function / userFunction; avoid including MainSystem.h
""",
    addProtectedC=r"""    //! the coordinates of the nodes, node by node: reference, total and velocity coordinates of a configuration
    void GatherCoordinates(const CSystemData& cSystemData, ConfigurationType configuration, Vector& qRef, Vector& q, Vector& q_t) const;
    //! the number of the marker in the system, for the user functions
    Index GetMarkerNumber(const CSystemData& cSystemData) const;
""",
    cParentClass=ParentClassCMarker,
    overallDescription=r"""A coordinate marker on any number of nodes whose value is computed by a Python user function from the coordinates of these nodes, e.g. the distance of two points, the sum of two coordinates or an angle; CoordinateConstraint, CoordinateSpringDamper and LoadCoordinate use it as they use MarkerNodeCoordinate.""",
    classType=ClassTypeMarker,
    miniExample=r"""    #two mass points on x, coupled by a constraint on the sum of their coordinates
    nA = mbs.AddNode(NodePoint(referenceCoordinates=[0,0,0], initialVelocities=[0.5,0,0]))
    nB = mbs.AddNode(NodePoint(referenceCoordinates=[1,0,0], initialVelocities=[-0.5,0,0]))
    mbs.AddObject(MassPoint(nodeNumber=nA, mass=1))
    mbs.AddObject(MassPoint(nodeNumber=nB, mass=1))
    def UFsum(mbs, t, itemNumber, qRef, qTotal, q_t, parameters):
        return (qTotal[0]-qRef[0]) + (qTotal[3]-qRef[3]) #the sum of the x-displacements
    def UFsumJacobian(mbs, t, itemNumber, qRef, qTotal, q_t, parameters):
        return [1,0,0, 1,0,0]
    mSum = mbs.AddMarker(MarkerNodeUser(nodeNumbers=[nA, nB], coordinateUserFunction=UFsum,
                                        coordinateJacobianUserFunction=UFsumJacobian))
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mSum]))

    mbs.Assemble()
    mbs.SolveDynamic()

    #the constraint keeps the sum zero: the nodes keep their opposite velocities, B is at -0.5 at t=1
    exu.sys['testResult'] = mbs.GetNodeOutput(nB, exu.OutputVariableType.Displacement)[0]
    """,
    miniExamplePerformanceTest={'numberOfSteps': 1000},
    detailedDescription=r"""    #### Coordinates and user functions

    The marker acts on the ODE2 coordinates of its nodes, node by node in the order of `nodeNumbers` -
    $\qv \in \Rcal^n$; a ground node has none. The user functions get the reference coordinates `qRef`, the total
    coordinates `qTotal` (reference plus displacement), the velocities `q_t` and the `parameters`, as those of
    MarkerBodyUser do.

    | user function | gives | needed for |
    |---|---|---|
    | `coordinateUserFunction` | $c(\qv)$ | always |
    | `coordinateJacobianUserFunction` | $\Jm = \partial c / \partial \qv \in \Rcal^{n}$ | the velocity of the coordinate, forces and constraints: always but for sensors of the value alone |

    The velocity of the coordinate is $\dot c = \Jm \dot \qv$; a force $f$ on the marker - of a CoordinateSpringDamper,
    a LoadCoordinate or the multiplier of a CoordinateConstraint - gives the generalized forces $\Jm\tp f$.

    #### Restrictions

    The nodes must have ODE2 coordinates or be ground nodes. The user functions are called serially, in the main
    thread. The derivative of $\Jm$ is not given: the Jacobian of a CoordinateSpringDamper on the marker is computed
    numerically, and that of a CoordinateConstraint leaves out the term of $\partial \Jm / \partial \qv$ times the
    multiplier, so that Newton converges more slowly for a nonlinear $c(\qv)$.
    """,
    mainParentClass=MainParentClassMainMarker,
    visuParentClass=VisuParentClassVisualizationMarker,
    members=[
        ItemParameter(type=TString, destination=DestMain, fromParent=True,
            pythonName='name',
            defaultValue=NoDefaultValue,
            description=r"marker's unique name"),
        ItemParameter(type=TArrayIndex(ItemNode), destination=DestComp+DestParam,
            pythonName='nodeNumbers',
            defaultValue='ArrayIndex()',
            description=r"""$[n_0,\,n_1,\,\ldots]\tp$the nodes whose coordinates the user functions get, at least one"""),
        ItemParameter(type=TNumpyVector, destination=DestComp+DestParam,
            pythonName='parameters',
            defaultValue='Vector()',
            description=r"""$\pv_{par} \in \Rcal^{n_p}$the parameters of the marker, of any length, passed to the user functions; see exudyn.advancedUtilities.ParameterLayout"""),
        ItemParameter(destination=DestComp+DestParam,
            pythonName='coordinateUserFunction',
            defaultValue=0,
            description=r"""$c(\qv)$A Python user function which computes the coordinate of the marker; it must be given""",
            userFunction=MarkerNodeUser_coordinateUserFunction),
        ItemParameter(destination=DestComp+DestParam,
            pythonName='coordinateJacobianUserFunction',
            defaultValue=0,
            description=r"""$\Jm(\qv) \in \Rcal^{n}$A Python user function which computes the Jacobian of the coordinate; required if a connector or load is on the marker""",
            userFunction=MarkerNodeUser_coordinateJacobianUserFunction),
        ItemFunctionDef('GetNodeNumber',
            implementation='return parameters.nodeNumbers[localIndex];'),
        ItemFunctionDef('SetNodeNumber',
            implementation='parameters.nodeNumbers[localIndex] = nodeNumber;'),
        ItemFunctionDef('GetNumberOfNodes',
            implementation='return parameters.nodeNumbers.NumberOfItems();'),
        ItemTypes('Marker', ['Node', 'Coordinate'],
            description=r'a coordinate marker on nodes; without JacobianDerivativeAvailable, so that connectors on it differentiate numerically'),
        ItemFunctionDef('GetDimension',
            implementation='return 1;'),
        ItemFunctionDef('ComputeMarkerData'),
        ItemFunction(type=TBool, destination=DestComp, cFlags=CFConst,
            pythonName='AccessFunctionsCallUserFunctions', implementation='return true;',
            description=r'the marker and what depends on it are drawn in the main thread (#3003)'),
        ItemFunction(type='const char*', destination=DestMain, cFlags=CFConst,
            pythonName='GetTypeName',
            implementation='return "NodeUser";',
            description=r"Get type name of marker (without keyword 'Marker'...!); could also be realized via a string -> type conversion?"),
        ItemFunctionDef('CheckPreAssembleConsistency'),
        ItemFunction(type='Real', destination=DestComp, cFlags=CFConst, isVirtual=False,
            pythonName='EvaluateCoordinate',
            args='const CSystemData& cSystemData, Real t, const Vector& qRef, const Vector& coordinates, const Vector& coordinates_t',
            description=r'call of coordinateUserFunction; implemented in evaluateUserFunctions.cpp'),
        ItemFunction(type=Tvoid, destination=DestComp, cFlags=CFConst, isVirtual=False,
            pythonName='EvaluateCoordinateJacobian',
            args='const CSystemData& cSystemData, Vector& value, Real t, const Vector& qRef, const Vector& coordinates, const Vector& coordinates_t',
            description=r'call of coordinateJacobianUserFunction, which raises if it is not given; implemented in evaluateUserFunctions.cpp'),
        ItemParameter(type=TBool, destination=DestVisu, fromParent=True,
            pythonName='show',
            defaultValue=True,
            description=r'set true, if item is shown in visualization and false if it is not shown; the marker has no position and draws nothing'),
        ItemFunctionDef('UpdateGraphics',
            implementation=';'),
        ],
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   MarkerRigidCurve   ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
definitions.append(ItemDefinition(
    className='MarkerRigidCurve',
    cParentClass=ParentClassCMarker,
    overallDescription=r"""A curve in 3D on a rigid marker: the curve, of polynomial and screw segments as exudyn.cUtilities.Curve and the functions of exudyn.curves give it, is fixed in the frame of the marker markerNumber - a rigid body, a rigid node, a link of an ObjectKinematicTree, the frame of a superelement - and moves with it; on a planar body (ObjectRigidBody2D, NodeRigidBody2D) the curve lies in the plane z = 0 of the marker. The marker is evaluated at a curve parameter s and a segment, which its user gives: the position, the frame of the tangent and the director, their derivatives by s, the velocities and the Jacobians, all from the marker underneath. It has no position of its own for connectors and loads of a point; its users are the joints and contacts on curves. From Python, mbs.GetMarkerCurveOutput evaluates it.""",
    classType=ClassTypeMarker,
    miniExample=r"""    #a circle of radius 0.5 in the frame of a rigid body, which is turned by 90 degrees about z
    import exudyn.curves as curves
    body = mbs.CreateRigidBody(inertia=InertiaSphere(mass=1, radius=0.1), referencePosition=[1, 0, 0],
                               referenceRotationMatrix=RotationMatrixZ(np.pi/2), gravity=[0, 0, 0])
    mBody = mbs.AddMarker(MarkerBodyRigid(bodyNumber=body))
    segments = curves.CurveMatrix([curves.ArcSegment([0.5, 0, 0], [0, 1, 0], [-1, 0, 0], 0.5, 2*np.pi)])
    mCurve = mbs.AddMarker(MarkerRigidCurve(markerNumber=mBody, segments=segments))

    mbs.Assemble()
    #the point at a quarter of the circle: local [0, 0.5, 0], global [1, 0, 0] + RotationMatrixZ(pi/2) @ [0, 0.5, 0]
    curve = mbs.GetMarkerCurveOutput(mCurve, s=0.25*np.pi)
    exu.sys['testResult'] = curve['position'][0][0] #0.5
    """,
    detailedDescription=r"""    How the curves are built, their frame and continuity, and how the users switch the segments: [](#sec-theory-curves).

    #### The curve on the marker

    With the position $\LU{0}{\pv}_m$, the rotation matrix $\LU{0m}{\Rot}$, the velocity $\LU{0}{\vv}_m$, the
    angular velocity $\LU{0}{\tomega}_m$ and the Jacobians $\LU{0}{\Jm_{pos}}$, $\LU{0}{\Jm_{rot}}$ of the marker
    `markerNumber`, and the curve $\LU{m}{\rv}(s)$ with its frame $\LU{m}{\Rot}_c(s)$ and curvature vector
    $\LU{m}{\tkappa}(s)$ in the marker frame (exudyn.cUtilities.Curve):

    | quantity | as computed |
    |---|---|
    | position and its derivatives by $s$ | $\LU{0}{\pv}_m + \LU{0m}{\Rot}\, \LU{m}{\rv}(s)$, $\LU{0m}{\Rot}\, \LU{m}{\rv}'$, $\LU{0m}{\Rot}\, \LU{m}{\rv}''$, $\LU{0m}{\Rot}\, \LU{m}{\rv}'''$ |
    | frame | $\LU{0m}{\Rot}\, \LU{m}{\Rot}_c(s)$, the columns tangent, normal and binormal |
    | curvature vector and its derivative by $s$ | $\LU{0m}{\Rot}\, \LU{m}{\tkappa}$, $\LU{0m}{\Rot}\, \LU{m}{\tkappa}'$ |
    | velocity at fixed $s$ | $\LU{0}{\vv}_m + \LU{0}{\tomega}_m \times \LU{0m}{\Rot}\, \LU{m}{\rv}$ |
    | angular velocity | $\LU{0}{\tomega}_m$ |
    | position Jacobian at fixed $s$ | $\LU{0}{\Jm_{pos}} - \widetilde{(\LU{0m}{\Rot}\, \LU{m}{\rv})}\, \LU{0}{\Jm_{rot}}$ |
    | its derivative by $s$ | $-\widetilde{(\LU{0m}{\Rot}\, \LU{m}{\rv}')}\, \LU{0}{\Jm_{rot}}$ |
    | rotation Jacobian | $\LU{0}{\Jm_{rot}}$ |

    A user that moves along the curve with $\dot s$ adds $\LU{0m}{\Rot}\, \LU{m}{\rv}' \dot s$ to the velocity. The
    marker evaluates the segment it is given, also beyond the ends of the segment; the user keeps the segment and
    switches it after a step, never inside the Newton iterations. The marker underneath must provide position and
    orientation and must not be a curve marker; this is checked at Assemble. A connector on the curve marker, as
    ObjectJointCurve, has the coordinates of the marker underneath, and its marker data are those of that marker. The
    curve is drawn with pointsPerSegment points per segment.
    """,
    mainParentClass=MainParentClassMainMarker,
    visuParentClass=VisuParentClassVisualizationMarker,
    addIncludesC='#include "Linalg/GeometryCurve.h" //the curve of the marker\n',
    members=[
        ItemParameter(type=TString, destination=DestMain, fromParent=True,
            pythonName='name',
            defaultValue=NoDefaultValue,
            description=r"marker's unique name"),
        ItemParameter(type=TIndex(ItemMarker), destination=DestComp+DestParam,
            pythonName='markerNumber',
            defaultValue=DVInvalidIndex,
            description=r'the rigid marker (position and orientation) whose frame carries the curve'),
        ItemParameter(type=TNumpyMatrix, destination=DestComp+DestParam,
            pythonName='segments',
            defaultValue='Matrix()',
            description=r"""the segments of the curve in the frame of the marker markerNumber, one row per segment, as exudyn.cUtilities.Curve takes them and the functions of exudyn.curves write them"""),
        ItemParameter(type=TCurve, destination=DestComp, cFlags=CFMutable+CFNoInterface,
            pythonName='curve',
            defaultValue=CppValue('EGeometry::Curve()', 'None', 'None (built at Assemble)'),
            description=r'the curve of the segments, built when the parameters change'),
        ItemFunctionDef('CheckPreAssembleConsistency'),
        ItemFunctionDef('ParametersHaveChanged'),
        ItemFunctionDef('AssembleCoordinates'),
        ItemFunctionDef('ComputeCurveData'),
        ItemFunctionDef('FindCurveSegment',
            implementation='return curve.FindSegment(s);'),
        ItemFunctionDef('SwitchCurveSegment',
            implementation='return curve.SwitchSegment(segment, s, hysteresis, jumps);'),
        ItemFunctionDef('GetCarrierMarkerNumber',
            implementation='return parameters.markerNumber;'),
        ItemFunctionDef('GetCurveRange',
            implementation='sStart = curve.SegmentStart(0); sEnd = curve.Length(); numberOfSegments = curve.NumberOfSegments(); periodic = false;'),
        ItemFunctionDef('GetCurveSegmentRange',
            implementation='sStart = curve.SegmentStart(segment); sEnd = (segment + 1 < curve.NumberOfSegments()) ? curve.SegmentStart(segment + 1) : curve.Length();'),
        ItemFunctionDef('GetCurveODE2Coordinates'),
        ItemFunctionDef('ComputeMarkerData'),
        ItemTypes('Marker', ['Curve'],
            description=r'return marker type'),
        ItemFunctionDef('GetDimension',
            implementation='return 3;'),
        ItemFunction(type='const char*', destination=DestMain, cFlags=CFConst,
            pythonName='GetTypeName',
            implementation='return "RigidCurve";',
            description=r"Get type name of marker (without keyword 'Marker'...!); could also be realized via a string -> type conversion?"),
        ItemParameter(type=TBool, destination=DestVisu, fromParent=True,
            pythonName='show',
            defaultValue=True,
            description=r'set true, if item is shown in visualization and false if it is not shown'),
        ItemParameter(type=TIndex(greaterThan=0), destination=DestVisu,
            pythonName='pointsPerSegment',
            defaultValue=16,
            description=r'the number of points per segment of the drawn curve'),
        ItemParameter(type=TFloat4, destination=DestVisu,
            pythonName='color',
            defaultValue=DVDefaultColor,
            description=r'RGBA color of the curve; R=-1.f means, that the default color of the markers is used'),
        ItemFunctionDef('UpdateGraphics'),
        ],
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   MarkerRigidSurface   ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
definitions.append(ItemDefinition(
    className='MarkerRigidSurface',
    cParentClass=ParentClassCMarker,
    drawing=r'The point of the marker underneath, of the size `markers.defaultSize`; the contact items draw the surface with `contact.show.surfaces`.',
    drawingSettings=['markers.defaultSize', 'markers.drawSimplified', 'markers.showNumbers'],
    overallDescription=r"""A surface in 3D on a rigid marker: the surface, of patches - planes, parts of cylinders, spheres and ellipsoids, Bezier patches, the smooth triangles of a mesh - as exudyn.cUtilities.Surface and the functions of exudyn.surfaces give it, is fixed in the frame of the marker markerNumber - a rigid body, a rigid node, a link of an ObjectKinematicTree, the frame of a superelement - and moves with it. The marker is evaluated at the parameters (u, v) of a patch, which its user gives: the position, its derivatives, the unit normal and its derivatives, the velocities and the Jacobians, all from the marker underneath. It has no position of its own for connectors and loads of a point; its users are the contacts on surfaces. From Python, mbs.GetMarkerSurfaceOutput evaluates it.""",
    classType=ClassTypeMarker,
    miniExample=r"""    #a sphere of radius 0.5 in the frame of a rigid body at [1, 0, 0]; its poles turned to the x-axis
    import exudyn.surfaces as surfaces
    body = mbs.CreateRigidBody(inertia=InertiaSphere(mass=1, radius=0.5), referencePosition=[1, 0, 0], gravity=[0, 0, 0])
    mBody = mbs.AddMarker(MarkerBodyRigid(bodyNumber=body))
    patches = surfaces.SurfaceMatrix([surfaces.SpherePatch([0, 0, 0], 0.5, rotationMatrix=RotationMatrixY(np.pi/2))])
    mSurface = mbs.AddMarker(MarkerRigidSurface(markerNumber=mBody, patches=patches))

    mbs.Assemble()
    #the point at the longitude pi and the latitude 0 of the sphere: local [0, 0, 0.5], global [1, 0, 0.5]
    surface = mbs.GetMarkerSurfaceOutput(mSurface, patch=0, u=0.5, v=0.5)
    exu.sys['testResult'] = surface['position'][2] + surface['normal'][2] #1.5
    """,
    detailedDescription=r"""    How the patches are given, their normals and the closest point: [](#sec-theory-surfaces).

    #### The surface on the marker

    With the position $\LU{0}{\pv}_m$, the rotation matrix $\LU{0m}{\Rot}$, the velocity $\LU{0}{\vv}_m$, the
    angular velocity $\LU{0}{\tomega}_m$ and the Jacobians $\LU{0}{\Jm_{pos}}$, $\LU{0}{\Jm_{rot}}$ of the marker
    `markerNumber`, and a patch $\LU{m}{\rv}(u, v)$ with its unit normal $\LU{m}{\nv}(u, v)$ in the marker frame
    (exudyn.cUtilities.Surface):

    | quantity | as computed |
    |---|---|
    | position | $\LU{0}{\pv}_m + \LU{0m}{\Rot}\, \LU{m}{\rv}(u, v)$ |
    | its derivatives by $u$ and $v$, to the second order | $\LU{0m}{\Rot}\, \LU{m}{\rv}_{,u}$, ..., $\LU{0m}{\Rot}\, \LU{m}{\rv}_{,vv}$ |
    | normal and its derivatives | $\LU{0m}{\Rot}\, \LU{m}{\nv}$, $\LU{0m}{\Rot}\, \LU{m}{\nv}_{,u}$, $\LU{0m}{\Rot}\, \LU{m}{\nv}_{,v}$ |
    | velocity at fixed $(u, v)$ | $\LU{0}{\vv}_m + \LU{0}{\tomega}_m \times \LU{0m}{\Rot}\, \LU{m}{\rv}$ |
    | angular velocity | $\LU{0}{\tomega}_m$ |
    | position Jacobian at fixed $(u, v)$ | $\LU{0}{\Jm_{pos}} - \widetilde{(\LU{0m}{\Rot}\, \LU{m}{\rv})}\, \LU{0}{\Jm_{rot}}$ |
    | rotation Jacobian | $\LU{0}{\Jm_{rot}}$ |

    The closest point of a global point is found in the marker frame, on the patch of the user started at its last
    $(u, v)$, or over the patches whose boxes are in reach. The marker underneath must provide position and orientation
    and must not be a curve or surface marker; this is checked at Assemble. A connector on the surface marker has the
    coordinates of the marker underneath, and its marker data are those of that marker.
    """,
    mainParentClass=MainParentClassMainMarker,
    visuParentClass=VisuParentClassVisualizationMarker,
    addIncludesC='#include "Linalg/GeometrySurface.h" //the surface of the marker\n',
    members=[
        ItemParameter(type=TString, destination=DestMain, fromParent=True,
            pythonName='name',
            defaultValue=NoDefaultValue,
            description=r"marker's unique name"),
        ItemParameter(type=TIndex(ItemMarker), destination=DestComp+DestParam,
            pythonName='markerNumber',
            defaultValue=DVInvalidIndex,
            description=r'the rigid marker (position and orientation) whose frame carries the surface'),
        ItemParameter(type=TNumpyMatrix, destination=DestComp+DestParam,
            pythonName='patches',
            defaultValue='Matrix()',
            description=r"""the patches of the surface in the frame of the marker markerNumber, one row per patch, as exudyn.cUtilities.Surface takes them and the functions of exudyn.surfaces write them"""),
        ItemParameter(type=TBool, destination=DestComp+DestParam,
            pythonName='twoSided',
            defaultValue=False,
            description=r'False: the surface is the boundary of a body on the side against its normal, a point behind it penetrates and is pushed to the side of the normal; True: the surface is the mid-surface of a layer of the thickness, a contact acts on the side where the point is, as for a thin plate, shell or sheet'),
        ItemParameter(type=TReal(minimum=0), destination=DestComp+DestParam,
            pythonName='thickness',
            defaultValue=0.,
            description=r'$t$the thickness of the layer of a two-sided surface, whose mid-surface the patches are; must be > 0 with twoSided = True [SI:m]'),
        ItemParameter(type=TSurface, destination=DestComp, cFlags=CFMutable+CFNoInterface,
            pythonName='surface',
            defaultValue=CppValue('EGeometry::Surface()', 'None', 'None (built at Assemble)'),
            description=r'the surface of the patches, built when the parameters change'),
        ItemFunctionDef('CheckPreAssembleConsistency'),
        ItemFunctionDef('ParametersHaveChanged'),
        ItemFunctionDef('AssembleCoordinates'),
        ItemFunctionDef('ComputeSurfaceData'),
        ItemFunctionDef('ClosestSurfacePoint'),
        ItemFunctionDef('NumberOfSurfacePatches',
            implementation='return surface.NumberOfPatches();'),
        ItemFunctionDef('SurfacePatchNeighbours'),
        ItemFunctionDef('GetCarrierMarkerNumber',
            implementation='return parameters.markerNumber;'),
        ItemFunctionDef('GetSurfaceODE2Coordinates'),
        ItemFunctionDef('ComputeMarkerData'),
        ItemTypes('Marker', ['Surface'],
            description=r'return marker type'),
        ItemFunctionDef('GetDimension',
            implementation='return 3;'),
        ItemFunction(type='const char*', destination=DestMain, cFlags=CFConst,
            pythonName='GetTypeName',
            implementation='return "RigidSurface";',
            description=r"Get type name of marker (without keyword 'Marker'...!); could also be realized via a string -> type conversion?"),
        ItemParameter(type=TBool, destination=DestVisu, fromParent=True,
            pythonName='show',
            defaultValue=True,
            description=r'set true, if item is shown in visualization and false if it is not shown'),
        ItemParameter(type=TFloat4, destination=DestVisu,
            pythonName='color',
            defaultValue=DVDefaultColor,
            description=r'RGBA color of the drawn point of the marker underneath; R=-1.f means, that the default color of the markers is used'),
        ItemFunctionDef('UpdateGraphics'),
        ],
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   MarkerShellSurface   ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
definitions.append(ItemDefinition(
    className='MarkerShellSurface',
    cParentClass=ParentClassCMarker,
    drawing=r'The nodes of its plate elements, of the size `markers.defaultSize`; the contact items draw the surface with `contact.show.surfaces`.',
    drawingSettings=['markers.defaultSize', 'markers.drawSimplified', 'markers.showNumbers'],
    overallDescription=r"""A surface on elements of ObjectANCFThinPlate, a plate or shell: each element is a patch, its midsurface - the shape of the element, cubic and continuous with the tangent across the elements - or a surface parallel to it at a distance along the normal; two-sided by default, so that a contact acts on both faces of the plate, at half its thickness. The marker is evaluated at the parameters (u, v) of a patch, which its user gives: the position, its derivatives, the unit normal and its derivatives, the velocities and the Jacobians, which act on the coordinates of the element of the patch. It has no position of its own for connectors and loads of a point; its users are the contacts on surfaces, which take the coordinates of their patch. From Python, mbs.GetMarkerSurfaceOutput evaluates it.""",
    classType=ClassTypeMarker,
    miniExample=r"""    #a square plate of 2x2 elements in the plane z = 0, of thickness 0.02; the surface two-sided, its faces at z = +-0.01
    from exudyn.shells import ShellMesh
    plate = ShellMesh(vertices=[[0,0,0],[1,0,0],[1,1,0],[0,1,0]], numberOfElementsX=2, numberOfElementsY=2,
                      youngsModulus=2e9, poissonsRatio=0.3, density=1000, thickness=0.02)
    plate.CreateANCFThinPlateElements(mbs)
    mSurface = mbs.AddMarker(MarkerShellSurface(bodyNumbers=plate.elementNumbers))

    mbs.Assemble()
    #the middle of the first element on the midsurface, at [0.25, 0.25, 0], its normal along z
    surface = mbs.GetMarkerSurfaceOutput(mSurface, patch=0, u=0.5, v=0.5)
    exu.sys['testResult'] = surface['position'][0] + surface['position'][2] + surface['normal'][2] #1.25
    """,
    detailedDescription=r"""    How the patches, their normals and the closest point are used by the contacts: [](#sec-theory-surfaces).

    #### The surface of the elements

    Patch $i$ is the element `bodyNumbers[i]` with its local coordinates $\xi = 2u - 1$, $\eta = 2v - 1$. With the
    position $\rv(\xi, \eta) = \Sm(\xi, \eta)\, \qv$ of its midsurface - the shape functions of the element and its
    coordinates, see [](#sec-item-objectancfthinplate) - and the unit normal $\nv = \av / |\av|$ of
    $\av = \rv_{,\xi} \times \rv_{,\eta}$, the surface at the distance $c$ (`offset`) is

    $$
    \rv_S(u, v) = \rv(\xi, \eta) + c\, \nv(\xi, \eta) ,
    $$

    parallel to the midsurface with the same normal: $c = h/2$ is the face on the side of the normal, $c = -h/2$ the
    other one, for the thickness $h$. With twoSided = True (the default) and offset 0 the surface is the midsurface and
    a contact acts on both faces of the plate, at half the thickness - of the element at the point, or of the marker's
    thickness -, on the side where the point is; one-sided (twoSided = False), the surface at the offset acts on the
    side of its normal only. The derivatives of $\rv_S$ by $u$ and $v$ follow from those by $\xi$ and $\eta$;
    its second derivatives are those of the midsurface, which the closest point iteration uses for its Hessian.

    #### Velocities and Jacobians

    | quantity | as computed |
    |---|---|
    | velocity at fixed $(u, v)$ | $\Sm\, \dot\qv + c\, \dot\nv$, with $\dot\nv = (\Im - \nv \nv\tp)\, \dot\av / \vert \av \vert$ |
    | angular velocity | $\nv \times \dot\nv$, the rotation of the normal |
    | position Jacobian | $\Sm + c\, \Jm_n$, with $\Jm_n = \partial \nv / \partial \qv$ |
    | rotation Jacobian | $\tilde\nv\, \Jm_n$ |

    A force at the point $\rv_S + \delta \nv$ - the contact point of a contact - then acts on the coordinates as
    $\Sm + (c + \delta) \Jm_n$, by the position and the rotation Jacobian as for a rigid surface. The coordinates of
    patch $i$ are those of the four nodes of its element; a user takes the coordinates of its patch and updates them
    when it switches the patch.
    """,
    mainParentClass=MainParentClassMainMarker,
    visuParentClass=VisuParentClassVisualizationMarker,
    addIncludesC='#include <vector>\n#include <array>\n',
    addPublicC=r"""    mutable std::vector<std::array<Index, 4>> patchNeighbours;    //!< per element the elements across its edges u = 0 (nodes 0, 3), u = 1 (1, 2), v = 0 (0, 1), v = 1 (2, 3), -1: none; at Assemble
""",
    members=[
        ItemParameter(type=TString, destination=DestMain, fromParent=True,
            pythonName='name',
            defaultValue=NoDefaultValue,
            description=r"marker's unique name"),
        ItemParameter(type=TArrayIndex(ItemObject), destination=DestComp+DestParam,
            pythonName='bodyNumbers',
            defaultValue='ArrayIndex()',
            description=r'the elements of ObjectANCFThinPlate, one patch each, e.g. the elementNumbers of exudyn.shells.ShellMesh'),
        ItemParameter(type=TReal, destination=DestComp+DestParam,
            pythonName='offset',
            defaultValue=0.,
            description=r'$c$the distance of the surface from the midsurface along its normal; 0 for a two-sided surface, whose faces follow from the thickness; for a one-sided surface half the thickness for the face on the side of the normal, its negative for the other face [SI:m]'),
        ItemParameter(type=TBool, destination=DestComp+DestParam,
            pythonName='twoSided',
            defaultValue=True,
            description=r'False: the surface is the boundary of a body on the side against its normal, a point behind it penetrates and is pushed to the side of the normal; True: the surface is the mid-surface of a layer of the thickness, a contact acts on the side where the point is, as for a thin plate, shell or sheet'),
        ItemParameter(type=TReal(minimum=0), destination=DestComp+DestParam,
            pythonName='thickness',
            defaultValue=0.,
            description=r'$t$the thickness of the layer of the two-sided surface; 0: the thickness of the elements at the point, ObjectANCFThinPlate thickness [SI:m]'),
        ItemFunctionDef('CheckPreAssembleConsistency'),
        ItemFunctionDef('ComputeSurfaceData'),
        ItemFunctionDef('ClosestSurfacePoint'),
        ItemFunctionDef('NumberOfSurfacePatches',
            implementation='return parameters.bodyNumbers.NumberOfItems();'),
        ItemFunctionDef('GetSurfaceODE2Coordinates'),
        ItemFunctionDef('SurfaceCoordinatesDependOnPatch',
            implementation='return parameters.bodyNumbers.NumberOfItems() > 1;'),
        ItemFunctionDef('SurfacePatchNeighbours',
            implementation='for (Index k = 0; k < 4; k++) { neighbours[k] = (patch < (Index)patchNeighbours.size()) ? patchNeighbours[patch][k] : -1; }'),
        ItemFunctionDef('AssembleCoordinates'),
        ItemFunctionDef('ComputeMarkerData'),
        ItemTypes('Marker', ['Surface'],
            description=r'return marker type'),
        ItemFunctionDef('GetDimension',
            implementation='return 3;'),
        ItemFunction(type='const char*', destination=DestMain, cFlags=CFConst,
            pythonName='GetTypeName',
            implementation='return "ShellSurface";',
            description=r"Get type name of marker (without keyword 'Marker'...!); could also be realized via a string -> type conversion?"),
        ItemParameter(type=TBool, destination=DestVisu, fromParent=True,
            pythonName='show',
            defaultValue=True,
            description=r'set true, if item is shown in visualization and false if it is not shown'),
        ItemParameter(type=TFloat4, destination=DestVisu,
            pythonName='color',
            defaultValue=DVDefaultColor,
            description=r'RGBA color of the drawn nodes of the plate elements; R=-1.f means, that the default color of the markers is used'),
        ItemFunctionDef('UpdateGraphics'),
        ],
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   MarkerSuperElementSurface   +++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
definitions.append(ItemDefinition(
    className='MarkerSuperElementSurface',
    cParentClass=ParentClassCMarker,
    drawing=r'The mesh nodes of its faces, deformed with `bodies.deformationScaleFactor`, of the size `markers.defaultSize`; the contact items draw the surface with `contact.show.surfaces`.',
    drawingSettings=['bodies.deformationScaleFactor', 'markers.defaultSize', 'markers.drawSimplified', 'markers.showNumbers'],
    overallDescription=r"""A surface of triangles on the mesh nodes of a superelement (ObjectSolidFEM, ObjectFFRFreducedOrder, ObjectFFRF, ObjectGenericODE2): each triangle is a patch, flat between 3 mesh nodes or curved between 6 - the faces of the tetrahedra (Tet4, Tet10), continuous across their edges -, or with patchType = 1 a smooth triangle over its corners, tangent plane continuous across the edges, which deforms with the body; faces of 4 or 8 mesh nodes, the quadrilaterals of the hexahedra, wedges and pyramids, give the faces of LoadSurfacePressure only, no patches for the contacts. The marker is evaluated at the parameters (u, v) of a patch, which its user gives: the position, its derivatives, the unit normal and its derivatives, the velocities and the Jacobians, on the coordinates of the mesh nodes the triangle depends on where the mesh nodes are nodes (ObjectSolidFEM, ObjectGenericODE2), else on all coordinates of the superelement. It has no position of its own for connectors and loads of a point; its users are the contacts on surfaces and LoadSurfacePressure, a pressure on its faces. From Python, mbs.GetMarkerSurfaceOutput evaluates it.""",
    classType=ClassTypeMarker,
    miniExample=r"""    #the surface of a cube of tetrahedra (ObjectSolidFEM), its triangles outward
    from exudyn.FEM import FEMmodel
    from exudyn.FEM.nonlinear import CreateSolidFEM
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[1, 1, 1], divisions=[2, 2, 2])
    fem.VolumeToSurfaceElements()
    [body, meshNodes] = CreateSolidFEM(mbs, fem, mbs.AddMaterial(MaterialSolidBasic(density=1000, youngsModulus=1e7, poissonsRatio=0.3)))
    mSurface = mbs.AddMarker(MarkerSuperElementSurface(bodyNumber=body, faces=fem.GetSurfaceTriangles()))

    mbs.Assemble()
    #the point of the surface closest to [0.3, 0.4, 2], on the top face z = 1, its normal along +z
    patch = [i for i in range(len(fem.GetSurfaceTriangles())) if mbs.GetMarkerSurfaceOutput(mSurface, patch=i, u=0.5, v=0.5)['normal'][2] > 0.99][0]
    surface = mbs.GetMarkerSurfaceOutput(mSurface, patch=patch, u=0.5, v=0.5)
    exu.sys['testResult'] = surface['position'][2] + surface['normal'][2] #2
    """,
    detailedDescription=r"""    How the patches, their normals and the closest point are used by the contacts: [](#sec-theory-surfaces).

    #### The triangles

    Row $i$ of `faces` is patch $i$: the mesh nodes of a triangle, the corners counterclockwise seen from outside, so
    that the normal points outward, and for 6 nodes the mid nodes of the edges 0-1, 1-2 and 2-0 - the rows of
    `FEMmodel.GetSurfaceTriangles()` and `GetSurfaceTriangles6()` and of the `triangleMesh` of the superelements.
    With the coordinates $\xi$, $\eta$ along the edges 0-1 and 0-2, the triangle is

    $$
    \rv(\xi, \eta) = \sum_k N_k(\xi, \eta)\, \pv_k ,
    $$

    with the global positions $\pv_k$ of its mesh nodes and the linear (3 nodes) or quadratic (6 nodes) shape functions
    $N_k$ of the triangle. It is the square $(u, v) \in [0, 1]^2$ collapsed to the triangle, $\xi = u (1 - v)$,
    $\eta = v$: the edge $v = 1$ is corner 2, where $u$ has no influence. The unit normal is $\nv = \av / |\av|$ of
    $\av = \rv_{,\xi} \times \rv_{,\eta}$, also at corner 2; the derivatives by $u$ and $v$ follow from those by
    $\xi$ and $\eta$. The triangles are continuous across their edges, with a kink of the normal.

    #### Smooth triangles

    With `patchType` = 1, each triangle is the Gregory triangle over its three corners (the patch of
    `surfaces.GregoryTrianglePatch`, [](#sec-theory-surfaces)), with the normals $\nv_i$ at the corner mesh nodes,
    the mean of the unit normals $\nv_f$ of the faces at a node weighted by their angles $\alpha_f$ there,

    $$
    \nv_i = \frac{\av_i}{|\av_i|} , \quad \av_i = \sum_{f \ni i} \alpha_f\, \nv_f ,
    $$

    from the current positions of the mesh nodes, over the faces of `faces` at the node - independent of how a planar
    polygon of the mesh is split into triangles. The surface passes through the
    corner nodes with these normals and is tangent plane continuous across all edges, so that a sphere sliding or
    rolling over a curved mesh feels no edges; the mid nodes of 6-node faces are not used. A patch depends on the mesh
    nodes of all faces at its corners, the 1-ring, whose coordinates it has; the derivatives of its control points by
    the positions of these nodes, for the Jacobians and the velocity, are computed by central differences.

    #### Velocities and Jacobians

    | quantity | as computed |
    |---|---|
    | velocity at fixed $(u, v)$ | $\sum_k N_k \vv_k$, with the velocities of the mesh nodes; on smooth triangles the change of the patch with the velocities of the mesh nodes of the 1-ring |
    | angular velocity | $\nv \times \dot\nv$, the rotation of the normal |
    | position Jacobian | $\sum_k N_k \Jm_k$, with the Jacobians $\Jm_k$ of the mesh nodes as in MarkerSuperElementPosition; on smooth triangles $\sum_n (\partial \rv / \partial \pv_n) \Jm_n$ over the mesh nodes of the 1-ring |
    | rotation Jacobian | $\tilde\nv\, \Jm_n$, with $\Jm_n = \partial \nv / \partial \qv$ |

    A force at the point $\rv + \delta \nv$ - the contact point of a contact - acts by the position and the rotation
    Jacobian as for a rigid surface. The coordinates of a patch are those of the reference frame and of the mesh nodes
    of its triangle (of its 1-ring on smooth triangles) where the mesh nodes are nodes, as on ObjectSolidFEM: a user takes the coordinates of its patch and
    updates them when it switches the patch; on ObjectFFRFreducedOrder they are all coordinates of the body.
    """,
    mainParentClass=MainParentClassMainMarker,
    visuParentClass=VisuParentClassVisualizationMarker,
    addIncludesC='class CObjectSuperElement;\n#include <vector>\n#include <array>\n#include "System/SuperElementMarkerInterface.h"\n',
    addPublicC=r"""    mutable std::vector<SuperElementMarkerInterface> faceCoordinates;    //!< per face the coordinates of its mesh nodes (frame, then the mesh nodes); no subset: all coordinates of the superelement
    mutable std::vector<SuperElementMarkerInterface> meshNodeInterfaces;    //!< per mesh node of the faces the interface of the node alone, as MarkerSuperElementPosition, after Assemble
    mutable ArrayIndex meshNodeIndex;    //!< per mesh node of the superelement the index in meshNodeInterfaces, -1 if not on a face
    mutable bool coordinatesDependOnPatch = false;    //!< a face has its own coordinates
    mutable std::vector<std::array<Index, 4>> patchNeighbours;    //!< per face the faces across its edges u = 0 (corners 0-2), u = 1 (1-2), v = 0 (0-1) and v = 1 (none, corner 2), -1: none; at Assemble
    mutable std::vector<ArrayIndex> faceRing;    //!< patchType 1: per face the mesh nodes it depends on, its corners first, then the other nodes of the faces at its corners
    mutable std::vector<ArrayIndex> faceRingTriangles;    //!< patchType 1: per face, per face at one of its corners, [corner 0..2, the 3 corners of that face as indices into faceRing]
    mutable std::vector<SuperElementMarkerInterface> pressureNodeInterfaces;    //!< per mesh node of the faces (meshNodeIndex) the interface of the node alone with the coordinates it depends on, for the pressure; after Assemble
    mutable std::vector<ArrayIndex> pressureNodeColumns;    //!< per mesh node of the faces the coordinates of the superelement of the columns of its Jacobian, empty: all coordinates in their order; after Assemble
    //! the mesh nodes of the faces a patch depends on: its own (3 or 6), or its 1-ring for smooth triangles
    const ArrayIndex& PatchMeshNodes(Index patch) const;
    //! patchType 1: the control points of the Gregory triangle of a patch from the positions of the mesh nodes of faceRing[patch]
    void SmoothControlPoints(Index patch, const Vector3D* x, Vector3D* controlPoints) const;
    //! the number of nodes per face, 3 or 6 (triangles), 4 or 8 (quadrilaterals, for the pressure only)
    Index NodesPerFace() const { return parameters.faces.NumberOfColumns(); }
""",
    members=[
        ItemParameter(type=TString, destination=DestMain, fromParent=True,
            pythonName='name',
            defaultValue=NoDefaultValue,
            description=r"marker's unique name"),
        ItemParameter(type=TIndex(ItemObject), destination=DestComp+DestParam,
            pythonName='bodyNumber',
            defaultValue=DVInvalidIndex,
            description=r'the superelement: ObjectSolidFEM, ObjectFFRFreducedOrder, ObjectFFRF or ObjectGenericODE2'),
        ItemParameter(type=TNumpyMatrixI, destination=DestComp+DestParam,
            pythonName='faces',
            defaultValue='MatrixI()',
            description=r'one face per row, the mesh node numbers: 3 columns for flat triangles, or 6 for curved ones - the corners counterclockwise seen from outside, then the mid nodes of the edges 0-1, 1-2 and 2-0, as FEMmodel.GetSurfaceTriangles() and GetSurfaceTriangles6() give them; for LoadSurfacePressure only also 4 or 8 columns for quadrilaterals, the corners counterclockwise seen from outside, then the mid nodes of the edges 0-1, 1-2, 2-3 and 3-0, as FEMmodel.GetSolidElementFaceNodes gives them'),
        ItemParameter(type=TIndex(minimum=0), destination=DestComp+DestParam,
            pythonName='patchType',
            defaultValue=0,
            description=r'0: the triangles of the mesh nodes, flat or curved; 1: smooth triangles over the corners, tangent plane continuous across the edges, with the angle-weighted normals of the faces at a mesh node (see below)'),
        ItemParameter(type=TBool, destination=DestComp+DestParam,
            pythonName='twoSided',
            defaultValue=False,
            description=r'False: the surface is the boundary of a body on the side against its normal, a point behind it penetrates and is pushed to the side of the normal; True: the surface is the mid-surface of a layer of the thickness, a contact acts on the side where the point is, as for a thin plate, shell or sheet'),
        ItemParameter(type=TReal(minimum=0), destination=DestComp+DestParam,
            pythonName='thickness',
            defaultValue=0.,
            description=r'$t$the thickness of the layer of a two-sided surface, a sheet of triangles in a mesh, whose mid-surface the triangles are; must be > 0 with twoSided = True [SI:m]'),
        ItemFunctionDef('CheckPreAssembleConsistency'),
        ItemFunctionDef('AssembleCoordinates'),
        ItemFunctionDef('PostAssemble'),
        ItemFunctionDef('ComputeSurfaceData'),
        ItemFunctionDef('ClosestSurfacePoint'),
        ItemFunctionDef('NumberOfSurfacePatches',
            implementation='return parameters.faces.NumberOfRows();'),
        ItemFunctionDef('SurfacePatchNeighbours',
            implementation='for (Index k = 0; k < 4; k++) { neighbours[k] = (patch < (Index)patchNeighbours.size()) ? patchNeighbours[patch][k] : -1; }'),
        ItemFunctionDef('GetSurfaceODE2Coordinates'),
        ItemFunctionDef('SurfaceCoordinatesDependOnPatch',
            implementation='return coordinatesDependOnPatch;'),
        ItemFunctionDef('GivesSurfacePressure'),
        ItemFunctionDef('ComputeSurfacePressure'),
        ItemFunctionDef('GetSurfaceFacePositions'),
        ItemFunctionDef('ComputeMarkerData'),
        ItemTypes('Marker', ['Surface'],
            description=r'return marker type'),
        ItemFunctionDef('GetDimension',
            implementation='return 3;'),
        ItemFunction(type='const char*', destination=DestMain, cFlags=CFConst,
            pythonName='GetTypeName',
            implementation='return "SuperElementSurface";',
            description=r"Get type name of marker (without keyword 'Marker'...!); could also be realized via a string -> type conversion?"),
        ItemParameter(type=TBool, destination=DestVisu, fromParent=True,
            pythonName='show',
            defaultValue=True,
            description=r'set true, if item is shown in visualization and false if it is not shown'),
        ItemParameter(type=TFloat4, destination=DestVisu,
            pythonName='color',
            defaultValue=DVDefaultColor,
            description=r'RGBA color of the drawn mesh nodes; R=-1.f means, that the default color of the markers is used'),
        ItemFunctionDef('UpdateGraphics'),
        ],
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   MarkerBeamCurve   +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
definitions.append(ItemDefinition(
    className='MarkerBeamCurve',
    cParentClass=ParentClassCMarker,
    addIncludesC='#include "Linalg/GeometryCurve.h" //the reference curve of the marker\nclass CNodeODE2;\n',
    overallDescription=r"""A curve along a chain of beam elements - ANCF cables (ObjectANCFCable, ObjectANCFCable2D), ObjectANCFBeam with 2 or 3 nodes, ObjectBeamGeometricallyExact, ObjectBeamGeometricallyExact2D -, curvature continuous across the elements: the cubic B-spline of the positions of the nodes of the chain, which deforms with the beam, or a reference curve plus the B-spline of the displacements of the nodes; on the 3D beams the curve passes a point of the cross section and its frame follows the twist of the cross sections. The marker is evaluated at a curve parameter s and a segment, one segment between two neighboring nodes, as MarkerRigidCurve: the position, the frame of the tangent and the director, their derivatives by s, the velocities and the Jacobians; a segment depends on the coordinates of the 6 nodes nearest to it, which are the coordinates of a joint on it. Its users are ObjectJointCurve and the tube contacts; mbs.GetMarkerCurveOutput evaluates it.""",
    classType=ClassTypeMarker,
    miniExample=r"""    #a curve along 4 cable elements on a straight line of length 2, from x=0 to x=2
    nodes = [mbs.AddNode(NodePointSlope1(referenceCoordinates=[0.5*i, 0, 0, 1, 0, 0])) for i in range(5)]
    elements = [mbs.AddObject(ObjectANCFCable(nodeNumbers=[nodes[i], nodes[i+1]], length=0.5, massPerLength=1,
                                              bendingStiffness=1, axialStiffness=100)) for i in range(4)]
    mCurve = mbs.AddMarker(MarkerBeamCurve(bodyNumbers=elements))

    mbs.Assemble()
    #the point at s = 1.2 in segment 2
    curve = mbs.GetMarkerCurveOutput(mCurve, s=1.2)
    exu.sys['testResult'] = curve['position'][0][0] #1.2
    """,
    detailedDescription=r"""    How the curves are built, their frame and continuity, and how the users switch the segments: [](#sec-theory-curves).

    #### The curve along the beam

    The elements $e_0, \ldots, e_{n-1}$ of `bodyNumbers` form a chain, the last node of each the first of the next;
    with `closed`, the last node of the last element is the first of the first. The nodes of the chain are the nodes of
    the elements in their order, for the 3-node ObjectANCFBeam and ObjectBeamGeometricallyExact2D left, middle, right. The node $k$ has the curve parameter
    $t_k$, the sum of the reference lengths of the elements before it, the middle node of a 3-node element at the half of
    its length, and segment $i$ is the part between the nodes $i$ and $i+1$, on $s \in [t_i,\, t_{i+1}]$ - one segment
    per element of a 2-node chain, two per 3-node element. With the current positions $\pv_k$ of the nodes, the curve is the cubic B-spline with the knots
    $t_k$, whose control points are the local quasi-interpolant

    $$
    \cv_k = \alpha_k \pv_{k-1} + (1 - \alpha_k - \gamma_k)\, \pv_k + \gamma_k \pv_{k+1}, \quad
    \alpha_k = -\frac{h_k^2}{3 h_{k-1} (h_{k-1} + h_k)}, \;
    \gamma_k = -\frac{h_{k-1}^2}{3 h_k (h_{k-1} + h_k)} ,
    $$

    $h_k = t_{k+1} - t_k$, which reproduces cubic polynomials, so that the curve passes the nodes within $O(h^4)$; for
    equal elements $\cv_k = (-\pv_{k-1} + 8 \pv_k - \pv_{k+1})/6$. The curve of segment $i$, from
    $\cv_{i-1}, \ldots, \cv_{i+2}$ by knot insertion, is $\rv(s) = \sum_{l=0}^{3} B_l(u)\, \bv_l$ with the Bernstein polynomials $B_l$ of
    $u = (s - t_i)/h_i$; for equal elements

    $$
    \bv_0 = \frac{\cv_{i-1} + 4 \cv_i + \cv_{i+1}}{6}, \;
    \bv_1 = \frac{2 \cv_i + \cv_{i+1}}{3}, \;
    \bv_2 = \frac{\cv_i + 2 \cv_{i+1}}{3}, \;
    \bv_3 = \frac{\cv_i + 4 \cv_{i+1} + \cv_{i+2}}{6} .
    $$

    It is continuous with its first and second derivative across the elements, so that a body guided along it has a
    continuous angular velocity and acceleration, while the cable itself is only $C^1$. Segment $i$ depends on the
    nodes $i-2, \ldots, i+3$; at the ends of an open chain the missing nodes are points of the cubic polynomial of the
    end element of a cable, continued beyond the end by the lengths of that element, from the positions and slopes of its two
    nodes - a cubic deformation of the cable is reproduced exactly up to the ends; on the other beams they are points
    of the polynomial through the 4 end nodes (fewer on a shorter chain), which reproduces cubic polynomials as well. A closed chain takes the nodes
    cyclically, and its curve parameter runs on beyond the length of the chain, segment $i$ evaluated at the $s$ of the
    turn nearest to it.

    With `referenceSegments`, a curve of exudyn.curves on $[0,\, t_n]$ that passes the reference positions of the nodes
    at their parameters $t_k$ (checked at Assemble), the curve is this reference curve plus the B-spline, as above, of
    the displacements of the nodes from their reference positions: exact in the reference configuration, an arc stays
    an arc. The frame is that of the tangent and the unit part of the director normal to it, and their cross product, as
    in a polynomial curve segment of exudyn.cUtilities.Curve. On the cables the director is the constant `director`.

    On ObjectBeamGeometricallyExact2D the points $\pv_k$ are the positions of its NodeRigidBody2D nodes in the plane
    $z = 0$, without a cross section (`sectionOffset` zero), and the director is the constant `director`, as on
    ObjectANCFCable2D: with the default $[0,\, 0,\, 1]$ the normal of the frame is the normal of the plane and the
    binormal lies in it; the rotation coordinates of the nodes do not enter the curve.

    #### The curve of the elements

    With `elementShape`, segment $i$ is the shape of the element it belongs to, with the same Bernstein form: on a
    cable the cubic Hermite polynomial of the positions $\pv_i$, $\pv_{i+1}$ and slopes $\pv'_i$, $\pv'_{i+1}$ of its
    two nodes, $\bv_0 = \pv_i$, $\bv_1 = \pv_i + \frac{h_i}{3} \pv'_i$, $\bv_2 = \pv_{i+1} - \frac{h_i}{3} \pv'_{i+1}$,
    $\bv_3 = \pv_{i+1}$ - the curve of the cable itself, continuous with its tangent at the nodes, not with its
    curvature; on the other beams the Lagrange polynomial through the points $\pv_k$ of the nodes of the element, linear
    between the two nodes of ObjectBeamGeometricallyExact (whose axis between the nodes follows the interpolation on
    SE(3)) and of ObjectBeamGeometricallyExact2D, quadratic over a 3-node ObjectANCFBeam or
    ObjectBeamGeometricallyExact2D, the axis of the element. The director is interpolated in the same
    way. A segment depends on the nodes of its element only: a force of a joint acts there, as on the element itself,
    and the angular velocity of a guided body jumps at the nodes where the tangent turns.

    #### The cross section on the 3D beams

    ObjectANCFBeam and ObjectBeamGeometricallyExact have a cross section at each node, with the axes $\yv_k$ and $\zv_k$:
    the slopes $\rv_{y,k}$, $\rv_{z,k}$ of `NodePointSlope23`, or the columns of the rotation matrix of the rigid-body
    node. The curve passes the point of the cross section at `sectionOffset` $= [y_o,\, z_o]$: $\pv_k$ above is
    $\rv_k + y_o \yv_k + z_o \zv_k$, a rail on the surface of the beam. The director is the B-spline of the $\yv_k$, built
    as the curve: the normal of the frame is the part of the $y$-axis of the cross section normal to the tangent, and
    the frame turns with the twist of the beam; `director` is not used.

    The curve is linear in the nodal points (and at the open ends of a cable the slopes), $\rv(s) = \sum_e W_e(s)\, \pv_e$, so
    the position Jacobian is $W_e(s)$ times the Jacobians of the $\pv_e$ and its derivative by $s$ is $W_e'(s)$ times them;
    the points are linear in the coordinates of the cables and of ObjectANCFBeam, and on rigid-body nodes
    $\delta(\Rm \vv) = -\widetilde{\Rm \vv}\, \Gm\, \delta\qv$, with their rotation Jacobian $\Gm$; the same for the
    director. The angular velocity of the frame and its Jacobian follow from the change of the tangent and of the
    director, the Jacobian of the curvature vector from those of $\rv'$, $\rv''$ and of the director and its derivative.

    The segment, and with it the coordinates of a user, are switched by the user after a step (ObjectJointCurve:
    PostNewtonStep), which then updates its coordinates. The curve is drawn with pointsPerSegment points per segment.
    """,
    mainParentClass=MainParentClassMainMarker,
    visuParentClass=VisuParentClassVisualizationMarker,
    addPublicC=r"""    static constexpr Index carrierCable = 0;       //!< ObjectANCFCable or ObjectANCFCable2D: the constant director
    static constexpr Index carrierBeam = 1;        //!< ObjectANCFBeam: the cross section of the slopes
    static constexpr Index carrierRigidNodes = 2;  //!< ObjectBeamGeometricallyExact: the cross section of the rigid-body nodes
    static constexpr Index carrierRigidNodes2D = 3; //!< ObjectBeamGeometricallyExact2D: the positions of the nodes, the constant director
    mutable ArrayIndex chainNodes;    //!< the nodes of the chain, built at Assemble
    mutable ResizableVector nodeParameters; //!< the curve parameters of the nodes, the cumulated reference lengths of the elements
    mutable Index positionDimension = 3; //!< 3, 2 for ObjectANCFCable2D and ObjectBeamGeometricallyExact2D
    mutable Index carrierType = carrierCable; //!< the kind of elements, set at Assemble
    mutable ArrayIndex segmentElementFirst; //!< per segment, the chain index of the first node of its element (elementShape)
    mutable ArrayIndex segmentElementNodes; //!< per segment, the number of nodes of its element (elementShape)
    //! the number of segments, one between two neighboring nodes of the chain
    Index GetNumberOfSegments() const;
    //! on the 3D beams the point of the cross section at sectionOffset of a node and, if director != nullptr, the y-axis of its cross section
    Vector3D ComputeNodeCurvePoint(const CNodeODE2& node, ConfigurationType configuration, Vector3D* director) const;
""",
    members=[
        ItemParameter(type=TString, destination=DestMain, fromParent=True,
            pythonName='name',
            defaultValue=NoDefaultValue,
            description=r"marker's unique name"),
        ItemParameter(type=TArrayIndex(ItemObject), destination=DestComp+DestParam,
            pythonName='bodyNumbers',
            defaultValue='ArrayIndex()',
            description=r'the elements of the chain, in their order along it, all of one type: ObjectANCFCable, ObjectANCFCable2D, ObjectANCFBeam (2 or 3 nodes), ObjectBeamGeometricallyExact or ObjectBeamGeometricallyExact2D (2 or 3 nodes)'),
        ItemParameter(type=TBool, destination=DestComp+DestParam,
            pythonName='closed',
            defaultValue=False,
            description=r'true for a closed chain (a belt), whose last element ends at the first node'),
        ItemParameter(type=TBool, destination=DestComp+DestParam,
            pythonName='elementShape',
            defaultValue=False,
            description=r'false: the curvature continuous B-spline of the nodes; true: the curve of each segment is the shape of its element - on the cables their cubic Hermite polynomial, continuous with the tangent at the nodes, on the other beams the polynomial through the points of the nodes of the element -, so that a load on the curve acts on the nodes of its element only'),
        ItemParameter(type=TVectorND(3), destination=DestComp+DestParam,
            pythonName='director',
            defaultValue=CppValue('Vector3D({0.,0.,1.})', '[0.,0.,1.]'),
            description=r'on the cables and on ObjectBeamGeometricallyExact2D, a global vector whose part normal to the tangent is the normal of the frame; for a curve in a plane its normal, along z on ObjectANCFCable2D and ObjectBeamGeometricallyExact2D; not used on the 3D beams, whose frame follows the cross sections'),
        ItemParameter(type=TVectorND(2), destination=DestComp+DestParam,
            pythonName='sectionOffset',
            defaultValue='Vector2D({0.,0.})',
            description=r'on ObjectANCFBeam and ObjectBeamGeometricallyExact, the point $[y,\, z]$ of the cross section the curve passes, in the local coordinates of the section; zero for the axis, and on the cables and on ObjectBeamGeometricallyExact2D'),
        ItemParameter(type=TNumpyMatrix, destination=DestComp+DestParam,
            pythonName='referenceSegments',
            defaultValue='Matrix()',
            description=r"""the segments of a reference curve, as exudyn.curves writes them, through the reference positions of the nodes at their curve parameters (the cumulated reference lengths of the elements); the curve is then this reference curve plus the B-spline of the nodal displacements; empty for the B-spline of the nodal positions"""),
        ItemParameter(type=TCurve, destination=DestComp, cFlags=CFMutable+CFNoInterface,
            pythonName='referenceCurve',
            defaultValue=CppValue('EGeometry::Curve()', 'None', 'None (built at Assemble)'),
            description=r'the curve of referenceSegments, built at Assemble'),
        ItemFunctionDef('CheckPreAssembleConsistency'),
        ItemFunctionDef('AssembleCoordinates'),
        ItemFunctionDef('ComputeCurveData'),
        ItemFunctionDef('FindCurveSegment'),
        ItemFunctionDef('SwitchCurveSegment'),
        ItemFunctionDef('GetCurveODE2Coordinates'),
        ItemFunction(type=TBool, destination=DestComp, cFlags=CFConst,
            pythonName='ComputeCurveJacobianDerivative',
            args='const CSystemData& cSystemData, Index segment, Real s, const Vector3D& force, ResizableMatrix& forceJacobian_q, ResizableMatrix& velocity_q',
            description=r'the change of the curve at fixed segment and s with its coordinates: d(J_pos^T force)/dq and the velocity by the coordinates; zero on the cables and on ObjectANCFBeam, from the rotation of the nodes with sectionOffset on ObjectBeamGeometricallyExact'),
        ItemFunctionDef('CurveCoordinatesDependOnSegment',
            implementation='return true;'),
        ItemFunctionDef('GetCurveRange',
            implementation='numberOfSegments = GetNumberOfSegments(); sStart = nodeParameters[0]; sEnd = nodeParameters[numberOfSegments]; periodic = parameters.closed;'),
        ItemFunctionDef('GetCurveSegmentRange',
            implementation='sStart = nodeParameters[segment]; sEnd = nodeParameters[segment + 1];'),
        ItemFunctionDef('ComputeMarkerData'),
        ItemTypes('Marker', ['Curve'],
            description=r'return marker type'),
        ItemFunctionDef('GetDimension',
            implementation='return 3;'),
        ItemFunction(type='const char*', destination=DestMain, cFlags=CFConst,
            pythonName='GetTypeName',
            implementation='return "BeamCurve";',
            description=r"Get type name of marker (without keyword 'Marker'...!); could also be realized via a string -> type conversion?"),
        ItemParameter(type=TBool, destination=DestVisu, fromParent=True,
            pythonName='show',
            defaultValue=True,
            description=r'set true, if item is shown in visualization and false if it is not shown'),
        ItemParameter(type=TIndex(greaterThan=0), destination=DestVisu,
            pythonName='pointsPerSegment',
            defaultValue=8,
            description=r'the number of points per segment of the drawn curve'),
        ItemParameter(type=TFloat4, destination=DestVisu,
            pythonName='color',
            defaultValue=DVDefaultColor,
            description=r'RGBA color of the curve; R=-1.f means, that the default color of the markers is used'),
        ItemFunctionDef('UpdateGraphics'),
        ],
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   MarkerSuperElementCurve   ++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
definitions.append(ItemDefinition(
    className='MarkerSuperElementCurve',
    cParentClass=ParentClassCMarker,
    overallDescription=r"""A curve through sample points embedded in a superelement (ObjectFFRFreducedOrder, ObjectFFRF, ObjectSolidFEM, ObjectGenericODE2), curvature continuous: the cubic B-spline of the positions of the samples, each a weighted mean of mesh nodes as in MarkerSuperElementPosition, which deforms with the body, or a reference curve in the body frame plus the B-spline of the displacements of the samples. The marker is evaluated at a curve parameter s and a segment, one segment between two samples, as MarkerBeamCurve: the position, the frame of the tangent and the director, their derivatives by s, the velocities and the Jacobians, on the coordinates of the samples of the segment where the mesh nodes are nodes. Its user is ObjectJointCurve; mbs.GetMarkerCurveOutput evaluates it; FEMmodel.CurveSamples computes the samples of a curve.""",
    classType=ClassTypeMarker,
    miniExample=r"""    #a curve along the mesh nodes on an edge of a block of tetrahedra (ObjectSolidFEM)
    from exudyn.FEM import FEMmodel
    from exudyn.FEM.nonlinear import CreateSolidFEM
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[2, 0.2, 0.2], divisions=[8, 1, 1], transformation=exu.HT(translation=[0, -0.1, -0.1]))
    [body, meshNodes] = CreateSolidFEM(mbs, fem, mbs.AddMaterial(MaterialSolidBasic(density=1000, youngsModulus=1e7, poissonsRatio=0.3)))
    positions = fem.GetNodePositionsAsArray()
    edge = sorted(fem.GetNodesOnLine([0, -0.1, -0.1], [2, -0.1, -0.1]), key=lambda i: positions[i][0])
    mCurve = mbs.AddMarker(MarkerSuperElementCurve(bodyNumber=body, sampleParameters=[positions[i][0] for i in edge],
                                                   meshNodeNumbers=edge))

    mbs.Assemble()
    #the point at s = 1.2: on the edge
    curve = mbs.GetMarkerCurveOutput(mCurve, s=1.2)
    exu.sys['testResult'] = curve['position'][0][0] #1.2
    """,
    detailedDescription=r"""    How the curves are built, their frame and continuity, and how the users switch the segments: [](#sec-theory-curves).

    #### The curve of the samples

    Sample $j$, at the curve parameter $t_j$ of `sampleParameters` (increasing), is the weighted mean of its mesh nodes,
    as the point of MarkerSuperElementPosition: with the frame of the superelement (position $\pv_f$, rotation $\Am$; the
    global frame without one) its position is $\pv_j = \pv_f + \Am \sum_i w_{ji}\, \xv_i$ with the local positions
    $\xv_i$ of its mesh nodes. Its mesh nodes are the next `numberOfMeshNodes`[j] entries of `meshNodeNumbers` (1 each
    if empty), their weights those of `weightingFactors` (equal weights if empty). The curve of the segment $i$ between
    the samples $i$ and $i+1$ is the cubic B-spline of the sample positions with the knots $t_j$ and the quasi-interpolant
    of MarkerBeamCurve, which reproduces cubic polynomials, so that the curve passes the samples within $O(h^4)$; at the
    ends of an open curve the missing samples are points of the cubic polynomial through the 4 end samples. The curve is
    continuous with its first and second derivative.

    With `referenceSegments`, a curve of exudyn.curves in the body frame that passes the reference positions of the
    samples at their parameters $t_j$ (checked at Assemble), the curve is

    $$
    \rv(s) = \sum_j W_j(s)\, \pv_j + \Am \left( \rv_{ref}(s) - \sum_j W_j(s)\, \xv_{j,ref} \right) ,
    $$

    the reference curve plus the B-spline of the displacements of the samples: exact in the reference configuration. A
    closed curve needs it; its length is the period of the curve parameter, the first sample after one turn at $t_0$
    plus that length.

    The frame is that of the tangent and the unit part of `director` (in the body frame) normal to it, and their cross
    product. The Jacobians are those of the samples weighted with $W_j(s)$ and the rotation of the frame, on the
    coordinates of the segment: on ObjectFFRF, ObjectSolidFEM and ObjectGenericODE2, whose mesh nodes are nodes, those of
    the frame and of the mesh nodes of the samples of the segment, on ObjectFFRFreducedOrder all coordinates of the
    body; the angular velocity of the frame and its Jacobian follow from the change of the tangent
    and of the director, the Jacobian of the curvature vector from those of $\rv'$, $\rv''$ and the director.

    The segment is switched by the user after a step (ObjectJointCurve: PostNewtonStep), which then takes the
    coordinates of the new segment. The curve is drawn with pointsPerSegment points per segment.
    """,
    mainParentClass=MainParentClassMainMarker,
    visuParentClass=VisuParentClassVisualizationMarker,
    addIncludesC='class CObjectSuperElement;\n#include <vector>\n#include "System/SuperElementMarkerInterface.h"\n#include "Linalg/GeometryCurve.h" //the reference curve of the marker\n',
    addPublicC=r"""    mutable std::vector<ArrayIndex> sampleMeshNodes;    //!< the mesh nodes of each sample, at Assemble
    mutable std::vector<Vector> sampleWeights;    //!< the weights of the mesh nodes of each sample
    mutable std::vector<SuperElementMarkerInterface> sampleInterfaces;    //!< the interface of each sample, as MarkerSuperElementPosition
    mutable std::vector<Vector3D> sampleReferencePositions;    //!< the reference positions of the samples in the body frame
    mutable Real period = 0.;    //!< the period of the curve parameter of a closed curve, the length of the reference curve
    mutable std::vector<SuperElementMarkerInterface> segmentCoordinates;    //!< per segment the coordinates of its samples (frame, then their mesh nodes); no subset: all coordinates of the superelement
    mutable std::vector<std::vector<SuperElementMarkerInterface>> segmentSampleInterfaces;    //!< per segment with a subset, the interface of each sample of its map with the columns of the segment
    mutable bool coordinatesDependOnSegment = false;    //!< a segment has its own coordinates
""",
    members=[
        ItemParameter(type=TString, destination=DestMain, fromParent=True,
            pythonName='name',
            defaultValue=NoDefaultValue,
            description=r"marker's unique name"),
        ItemParameter(type=TIndex(ItemObject), destination=DestComp+DestParam,
            pythonName='bodyNumber',
            defaultValue=DVInvalidIndex,
            description=r'the superelement: ObjectFFRFreducedOrder, ObjectFFRF, ObjectSolidFEM or ObjectGenericODE2'),
        ItemParameter(type=TVector, destination=DestComp+DestParam,
            pythonName='sampleParameters',
            defaultValue='Vector()',
            description=r'$[t_0,\, t_1,\, \ldots]\tp$the curve parameters of the samples, increasing; at least 2 samples, 3 for a closed curve'),
        ItemParameter(type=TArrayIndex, destination=DestComp+DestParam,
            pythonName='meshNodeNumbers',
            defaultValue='ArrayIndex()',
            description=r'the mesh nodes of all samples, sample after sample'),
        ItemParameter(type=TArrayIndex, destination=DestComp+DestParam,
            pythonName='numberOfMeshNodes',
            defaultValue='ArrayIndex()',
            description=r'the number of mesh nodes of each sample; empty: 1 for each sample'),
        ItemParameter(type=TVector, destination=DestComp+DestParam,
            pythonName='weightingFactors',
            defaultValue='Vector()',
            description=r'the weights of the mesh nodes of all samples, as meshNodeNumbers, the weights of a sample summing up to 1; empty: equal weights'),
        ItemParameter(type=TBool, destination=DestComp+DestParam,
            pythonName='closed',
            defaultValue=False,
            description=r'true for a closed curve, which needs referenceSegments'),
        ItemParameter(type=TVectorND(3), destination=DestComp+DestParam,
            pythonName='director',
            defaultValue=CppValue('Vector3D({0.,0.,1.})', '[0.,0.,1.]'),
            description=r'a vector in the body frame whose part normal to the tangent is the normal of the frame'),
        ItemParameter(type=TNumpyMatrix, destination=DestComp+DestParam,
            pythonName='referenceSegments',
            defaultValue='Matrix()',
            description=r"""the segments of a reference curve in the body frame, as exudyn.curves writes them, through the reference positions of the samples at their parameters; the curve is then this reference curve plus the B-spline of the displacements of the samples; empty for the B-spline of the sample positions"""),
        ItemParameter(type=TCurve, destination=DestComp, cFlags=CFMutable+CFNoInterface,
            pythonName='referenceCurve',
            defaultValue=CppValue('EGeometry::Curve()', 'None', 'None (built at Assemble)'),
            description=r'the curve of referenceSegments, built at Assemble'),
        ItemFunctionDef('CheckPreAssembleConsistency'),
        ItemFunctionDef('AssembleCoordinates'),
        ItemFunctionDef('PostAssemble'),
        ItemFunctionDef('ComputeCurveData'),
        ItemFunctionDef('FindCurveSegment'),
        ItemFunctionDef('SwitchCurveSegment'),
        ItemFunctionDef('GetCurveODE2Coordinates'),
        ItemFunctionDef('CurveCoordinatesDependOnSegment',
            implementation='return coordinatesDependOnSegment;'),
        ItemFunctionDef('GetCurveRange'),
        ItemFunctionDef('GetCurveSegmentRange'),
        ItemFunctionDef('ComputeMarkerData'),
        ItemTypes('Marker', ['Curve'],
            description=r'return marker type'),
        ItemFunctionDef('GetDimension',
            implementation='return 3;'),
        ItemFunction(type='const char*', destination=DestMain, cFlags=CFConst,
            pythonName='GetTypeName',
            implementation='return "SuperElementCurve";',
            description=r"Get type name of marker (without keyword 'Marker'...!); could also be realized via a string -> type conversion?"),
        ItemParameter(type=TBool, destination=DestVisu, fromParent=True,
            pythonName='show',
            defaultValue=True,
            description=r'set true, if item is shown in visualization and false if it is not shown'),
        ItemParameter(type=TIndex(greaterThan=0), destination=DestVisu,
            pythonName='pointsPerSegment',
            defaultValue=8,
            description=r'the number of points per segment of the drawn curve'),
        ItemParameter(type=TFloat4, destination=DestVisu,
            pythonName='color',
            defaultValue=DVDefaultColor,
            description=r'RGBA color of the curve; R=-1.f means, that the default color of the markers is used'),
        ItemFunctionDef('UpdateGraphics'),
        ],
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   MarkerNodesSurface   ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
definitions.append(ItemDefinition(
    className='MarkerNodesSurface',
    cParentClass=ParentClassCMarker,
    drawing=r'The nodes of its faces, deformed with `bodies.deformationScaleFactor`, of the size `markers.defaultSize`.',
    drawingSettings=['bodies.deformationScaleFactor', 'markers.defaultSize', 'markers.drawSimplified', 'markers.showNumbers'],
    overallDescription=r"""The faces of 3, 4, 6 or 8 point nodes (NodePoint), for LoadSurfacePressure, a pressure on them: the nodes of single solid elements (ObjectSolidTetrahedron, ObjectSolidElement) or any other point nodes. Each face is a triangle, flat between 3 nodes or curved between 6, or a quadrilateral, between 4 nodes (bilinear) or 8 (serendipity), as the faces of the hexahedra, wedges and pyramids; all faces of a marker have the same number of nodes. The marker has no position of its own and no surface for the contacts, which take MarkerSuperElementSurface.""",
    classType=ClassTypeMarker,
    miniExample=r"""    #a cube of single tetrahedra under a pressure on its top face z = 1, on symmetry conditions: a uniaxial stress -p
    from exudyn.FEM import FEMmodel
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[1, 1, 1], divisions=[1, 1, 1])
    material = mbs.AddMaterial(MaterialSolidBasic(youngsModulus=1000, poissonsRatio=0.3))
    nodes = [mbs.AddNode(NodePoint(referenceCoordinates=list(x))) for x in fem.GetNodePositionsAsArray()]
    for element in fem.GetSolidElements():
        mbs.AddObject(ObjectSolidTetrahedron(nodeNumbers=[nodes[i] for i in element], materialNumber=material,
                                             linearKinematics=True))
    #the lists of the FEMmodel as they are: the nodes in the order of the mesh nodes, the faces as rows of mesh nodes
    top = fem.GetSolidElementFaceNodes(fem.GetSolidElementFaces(fem.GetNodesInPlane([0, 0, 1], [0, 0, 1])))
    mTop = mbs.AddMarker(MarkerNodesSurface(nodeNumbers=nodes, faces=top))
    mbs.AddLoad(LoadSurfacePressure(markerNumber=mTop, pressure=2))
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0))
    for k in range(3): #the planes x = 0, y = 0 and z = 0 fixed in their normal direction
        for i in fem.GetNodesInPlane([0, 0, 0], np.eye(3)[k]):
            mNode = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[i], coordinate=k))
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mNode]))

    mbs.Assemble()
    mbs.SolveStatic()

    #the top face moves by -p/E
    exu.sys['testResult'] = mbs.GetNodeOutput(nodes[fem.GetNodeAtPoint([1, 1, 1])], exu.OutputVariableType.Displacement)[2] #-0.002
    """,
    miniExamplePerformanceTest={'skip': True},
    examples=['TestModels/solids/solidPressureTest.py'],
    detailedDescription=r"""    The pressure on the faces: LoadSurfacePressure.

    #### The faces

    `nodeNumbers` are the nodes, `faces` the rows of indices into `nodeNumbers`, one face per row: the corners
    counterclockwise seen from outside, so that the normal points outward, and for 6 nodes the mid nodes of the edges
    0-1, 1-2 and 2-0, for 8 nodes those of the edges 0-1, 1-2, 2-3 and 3-0. The face is

    $$
    \rv(\xi, \eta) = \sum_k N_k(\xi, \eta)\, \pv_k ,
    $$

    with the positions $\pv_k$ of its nodes and the shape functions $N_k$ of the face, as the faces of
    MarkerSuperElementSurface (LoadSurfacePressure). With `nodeNumbers` the nodes in the order of the mesh nodes of a
    FEMmodel, the rows of `FEMmodel.GetSolidElementFaceNodes` are the faces as they are, see the example; the
    triangles and the quadrilaterals of the same surface, e.g. of wedges, are two markers.

    #### Coordinates

    The nodes have 3 coordinates each, their displacements; the coordinates of the marker are those of its nodes in
    the order of `nodeNumbers`. A face of the pressure acts on the coordinates of its nodes, with the unit matrix as the
    Jacobian of a node.
    """,
    mainParentClass=MainParentClassMainMarker,
    visuParentClass=VisuParentClassVisualizationMarker,
    addPublicC=r"""    //! the number of nodes per face, 3, 4, 6 or 8
    Index NodesPerFace() const { return parameters.faces.NumberOfColumns(); }
""",
    members=[
        ItemParameter(type=TString, destination=DestMain, fromParent=True,
            pythonName='name',
            defaultValue=NoDefaultValue,
            description=r"marker's unique name"),
        ItemParameter(type=TArrayIndex(ItemNode), destination=DestComp+DestParam,
            pythonName='nodeNumbers',
            defaultValue='ArrayIndex()',
            description=r'the nodes of the faces, NodePoint or another node of 3 position coordinates; the faces refer to them by their index in this list'),
        ItemParameter(type=TNumpyMatrixI, destination=DestComp+DestParam,
            pythonName='faces',
            defaultValue='MatrixI()',
            description=r'one face per row, indices into nodeNumbers: 3 columns for flat triangles, 6 for curved ones, 4 or 8 for quadrilaterals - the corners counterclockwise seen from outside, then the mid nodes of the edges 0-1, 1-2, ..., as FEMmodel.GetSolidElementFaceNodes gives them'),
        ItemFunctionDef('GetSurfaceODE2Coordinates'),
        ItemFunctionDef('NumberOfSurfacePatches'),
        ItemFunctionDef('ComputeSurfaceData'),
        ItemFunctionDef('ClosestSurfacePoint'),
        ItemFunctionDef('GivesSurfacePressure'),
        ItemFunctionDef('ComputeSurfacePressure'),
        ItemFunctionDef('GetSurfaceFacePositions'),
        ItemFunctionDef('ComputeMarkerData'),
        ItemTypes('Marker', ['Surface'],
            description=r'return marker type'),
        ItemFunctionDef('GetDimension',
            implementation='return 3;'),
        ItemFunction(type='const char*', destination=DestMain, cFlags=CFConst,
            pythonName='GetTypeName',
            implementation='return "NodesSurface";',
            description=r"Get type name of marker (without keyword 'Marker'...!); could also be realized via a string -> type conversion?"),
        ItemFunctionDef('CheckPreAssembleConsistency'),
        ItemParameter(type=TBool, destination=DestVisu, fromParent=True,
            pythonName='show',
            defaultValue=True,
            description=r'set true, if item is shown in visualization and false if it is not shown'),
        ItemParameter(type=TFloat4, destination=DestVisu,
            pythonName='color',
            defaultValue=DVDefaultColor,
            description=r'RGBA color of the drawn nodes; R=-1.f means, that the default color of the markers is used'),
        ItemFunctionDef('UpdateGraphics'),
        ],
    ))
