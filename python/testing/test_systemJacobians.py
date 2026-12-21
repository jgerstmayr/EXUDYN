#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN test
#
# Details:  The local Jacobians of the items against the system-wide numerical one (#3201; see
#           the manual, section The system Jacobian): small models of the item types - rigid bodies with the
#           spring-dampers, mass points with the contact and the coordinate connectors, an ANCF cable, ObjectGenericDAE
#           with its ODE1 couplings, the joints, a hydraulic actuator with its pressures, a kinematic tree with
#           connectors on its markers (#3216), ObjectFFRFreducedOrder on both rotation parametrizations (#3212), rigid
#           bodies, contacts and spring-dampers with stiff rotations on the Lie group node (#3217, #4332) - and
#           the blocks of
#           JacobianODE2RHS and JacobianODE1RHS by the local Jacobians (analytic, automatic or numerical per object)
#           against doSystemWideDifferentiation, and the
#           constraint Jacobian of JacobianAE - the joints, and the Euler parameter constraint of the nodes - against
#           doSystemWideDifferentiation, dense and sparse; the parallel assembly of the ODE2 rows and of the constraint
#           Jacobian against the serial one, dense and sparse (#1203, #1202). On Tait-Bryan angles and on Euler
#           parameters, whose rotation matrix the local Jacobians differentiate also along e
#           (CMarker::GetRadialKinematics); at zero velocities, and the connectors also at velocities, where their
#           Jacobians contain dv/dq and domega/dq of the markers - the friction of the contacts and the rolling disc, the
#           damping of the spring-dampers (#4319) -, the spring-dampers also off the unit sphere of the Euler
#           parameters, as in the predictor of a step. The
#           comparison for each sub-step of RG9.11; the test suite is the test of the Jacobians in the solvers.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-01
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import os
import numpy as np
import pytest

import exudyn as exu
from exudyn.utilities import *  #includes itemInterface and rigidBodyUtilities

inertia = InertiaCuboid(density=1000, sideLengths=[0.3, 0.1, 0.08])


def RigidBodies(mbs, nodeType=exu.NodeType.RotationRxyz):
    """two rigid bodies, on Tait-Bryan angles by default, linked by the spring-dampers on rigid and position markers"""
    ground = mbs.CreateGround()
    bodies = [mbs.CreateRigidBody(inertia=inertia, referencePosition=[0.3*(i + 1), 0.01*i, 0],
                                  referenceRotationMatrix=RotationMatrixZ(0.2*i) @ RotationMatrixX(0.1),
                                  gravity=[0, -9.81, 0], nodeType=nodeType) for i in range(2)]
    mbs.CreateSpringDamper(itemNumbers=[ground, bodies[0]], localPosition0=[0.1, 0.02, 0], localPosition1=[-0.15, 0, 0.01],
                           stiffness=1e3, damping=20)
    mbs.CreateCartesianSpringDamper(itemNumbers=[bodies[0], bodies[1]], localPosition0=[0.15, 0, 0], localPosition1=[-0.15, 0, 0],
                                    stiffness=[1e3, 2e3, 3e3], damping=[10, 20, 30])
    mbs.CreateRigidBodySpringDamper(itemNumbers=[ground, bodies[0]], localPosition0=[0, 0.1, 0], localPosition1=[0, 0.05, 0],
                                    stiffness=np.diag([1e3, 2e3, 3e3, 10, 20, 30]), damping=np.diag([20, 20, 20, 5, 5, 5]),
                                    useIntrinsicFormulation=False)
    mbs.CreateRigidBodySpringDamper(itemNumbers=[bodies[0], bodies[1]], localPosition0=[0.15, 0.02, 0], localPosition1=[-0.15, 0, 0],
                                    stiffness=np.diag([1e3, 2e3, 3e3, 10, 20, 30]), damping=np.diag([20, 20, 20, 5, 5, 5]),
                                    useIntrinsicFormulation=True)
    mbs.CreateTorsionalSpringDamper(itemNumbers=[bodies[0], bodies[1]], position=[0.45, 0.01, 0], axis=[0.2, 0.1, 1],
                                    stiffness=50, damping=20)


def PointsAndContact(mbs):
    """mass points on a coordinate spring-damper and a linear contact of two spheres in contact"""
    ground = mbs.CreateGround()
    points = [mbs.CreateMassPoint(referencePosition=[0.19*i, 0.01*i, 0.02*i], mass=1 + i, gravity=[0, -9.81, 0]) for i in range(2)]
    mbs.CreateSphereSphereContact(itemNumbers=points, spheresRadii=[0.1, 0.1], contactStiffness=1e4, contactDamping=10)
    coordinates = [mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.GetObject(point)['nodeNumber'], coordinate=1)) for point in points]
    mbs.AddObject(ObjectConnectorCoordinateSpringDamper(markerNumbers=coordinates, stiffness=500, damping=2))
    mbs.CreateSpringDamper(itemNumbers=[ground, points[0]], localPosition0=[-0.1, 0.1, 0], stiffness=1e3, damping=1)


def Cable(mbs):
    """an ANCF cable of four elements under gravity, held at its first node by a Cartesian spring-damper"""
    (n, length) = (4, 0.25)
    direction = np.array([1., 0.1])/np.linalg.norm([1., 0.1])
    nodes = [mbs.AddNode(NodePoint2DSlope1(referenceCoordinates=list(i*length*direction) + list(direction),
                                           initialCoordinates=[0.01*i, -0.02*i, 0, 0.01*i])) for i in range(n + 1)]
    for i in range(n):
        cable = mbs.AddObject(ObjectANCFCable2D(nodeNumbers=nodes[i:i + 2], length=length, massPerLength=1, bendingStiffness=10,
                                                axialStiffness=1e4, bendingDamping=0.1))
        marker = mbs.AddMarker(MarkerBodyMass(bodyNumber=cable))
        mbs.AddLoad(LoadMassProportional(markerNumber=marker, loadVector=[0, -9.81, 0]))
    ground = mbs.AddObject(ObjectGround())
    m0 = mbs.AddMarker(MarkerBodyPosition(bodyNumber=ground, localPosition=[0, 0, 0]))
    m1 = mbs.AddMarker(MarkerNodePosition(nodeNumber=nodes[0]))
    mbs.AddObject(ObjectConnectorCartesianSpringDamper(markerNumbers=[m0, m1], stiffness=[1e4]*3, damping=[1]*3))


def GenericDAE(mbs):
    """ObjectGenericDAE with the couplings of its ODE2 and ODE1 coordinates by matrices"""
    n2 = mbs.AddNode(NodeGenericODE2(referenceCoordinates=[0, 0], initialCoordinates=[0.1, -0.2], initialCoordinates_t=[0, 0],
                                     numberOfODE2Coordinates=2))
    n1 = mbs.AddNode(NodeGenericODE1(referenceCoordinates=[0, 0], initialCoordinates=[0.3, 0.4], numberOfODE1Coordinates=2))
    mbs.AddObject(ObjectGenericDAE(nodeNumbersODE2=[n2], nodeNumbersODE1=[n1], massMatrix=np.eye(2),
                                   stiffnessMatrix=[[100, -20], [-20, 50]], dampingMatrix=[[1, 0], [0, 2]],
                                   couplingMatrixODE1=[[3, 1], [0, 2]], systemMatrix=[[-1, 0.5], [0, -2]],
                                   couplingMatrixODE2=[[4, 0], [1, 1]], couplingMatrixODE2_t=[[0.5, 0], [0, 0.2]]))


def Joints(mbs, nodeType=exu.NodeType.RotationRxyz):
    """three rigid bodies, on Tait-Bryan angles by default, on the joints: revolute, spherical, prismatic, generic, and a
    distance and a coordinate constraint"""
    ground = mbs.CreateGround()
    bodies = [mbs.CreateRigidBody(inertia=inertia, referencePosition=[0.3*(i + 1), 0.02*i, 0.01],
                                  referenceRotationMatrix=RotationMatrixZ(0.1*i) @ RotationMatrixY(0.05),
                                  gravity=[0, -9.81, 0], nodeType=nodeType) for i in range(3)]
    mbs.CreateRevoluteJoint(itemNumbers=[ground, bodies[0]], position=[0.15, 0, 0], axis=[0, 0.1, 1])
    mbs.CreateSphericalJoint(itemNumbers=[bodies[0], bodies[1]], position=[0.45, 0.01, 0.01])
    mbs.CreatePrismaticJoint(itemNumbers=[bodies[1], bodies[2]], position=[0.75, 0.03, 0.01], axis=[1, 0.1, 0])
    mbs.CreateGenericJoint(itemNumbers=[ground, bodies[2]], position=[0.9, 0.04, 0.01], constrainedAxes=[0, 1, 0, 1, 0, 0])
    mbs.CreateDistanceConstraint(itemNumbers=[ground, bodies[1]], localPosition0=[0.6, 0.5, 0], distance=0.5)
    mbs.CreateCoordinateConstraint(itemNumbers=[ground, bodies[0]], coordinates=[None, 5], offset=0.)


def Contacts(mbs, nodeType=exu.NodeType.RotationRxyz):
    """a rolling disc with friction and two rigid spheres in contact with friction, on Tait-Bryan angles by default:
    connectors whose Jacobians contain dv/dq of their markers (#3201)"""
    ground = mbs.CreateGround()
    radius = 0.1
    disc = mbs.CreateRigidBody(inertia=InertiaCylinder(density=1000, length=0.02, outerRadius=radius, axis=0),
                               referencePosition=[0, 0, radius - 1e-4], referenceRotationMatrix=RotationMatrixY(0.1),
                               gravity=[0, 0, -9.81], nodeType=nodeType)
    mbs.CreateRollingDiscPenalty(bodyNumbers=[ground, disc], axisPosition=[0, 0, radius - 1e-4], axisVector=[1, 0, 0],
                                 discRadius=radius, contactStiffness=1e5, contactDamping=1e2, dryFriction=[0.5, 0.4],
                                 dryFrictionProportionalZone=1e-2, rollingViscousFriction=0.1)
    spheres = [mbs.CreateRigidBody(inertia=InertiaSphere(mass=1, radius=0.1), referencePosition=[0.5 + 0.19*i, 0.01*i, 0.02*i],
                                   gravity=[0, -9.81, 0], nodeType=nodeType) for i in range(2)]
    mbs.CreateSphereSphereContact(itemNumbers=spheres, spheresRadii=[0.1, 0.1], contactStiffness=1e4, contactDamping=10,
                                  dynamicFriction=0.3, frictionProportionalZone=1e-2)


def Hydraulic(mbs):
    """a rigid body on Euler parameters lifted by a hydraulic actuator, its pressures in a NodeGenericODE1, the valves
    open: the ODE2 rows by the coordinates and the pressures, the ODE1 rows of the pressures, analytic (#3214)"""
    ground = mbs.CreateGround()
    body = mbs.CreateRigidBody(inertia=inertia, referencePosition=[0.3, 0.6, 0], referenceRotationMatrix=RotationMatrixZ(0.2),
                               gravity=[0, -9.81, 0], nodeType=exu.NodeType.RotationEulerParameters)
    pressures = mbs.AddNode(NodeGenericODE1(numberOfODE1Coordinates=2, referenceCoordinates=[0, 0],
                                            initialCoordinates=[2e6, 5e5]))
    mbs.AddObject(ObjectConnectorHydraulicActuatorSimple(markerNumbers=[mbs.AddMarker(MarkerBodyPosition(bodyNumber=ground, localPosition=[0, 0, 0])),
                  mbs.AddMarker(MarkerBodyPosition(bodyNumber=body, localPosition=[-0.1, -0.02, 0.01]))], nodeNumbers=[pressures],
                  offsetLength=0.4, strokeLength=0.6, chamberCrossSection0=1e-3, chamberCrossSection1=8e-4, hoseVolume0=1e-3,
                  hoseVolume1=1e-3, valveOpening0=0.5, valveOpening1=-0.3, actuatorDamping=1e3, oilBulkModulus=1e9,
                  nominalFlow=1e-5, systemPressure=1e7, tankPressure=1e5, useChamberVolumeChange=True))


jacobianMassMatrixDerivative = False #the tree of the comparisons with the system-wide Jacobian

def KinematicTree(mbs):
    """a kinematic tree of a revolute, a prismatic and a revolute joint with a branch, its links connected to the ground by
    a Cartesian and a rigid-body spring-damper and by a sphere contact with friction on MarkerKinematicTreeRigid: the
    Jacobian derivative and dv/dq of the marker (#3216); the tree itself numerical"""
    ground = mbs.CreateGround()
    node = mbs.AddNode(NodeGenericODE2(referenceCoordinates=[0]*4, initialCoordinates=[0.3, 0.1, -0.4, 0.2],
                                       initialCoordinates_t=[0]*4, numberOfODE2Coordinates=4))
    tree = mbs.AddObject(ObjectKinematicTree(nodeNumber=node, jointTypes=[exu.JointType.RevoluteZ, exu.JointType.PrismaticX,
                         exu.JointType.RevoluteY, exu.JointType.RevoluteX], linkParents=[-1, 0, 1, 0],
                         jointTransformations=exu.Matrix3DList([np.eye(3), RotationMatrixY(0.2), RotationMatrixX(0.3), np.eye(3)]),
                         jointOffsets=exu.Vector3DList([[0, 0, 0], [0.4, 0, 0], [0.2, 0.05, 0], [0, 0.3, 0]]),
                         linkInertiasCOM=exu.Matrix3DList([np.eye(3)*0.01]*4), linkCOMs=exu.Vector3DList([[0.1, 0, 0]]*4),
                         linkMasses=[1, 1, 1, 1], gravity=[0, -9.81, 0],
                         jacobianMassMatrixDerivative=jacobianMassMatrixDerivative)) #the system-wide Jacobian has no d(M q_tt)/dq
    markers = [mbs.AddMarker(MarkerKinematicTreeRigid(objectNumber=tree, linkNumber=i, localHT=exu.HT(translation=[0.1, 0.02*i, 0.03])))
               for i in [2, 3]]
    mGround = [mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground, localHT=exu.HT(translation=p))) for p in [[0.7, 0.2, 0.1], [0.1, 0.5, -0.2]]]
    mbs.AddObject(CartesianSpringDamper(markerNumbers=[mGround[0], markers[0]], stiffness=[1e3, 2e3, 3e3]))
    mbs.AddObject(RigidBodySpringDamper(markerNumbers=[mGround[1], markers[1]], stiffness=np.diag([1e3, 2e3, 3e3, 10, 20, 30]),
                                        damping=np.diag([10, 20, 30, 5, 5, 5])))
    mSphere = mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground, localHT=exu.HT(translation=[0.6, 0.0, -1.])))
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=4, initialCoordinates=[0, 0, 0, 0]))
    mbs.AddObject(ObjectContactSphereSphere(markerNumbers=[mSphere, markers[0]], nodeNumber=nData, spheresRadii=[1.1, 0.1],
                                            contactStiffness=1e4, contactDamping=10, dynamicFriction=0.3,
                                            frictionProportionalZone=1e-2))


def FreeBodiesLieGroup(mbs):
    """free rigid bodies on the Lie group node, with and without a center of mass off the node: the bodies' own Jacobian
    in closed form (#3217)"""
    for (i, bodyInertia) in enumerate([inertia, inertia.Translated([0.05, -0.02, 0.01])]):
        mbs.CreateRigidBody(inertia=bodyInertia, referencePosition=[0.3*i, 0.1*i, 0],
                            referenceRotationMatrix=RotationMatrixZ(0.3 + 0.4*i) @ RotationMatrixX(0.2),
                            initialAngularVelocity=[1, -2, 3], gravity=[0, -9.81, 0], nodeType=exu.NodeType.RotationRotationVector)


def TorqueSpringsLieGroup(mbs):
    """two rigid bodies on the Lie group node, turned by up to 1 rad, linked by spring-dampers with stiff rotations: the
    derivative of G^T torque by the local rotation increment of the composition, which an additive change of the
    rotation vector misses by its tangent operator (#4332)"""
    ground = mbs.CreateGround()
    bodies = [mbs.CreateRigidBody(inertia=inertia, referencePosition=[0.3*(i + 1), 0.01*i, 0],
                                  referenceRotationMatrix=RotationMatrixZ(0.5 + 0.3*i) @ RotationMatrixX(0.4) @ RotationMatrixY(0.3*i),
                                  gravity=[0, -9.81, 0], nodeType=exu.NodeType.RotationRotationVector) for i in range(2)]
    for (i, intrinsic) in enumerate([False, True]):
        mbs.CreateRigidBodySpringDamper(itemNumbers=[[ground, bodies[0]], bodies][i], localPosition0=[0, 0.1, 0], localPosition1=[0, 0.05, 0],
                                        stiffness=np.diag([1e3, 2e3, 3e3, 1e3, 2e3, 3e3]), damping=np.diag([20, 20, 20, 10, 10, 10]),
                                        useIntrinsicFormulation=intrinsic)
    mbs.CreateTorsionalSpringDamper(itemNumbers=bodies, position=[0.45, 0.01, 0], axis=[0.2, 0.1, 1],
                                    stiffness=2e3, damping=20)


femCache = {}

def FFRFreducedOrder(mbs, nodeType=exu.NodeType.RotationEulerParameters):
    """ObjectFFRFreducedOrder of the netgen test mesh with four Hurty-Craig-Bampton modes, turning, hung at its left
    face by a spring-damper: the stiffness, damping and quadratic velocity terms of the object's own Jacobian (#3212)"""
    from exudyn.FEM import FEMmodel, HCBstaticModeSelection, ObjectFFRFreducedOrderInterface
    if 'fem' not in femCache:
        fem = FEMmodel()
        fem.LoadFromFile(os.path.join(os.path.dirname(__file__), '../TestModels/testData/netgenTestMesh'), mode='NPZ')
        nodesLeft = fem.GetNodesInPlane([0, 0, 0], [-1, 0, 0])
        weightsLeft = fem.GetNodeWeightsFromSurfaceAreas(nodesLeft)
        fem.ComputeHurtyCraigBamptonModes(interfaces=[fem.GetInterface(nodesLeft, weightsLeft)], nEigenModes=4, useSparseSolver=False, computationMode=HCBstaticModeSelection.RBE2)
        femCache['fem'] = (fem, nodesLeft, weightsLeft)
    (fem, nodesLeft, weightsLeft) = femCache['fem']
    cms = ObjectFFRFreducedOrderInterface(fem, rigidBodyNodeType=nodeType)
    ffrf = cms.AddObjectFFRFreducedOrder(mbs, positionRef=[0.1, 0.2, 0], rotationMatrixRef=RotationMatrixZ(0.3) @ RotationMatrixX(0.2),
                                         initialAngularVelocity=[1, 2, 5], gravity=[0, -9.81, 0],
                                         stiffnessProportionalDamping=1e-3)
    ground = mbs.CreateGround()
    mLeft = mbs.AddMarker(MarkerSuperElementPosition(bodyNumber=ffrf['oFFRFreducedOrder'], meshNodeNumbers=np.array(nodesLeft),
                                                     weightingFactors=weightsLeft))
    mGround = mbs.AddMarker(MarkerBodyPosition(bodyNumber=ground, localPosition=[0.1, 0.2, 0]))
    mbs.AddObject(CartesianSpringDamper(markerNumbers=[mGround, mLeft], stiffness=[1e4]*3))


def FreeBodies(mbs):
    """free rigid bodies on Euler parameters and on Tait-Bryan angles, with and without a center of mass off the
    reference point, and 2D rigid bodies with a center of mass: the gyroscopic and centrifugal terms of the bodies' own
    Jacobian (#3209, #3210)"""
    shifted = inertia.Translated([0.05, -0.02, 0.01])
    for (i, nodeType) in enumerate([exu.NodeType.RotationEulerParameters, exu.NodeType.RotationRxyz]*2):
        mbs.CreateRigidBody(inertia=shifted if i >= 2 else inertia, referencePosition=[0.3*i, 0.1*i, 0],
                            referenceRotationMatrix=RotationMatrixZ(0.3*i) @ RotationMatrixX(0.2),
                            gravity=[0, -9.81, 0], nodeType=nodeType)
    for i in range(2): #2D bodies with a center of mass off the node (#3210)
        node = mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[0.2*i, 1, 0.3 + 0.4*i]))
        mbs.AddObject(ObjectRigidBody2D(nodeNumber=node, mass=2., inertia=0.1,
                                        centerOfMass=[0.05, -0.03*(i + 1)]))


def ContactCurveCircles(mbs, contactModel=1):
    """ObjectContactCurveCircles on a 2D curve body, a straight and a cubic segment, its marker off the node, and two 2D
    rigid bodies as circles, one on a marker off its node, with damping and friction: the Jacobian by automatic
    differentiation of the forces on the regions of the data node, through the markers"""
    def Body(position, mass=1.):
        node = mbs.AddNode(NodeRigidBody2D(referenceCoordinates=position))
        return mbs.AddObject(ObjectRigidBody2D(nodeNumber=node, mass=mass, inertia=0.01))
    curve = Body([0, 0, 0.05], mass=5.)
    circles = [Body([0.25, 0.07, 0.]), Body([-0.3, 0.07, 0.2])]
    mCurve = mbs.AddMarker(MarkerBodyRigid(bodyNumber=curve, localHT=exu.HT(translation=[0.02, 0.01, 0])))
    mCircles = [mbs.AddMarker(MarkerBodyRigid(bodyNumber=circles[0])),
                mbs.AddMarker(MarkerBodyRigid(bodyNumber=circles[1], localHT=exu.HT(translation=[0.05, 0, 0])))]
    #the exterior above: the segments from right to left; the second one cubic
    segments = exu.MatrixContainer(np.array([[0.48, -0.01, -0.02, -0.01], [-0.02, -0.01, -0.52, -0.01]]))
    slopes = exu.MatrixContainer(np.array([[0., 0.], [0.1, -0.1]]))
    #the regions of the data node, frozen as during a Newton iteration: [ua, ub] per region, 2 regions per circle
    regions = [0.3, 0.7, -1, -1, 1.35, 1.75, -1, -1]
    node = mbs.AddNode(NodeGenericData(initialCoordinates=regions, numberOfDataCoordinates=len(regions)))
    mbs.AddObject(ObjectContactCurveCircles(markerNumbers=[mCurve] + mCircles, nodeNumber=node, circlesRadii=[0.1, 0.1],
                                            segmentsData=segments, polynomialData=slopes, contactStiffness=1e4,
                                            contactDamping=10, dynamicFriction=0.3, frictionProportionalZone=0.1,
                                            contactModel=contactModel))


def ODE1Loads(mbs):
    """a load on an ODE1 coordinate and one on an ODE2 coordinate, both by user functions that read ODE1 coordinates,
    ODE2 coordinates and velocities, declared by AddODE1LoadDependencies and AddODE2LoadDependencies: the load
    Jacobians by all three (#1548); returns the declaration, made after Assemble"""
    nodeY = mbs.AddNode(NodeGenericODE1(referenceCoordinates=[0, 0], initialCoordinates=[0.3, -0.2],
                                        numberOfODE1Coordinates=2))
    mbs.AddObject(ObjectGenericODE1(nodeNumbers=[nodeY], systemMatrix=[[-1, 0.5], [-0.5, -2]], rhsVector=[0, 0]))
    nodeQ = mbs.AddNode(NodePoint(referenceCoordinates=[0, 0, 0], initialCoordinates=[0.1, 0.2, 0]))
    mbs.AddObject(MassPoint(nodeNumber=nodeQ, mass=2))
    def States(mbs):
        return (mbs.GetNodeOutput(nodeY, exu.OutputVariableType.Coordinates),
                mbs.GetNodeOutput(nodeQ, exu.OutputVariableType.Coordinates),
                mbs.GetNodeOutput(nodeQ, exu.OutputVariableType.Velocity))
    def UFloadODE1(mbs, t, load):
        (y, x, v) = States(mbs)
        return y[1]**2 + 3*x[0]*y[0] + 0.5*v[1]
    def UFloadODE2(mbs, t, load):
        (y, x, v) = States(mbs)
        return 5*y[0]*y[1] + x[1]**2 - 2*v[0]*y[1]
    markerY = mbs.AddMarker(MarkerNodeODE1Coordinate(nodeNumber=nodeY, coordinate=0))
    markerQ = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodeQ, coordinate=0))
    loads = [mbs.AddLoad(LoadCoordinate(markerNumber=markerY, loadUserFunction=UFloadODE1)),
             mbs.AddLoad(LoadCoordinate(markerNumber=markerQ, loadUserFunction=UFloadODE2))]
    def Declare():
        for load in loads:
            mbs.systemData.AddODE1LoadDependencies(load, mbs.systemData.GetNodeLTGODE1(nodeY))
            mbs.systemData.AddODE2LoadDependencies(load, mbs.systemData.GetNodeLTGODE2(nodeQ))
    return Declare


def EulerParameters(mbs):
    """two rigid bodies on Euler parameters, the constraint of their nodes alone"""
    for i in range(2):
        mbs.CreateRigidBody(inertia=inertia, referencePosition=[0.3*(i + 1), 0.01*i, 0],
                            referenceRotationMatrix=RotationMatrixZ(0.2*i) @ RotationMatrixX(0.1),
                            gravity=[0, -9.81, 0], nodeType=exu.NodeType.RotationEulerParameters)


eulerParameters = exu.NodeType.RotationEulerParameters
models = {'RigidBodies': RigidBodies, 'PointsAndContact': PointsAndContact, 'Cable': Cable, 'GenericDAE': GenericDAE,
          'Joints': Joints, 'Contacts': Contacts, 'EulerParameters': EulerParameters,
          'RigidBodiesEP': lambda mbs: RigidBodies(mbs, eulerParameters), 'JointsEP': lambda mbs: Joints(mbs, eulerParameters),
          'ContactsEP': lambda mbs: Contacts(mbs, eulerParameters), 'Hydraulic': Hydraulic, 'FreeBodies': FreeBodies,
          'ODE1Loads': ODE1Loads, 'KinematicTree': KinematicTree, 'FFRFreducedOrder': FFRFreducedOrder,
          'FFRFreducedOrderRxyz': lambda mbs: FFRFreducedOrder(mbs, exu.NodeType.RotationRxyz),
          'FreeBodiesLieGroup': FreeBodiesLieGroup, 'ContactsLieGroup': lambda mbs: Contacts(mbs, exu.NodeType.RotationRotationVector),
          'RigidBodiesLieGroup': lambda mbs: RigidBodies(mbs, exu.NodeType.RotationRotationVector),
          'TorqueSpringsLieGroup': TorqueSpringsLieGroup,
          'ContactCurveCircles': ContactCurveCircles, 'ContactCurveCirclesPoint': lambda mbs: ContactCurveCircles(mbs, contactModel=2)}


def Build(model):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    declare = models[model](mbs)
    mbs.Assemble()
    if declare is not None: #what a model declares after Assemble
        declare()
    return (SC, mbs)


def Jacobian(model, compute, systemWide=False, threads=1, sparse=False, velocities=False, reactionDerivative=False,
             coordinates=None, eulerParameterNorm=1.):
    """the system Jacobian of the solver after compute(solver, mbs), at the initial coordinates turned a little - the
    Euler parameters on the unit sphere, where the rotation Jacobians are exact, or at the norm eulerParameterNorm -
    and at zero velocities, or velocities of up to 0.5"""
    (SC, mbs) = Build(model)
    s = exu.SimulationSettings()
    s.linearSolver.solverType = exu.LinearSolverType.EigenSparse if sparse else exu.LinearSolverType.EXUdense
    s.parallel.numberOfThreads = threads
    s.parallel.multithreadedLowerLimitJacobians = 1
    s.timeIntegration.newton.numericalDifferentiation.doSystemWideDifferentiation = systemWide
    s.timeIntegration.newton.numericalDifferentiation.constraintReactionDerivative = reactionDerivative
    solver = exu.MainSolverImplicitSecondOrder()
    solver.InitializeSolver(mbs, s)
    q = np.array(mbs.systemData.GetODE2Coordinates())
    q = q + 0.01*np.cos(np.arange(len(q)))
    reference = np.array(mbs.systemData.GetODE2Coordinates(exu.ConfigurationType.Reference))
    for i in range(mbs.systemData.NumberOfNodes()):
        if mbs.GetNode(i)['nodeType'] == 'RigidBodyEP':
            rotation = np.array(mbs.systemData.GetNodeLTGODE2(i))[3:7]
            e = reference[rotation] + q[rotation]
            q[rotation] = eulerParameterNorm*e/np.linalg.norm(e) - reference[rotation]
    if coordinates is not None: #q changed by the caller, for differences
        q = coordinates(q)
    mbs.systemData.SetODE2Coordinates(q)
    mbs.systemData.SetODE2Coordinates_t(0.5*np.sin(np.arange(len(q))) if velocities else 0*q)
    nAE = len(mbs.systemData.GetAECoordinates())
    mbs.systemData.SetAECoordinates(100*np.sin(1. + np.arange(nAE))) #Lagrange multipliers for the reaction forces
    compute(solver, mbs)
    jacobian = solver.GetSystemJacobian()
    jacobian = np.array(jacobian.todense() if hasattr(jacobian, "todense") else jacobian) #a scipy matrix for a sparse solver, if scipy is there
    solver.FinalizeSolver(mbs, s)
    return jacobian


def ODE2(factors):
    def Compute(solver, mbs):
        solver.ComputeJacobianODE2RHS(mbs, scalarFactor_ODE2=factors[0], scalarFactor_ODE2_t=factors[1],
                                      scalarFactor_ODE1=factors[2], computeLoadsJacobian=2)
    return Compute


def ODE1(factors):
    def Compute(solver, mbs):
        solver.ComputeJacobianODE2RHS(mbs, scalarFactor_ODE2=0., scalarFactor_ODE2_t=0., scalarFactor_ODE1=0.) #sets the size, zero
        solver.ComputeJacobianODE1RHS(mbs, scalarFactor_ODE2=factors[0], scalarFactor_ODE2_t=factors[1], scalarFactor_ODE1=factors[2],
                                      computeLoadsJacobian=2)
    return Compute


def AE(solver, mbs):
    solver.ComputeJacobianODE2RHS(mbs, scalarFactor_ODE2=0., scalarFactor_ODE2_t=0., scalarFactor_ODE1=0.) #sets the size, zero
    solver.ComputeJacobianAE(mbs, scalarFactor_ODE2=1., scalarFactor_ODE2_t=1., scalarFactor_ODE1=1., velocityLevel=False)


#the accuracy of the numerical Jacobian: its step relativeEpsilon*max(minimumCoordinateSize, |q|) is that of the
#coordinates also for the velocities, which leaves an error of about 1e-5 of the damping of a stiff spring
tolerance = 1e-4

def Difference(local, numerical):
    """the largest difference relative to the largest entry"""
    return np.max(np.abs(local - numerical))/max(1., np.max(np.abs(numerical)))


@pytest.mark.parametrize('model', list(models))
@pytest.mark.parametrize('factors', [(1., 0., 0.), (0., 1., 0.), (0., 0., 1.)])
def test_theLocalODE2JacobianIsTheSystemWideOne(model, factors):
    local = Jacobian(model, ODE2(factors))
    numerical = Jacobian(model, ODE2(factors), systemWide=True)
    assert Difference(local, numerical) < tolerance, (model, factors, Difference(local, numerical))


@pytest.mark.parametrize('model', ['Contacts', 'ContactsEP', 'FreeBodies', 'KinematicTree', 'FFRFreducedOrder',
                                   'FFRFreducedOrderRxyz', 'FreeBodiesLieGroup', 'ContactsLieGroup', 'ContactCurveCircles',
                                   'ContactCurveCirclesPoint', 'RigidBodies', 'RigidBodiesEP', 'RigidBodiesLieGroup',
                                   'TorqueSpringsLieGroup'])
@pytest.mark.parametrize('factors', [(1., 0., 0.), (0., 1., 0.)])
def test_theConnectorJacobiansAreTheSystemWideOneAlsoAtVelocities(model, factors):
    local = Jacobian(model, ODE2(factors), velocities=True)
    numerical = Jacobian(model, ODE2(factors), systemWide=True, velocities=True)
    assert Difference(local, numerical) < tolerance, (model, factors, Difference(local, numerical))


@pytest.mark.parametrize('factors', [(1., 0., 0.), (0., 1., 0.)])
def test_theSpringDamperJacobiansAreTheSystemWideOneOffTheUnitSphere(factors):
    """the Euler parameters of norm 1 + 1e-4, as in the predictor of a step, and at velocities: the local angular
    velocity of the automatic differentiation is that of the marker, not A^T A omega_local (#4319)"""
    local = Jacobian('RigidBodiesEP', ODE2(factors), velocities=True, eulerParameterNorm=1. + 1e-4)
    numerical = Jacobian('RigidBodiesEP', ODE2(factors), systemWide=True, velocities=True, eulerParameterNorm=1. + 1e-4)
    assert Difference(local, numerical) < tolerance, (factors, Difference(local, numerical))


@pytest.mark.parametrize('model', ['GenericDAE', 'Hydraulic', 'ODE1Loads'])
@pytest.mark.parametrize('factors', [(1., 0., 0.), (0., 1., 0.), (0., 0., 1.)])
@pytest.mark.parametrize('velocities', [False, True])
def test_theLocalODE1JacobianIsTheSystemWideOne(model, factors, velocities):
    local = Jacobian(model, ODE1(factors), velocities=velocities)
    numerical = Jacobian(model, ODE1(factors), systemWide=True, velocities=velocities)
    assert np.max(np.abs(local)) > 0
    assert Difference(local, numerical) < tolerance, (model, factors, Difference(local, numerical))


@pytest.mark.parametrize('model', ['Joints', 'JointsEP', 'EulerParameters'])
def test_theReactionDerivativeIsTheDerivativeOfTheReactionForces(model):
    """constraintReactionDerivative adds -d(C_q^T lambda)/dq to the ODE2 rows of the right-hand side (#3201); compared
    with central differences of C_q^T lambda, C_q^T the ODE2-AE block of the constraint Jacobian"""
    withDerivative = Jacobian(model, ODE2((1., 0., 0.)), reactionDerivative=True)
    without = Jacobian(model, ODE2((1., 0., 0.)))
    def ReactionForces(change):
        jacobian = Jacobian(model, AE, coordinates=change)
        (SC, mbs) = Build(model)
        nODE2 = len(mbs.systemData.GetODE2Coordinates())
        nAE = len(mbs.systemData.GetAECoordinates())
        return (jacobian[:nODE2, -nAE:] @ (100*np.sin(1. + np.arange(nAE))), nODE2)
    (r0, nODE2) = ReactionForces(None)
    expected = np.zeros((nODE2, nODE2))
    epsilon = 1e-6
    for i in range(nODE2):
        def Shift(sign):
            def Change(q):
                q = q.copy(); q[i] += sign*epsilon; return q
            return Change
        expected[:, i] = -(ReactionForces(Shift(1))[0] - ReactionForces(Shift(-1))[0])/(2*epsilon)
    difference = (withDerivative - without)[:nODE2, :nODE2]
    assert np.max(np.abs(expected)) > 0
    assert np.max(np.abs(difference - expected))/np.max(np.abs(expected)) < tolerance


@pytest.mark.parametrize('model', ['Joints', 'JointsEP', 'EulerParameters'])
@pytest.mark.parametrize('sparse', [False, True])
def test_theConstraintJacobianIsTheSystemWideOne(model, sparse):
    analytic = Jacobian(model, AE, sparse=sparse)
    numerical = Jacobian(model, AE, systemWide=True, sparse=sparse)
    assert np.max(np.abs(analytic)) > 0
    assert Difference(analytic, numerical) < tolerance, (model, sparse, Difference(analytic, numerical))


@pytest.mark.parametrize('model', list(models))
@pytest.mark.parametrize('sparse', [False, True])
def test_theParallelODE2JacobianIsTheSerialOne(model, sparse):
    factors = (0.7, 0.3, 0.5)
    serial = Jacobian(model, ODE2(factors), sparse=sparse, velocities=True) #at velocities: the gyroscopic terms of the bodies
    parallel = Jacobian(model, ODE2(factors), threads=4, sparse=sparse, velocities=True)
    assert np.max(np.abs(serial)) > 0
    assert Difference(parallel, serial) < 1e-14, (model, sparse, Difference(parallel, serial))


@pytest.mark.parametrize('model', ['Joints', 'JointsEP', 'EulerParameters'])
@pytest.mark.parametrize('sparse', [False, True])
def test_theParallelConstraintJacobianIsTheSerialOne(model, sparse):
    serial = Jacobian(model, AE, sparse=sparse)
    parallel = Jacobian(model, AE, threads=4, sparse=sparse)
    assert np.max(np.abs(serial)) > 0
    assert Difference(parallel, serial) < 1e-14, (model, sparse, Difference(parallel, serial))


def test_theTreeJacobianHasTheDerivativeOfTheMassMatrixTimesTheAccelerations():
    """the ODE2 Jacobian of ObjectKinematicTree with jacobianMassMatrixDerivative minus the one without it is
    d(M q_tt)/dq, central differences of the mass matrix of the system times q_tt (#3211)"""
    global jacobianMassMatrixDerivative
    rng = np.random.default_rng(7)
    q_tt = None
    def WithAccelerations(solver, mbs):
        mbs.systemData.SetODE2Coordinates_tt(q_tt)
        ODE2((1., 0., 0.))(solver, mbs)
    (SC, mbs) = Build('KinematicTree')
    q_tt = rng.uniform(-2, 2, mbs.systemData.ODE2Size())
    jacobians = []
    for flag in [True, False]:
        jacobianMassMatrixDerivative = flag
        jacobians.append(Jacobian('KinematicTree', WithAccelerations))
    jacobianMassMatrixDerivative = False
    #central differences of M(q) q_tt, at the coordinates of Jacobian()
    (SC, mbs) = Build('KinematicTree')
    solver = exu.MainSolverImplicitSecondOrder()
    solver.InitializeSolver(mbs, exu.SimulationSettings())
    q = np.array(mbs.systemData.GetODE2Coordinates()) + 0.01*np.cos(np.arange(mbs.systemData.ODE2Size()))
    n = len(q)
    derivative = np.zeros((n, n))
    nTree = 4 #the coordinates of the tree come first
    for j in range(nTree):
        products = []
        for sign in [1, -1]:
            x = q.copy()
            x[j] += sign*1e-6
            mbs.systemData.SetODE2Coordinates(x)
            solver.ComputeMassMatrix(mbs)
            products.append(np.array(solver.GetSystemMassMatrix()) @ q_tt)
        derivative[:, j] = (products[0] - products[1])/2e-6
    solver.FinalizeSolver(mbs, exu.SimulationSettings())
    #the Jacobian of the right-hand side: minus that of the left-hand side
    difference = np.max(np.abs((jacobians[1] - jacobians[0])[:nTree, :nTree] - derivative[:nTree, :nTree]))
    assert difference < 1e-5*max(1., np.max(np.abs(derivative))), difference


@pytest.mark.parametrize('gravityOn', ['solid', 'rigid'])
def test_aConstantMassProportionalLoadAddsNothingToTheJacobian(gravityOn):
    """LoadMassProportional on ObjectSolidFEM does not depend on the coordinates and is not differentiated; on a rigid
    body with its center of mass off the reference point it is, and the Jacobian is that of the numerical derivative"""
    from exudyn.FEM import FEMmodel
    from exudyn.FEM.nonlinear import CreateSolidFEM
    jacobians = []
    for withLoad in [False, True]:
        SC = exu.SystemContainer()
        mbs = SC.AddSystem()
        material = mbs.AddMaterial(MaterialSolidBasic(youngsModulus=1e5, poissonsRatio=0.3, density=1000))
        fem = FEMmodel()
        fem.CreateBlockMesh(size=[1, 0.2, 0.2], divisions=[2, 1, 1], elementType='Tet4')
        [oMesh, nodes] = CreateSolidFEM(mbs, fem, material)
        body = mbs.CreateRigidBody(inertia=InertiaCuboid(1000, [0.4, 0.2, 0.1]).Translated([0.1, 0.05, 0]),
                                   referencePosition=[2, 0, 0], gravity=[0, 0, 0], create2D=False)
        if withLoad:
            target = oMesh if gravityOn == 'solid' else body
            mbs.AddLoad(LoadMassProportional(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=target)), loadVector=[0, -9.81, 2.]))
        mbs.Assemble()
        q = np.array(mbs.systemData.GetODE2Coordinates()) + 0.02*np.cos(np.arange(mbs.systemData.ODE2Size()))
        mbs.systemData.SetODE2Coordinates(q)
        s = exu.SimulationSettings()
        solver = exu.MainSolverImplicitSecondOrder()
        solver.InitializeSolver(mbs, s)
        solver.ComputeJacobianODE2RHS(mbs, scalarFactor_ODE2=1, scalarFactor_ODE2_t=0, scalarFactor_ODE1=0, computeLoadsJacobian=2)
        jacobians.append(np.array(solver.GetSystemJacobian()))
        solver.FinalizeSolver(mbs, s)
    nSolid = 3*len(nodes)
    difference = np.abs(jacobians[1] - jacobians[0])
    assert np.max(difference[:nSolid, :nSolid]) == 0.
    if gravityOn == 'rigid': #the load turns with the center of mass
        assert np.max(difference[nSolid:, nSolid:]) > 1e-3
