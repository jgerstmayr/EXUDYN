#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN test file
#
# Details:  The connector interface (#2745): connectors and constraints compute their forces and equations from the
#           kinematics of their markers, and their Jacobians by automatic differentiation of them. Models with the
#           connectors and constraints on it, on node markers and on body markers at offset points: the Jacobians
#           must be the numerical ones, and the reaction forces of the constraints C_q^T lambda without forming C_q.
#           That the results are those of the path of the marker data was checked while both existed (revision2026b
#           steps RG14.2.4 to RG14.2.10); the references of the test suite keep them.
#
# Usage:    pytest python/testing/test_connectorInterface.py
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-10-01
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import numpy as np
import pytest

import exudyn as exu
from exudyn.utilities import (ObjectGround, NodePoint, MassPoint, NodeRigidBodyEP, NodeRigidBodyRxyz, NodeRigidBodyRotVecLG, ObjectRigidBody,
                              NodeRigidBody2D, ObjectRigidBody2D, MarkerBodyPosition, MarkerNodePosition, SpringDamper,
                              CartesianSpringDamper, ObjectConnectorGravity, ObjectConnectorHydraulicActuatorSimple,
                              NodeGenericODE1, NodePointGround, MarkerNodeCoordinate, MarkerNodeRotationCoordinate,
                              CoordinateSpringDamper, RigidBodySpringDamper, LinearSpringDamper, TorsionalSpringDamper,
                              MarkerBodyRigid, MarkerNodeRigid, InertiaCuboid, RotXYZ2RotationMatrix, RotationMatrix2EulerParameters,
                              AngularVelocity2EulerParameters_t, ObjectJointSpherical, ObjectConnectorDistance,
                              ObjectJointRevolute2D, Force, ObjectConnectorCoordinate,
                              ObjectJointRevoluteZ, ObjectJointPrismaticX, ObjectJointPrismatic2D, ObjectJointGeneric,
                              NodePointSlope23, ObjectANCFBeam)

exu.special.userInterface.SuppressAll(True)


def AddSpringDamper(mbs, markers):
    mbs.AddObject(SpringDamper(markerNumbers=markers, referenceLength=0.15, stiffness=500, damping=3, force=0.7,
                               velocityOffset=0.1))


def AddCartesianSpringDamper(mbs, markers):
    mbs.AddObject(CartesianSpringDamper(markerNumbers=markers, stiffness=[500, 300, 200], damping=[3, 2, 1],
                                        offset=[0.15, 0.01, -0.02]))


def AddGravity(mbs, markers):
    mbs.AddObject(ObjectConnectorGravity(markerNumbers=markers, gravitationalConstant=1e-3, mass0=20, mass1=30,
                                         minDistanceRegularization=0.05))


def AddHydraulicActuator(mbs, markers):
    nPressures = mbs.AddNode(NodeGenericODE1(referenceCoordinates=[0, 0], initialCoordinates=[1e5, 2e5],
                                             numberOfODE1Coordinates=2))
    mbs.AddObject(ObjectConnectorHydraulicActuatorSimple(markerNumbers=markers, nodeNumbers=[nPressures],
                  offsetLength=0.1, strokeLength=0.2, chamberCrossSection0=1e-4, chamberCrossSection1=1e-4,
                  hoseVolume0=1e-3, hoseVolume1=1e-3, valveOpening0=0.1, valveOpening1=-0.1, actuatorDamping=10,
                  oilBulkModulus=1e8, nominalFlow=1e-6, systemPressure=2e6, tankPressure=0))


def AddCoordinateSpringDamper(mbs, markers):
    mbs.AddObject(CoordinateSpringDamper(markerNumbers=markers, stiffness=500, damping=3, offset=0.02))


def AddRigidBodySpringDamper(mbs, markers, intrinsic=False):
    stiffness = np.diag([500, 400, 300, 20, 30, 40])
    stiffness[0, 4] = stiffness[4, 0] = 10
    mbs.AddObject(RigidBodySpringDamper(markerNumbers=markers, stiffness=stiffness, damping=0.01*stiffness,
                                        offset=[0.15, 0.01, 0, 0.1, 0, 0], useIntrinsicFormulation=intrinsic,
                                        rotationMarker0=np.eye(3), rotationMarker1=RotXYZ2RotationMatrix([0.1, 0, 0.2])))


def AddLinearSpringDamper(mbs, markers):
    mbs.AddObject(LinearSpringDamper(markerNumbers=markers, stiffness=500, damping=3, axisMarker0=[0.6, 0.8, 0],
                                     offset=0.05, force=0.7, velocityOffset=0.1))


def AddTorsionalSpringDamper(mbs, markers):
    mbs.AddObject(TorsionalSpringDamper(markerNumbers=markers, stiffness=5, damping=0.03, offset=0.01, torque=0.002,
                                        rotationMarker1=RotXYZ2RotationMatrix([0, 0.2, 0])))


#each connector: the function adding it, whether it takes a length of zero, and whether both paths differentiate it the
#same way (analytically); if not, the legacy path differentiates numerically: the Jacobians agree to the accuracy of the
#numerical differentiation - on Rxyz nodes, whose numerical derivative has no normalization error of Euler
#parameters - and the implicit solutions to the Newton tolerance
connectors = {'SpringDamper': (AddSpringDamper, True, True),
              'CartesianSpringDamper': (AddCartesianSpringDamper, True, True),
              'Gravity': (AddGravity, False, False),
              'HydraulicActuatorSimple': (AddHydraulicActuator, False, False),
              'CoordinateSpringDamper': (AddCoordinateSpringDamper, True, True),
              'RigidBodySpringDamper': (AddRigidBodySpringDamper, False, False),
              'RigidBodySpringDamperIntrinsic': (lambda mbs, markers: AddRigidBodySpringDamper(mbs, markers, True), False, False),
              'LinearSpringDamper': (AddLinearSpringDamper, False, False),
              'TorsionalSpringDamper': (AddTorsionalSpringDamper, False, False)}
coordinateConnectors = ['CoordinateSpringDamper']
rigidConnectors = ['RigidBodySpringDamper', 'RigidBodySpringDamperIntrinsic', 'LinearSpringDamper', 'TorsionalSpringDamper']


def BuildCoordinateModel(connector, explicit=False, eulerParameters=True):
    """connectors on coordinate markers: coordinates of mass points and of rigid bodies, a ground node, and a rotation
    coordinate (the default functions of the markers)"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    addConnector = connectors[connector][0]
    nGround = mbs.AddNode(NodePointGround())
    mPrevious = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0))
    for i in range(4):
        if i % 2 == 0:
            n = mbs.AddNode(NodePoint(referenceCoordinates=[0.2*(i+1), 0, 0], initialCoordinates=[0.01, 0.02*i, 0],
                                      initialVelocities=[0.1, 0.1, 0.05*i]))
            mbs.AddObject(MassPoint(nodeNumber=n, mass=1))
            m0 = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=n, coordinate=0))
            m1 = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=n, coordinate=1))
        else:
            n = mbs.AddNode(NodeRigidBodyRxyz(referenceCoordinates=[0.2*(i+1), 0.01, 0, 0.3, 0.2, 0.1*i],
                                              initialVelocities=[0.1, 0.1, 0, 0.1, 0.2, 0.3]))
            inertia = InertiaCuboid(density=1000, sideLengths=[0.1, 0.05, 0.05])
            mbs.AddObject(ObjectRigidBody(nodeNumber=n, mass=inertia.Mass(), inertia=inertia.GetInertia6D()))
            m0 = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=n, coordinate=1))
            m1 = mbs.AddMarker(MarkerNodeRotationCoordinate(nodeNumber=n, rotationCoordinate=2))
        addConnector(mbs, [mPrevious, m0])
        mPrevious = m1
    addConnector(mbs, [mPrevious, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=1))])
    mbs.Assemble()
    return mbs


def BuildRigidModel(connector, explicit=False, eulerParameters=True):
    """connectors on rigid markers: a chain of rigid bodies with body markers at offset points, a node marker (the default
    functions of the markers) and the ground"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    addConnector = connectors[connector][0]
    oGround = mbs.AddObject(ObjectGround())
    mPrevious = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround, localHT=exu.HT(translation=[0, 0.01, 0])))
    inertia = InertiaCuboid(density=1000, sideLengths=[0.1, 0.05, 0.05])
    for i in range(3):
        angles = [0.3, 0.2, 0.1*i]
        if not eulerParameters:
            n = mbs.AddNode(NodeRigidBodyRxyz(referenceCoordinates=[0.2*(i+1), 0.01, 0] + angles,
                                              initialVelocities=[0, 0.1, 0, 0.1, 0.2, 0.3]))
        elif explicit:
            n = mbs.AddNode(NodeRigidBodyRotVecLG(referenceCoordinates=[0.2*(i+1), 0, 0] + angles,
                                                  initialVelocities=[0, 0.1, 0, 0.1, 0.2, 0.3]))
        else:
            ep = RotationMatrix2EulerParameters(RotXYZ2RotationMatrix(angles))
            n = mbs.AddNode(NodeRigidBodyEP(referenceCoordinates=[0.2*(i+1), 0.01, 0] + list(ep),
                                            initialVelocities=[0, 0.1, 0] + list(AngularVelocity2EulerParameters_t([0.1, 0.2, 0.3], ep))))
        b = mbs.AddObject(ObjectRigidBody(nodeNumber=n, mass=inertia.Mass(), inertia=inertia.GetInertia6D()))
        m0 = mbs.AddMarker(MarkerBodyRigid(bodyNumber=b, localHT=exu.HT(translation=[-0.05, 0.01, 0])))
        m1 = (mbs.AddMarker(MarkerNodeRigid(nodeNumber=n)) if i == 1 else
              mbs.AddMarker(MarkerBodyRigid(bodyNumber=b, localHT=exu.HT(translation=[0.05, 0.01, 0.02]))))
        addConnector(mbs, [mPrevious, m0])
        mPrevious = m1
    addConnector(mbs, [mPrevious, mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround, localHT=exu.HT(translation=[0.8, 0, 0])))])
    mbs.Assemble()
    return mbs


def Builder(connector):
    if connector in coordinateConnectors:
        return BuildCoordinateModel
    if connector in rigidConnectors:
        return BuildRigidModel
    return BuildModel


def BuildModel(connector, explicit=False, eulerParameters=True, zeroLength=True):
    """a chain of mass points and rigid bodies, a connector of zero length with and without relative velocity, and a
    marker on a 2D rigid body, whose Jacobian depends on the coordinates"""
    addConnector = connectors[connector][0]
    zeroLength = zeroLength and connectors[connector][1]
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    oGround = mbs.AddObject(ObjectGround())
    inertia = InertiaCuboid(density=1000, sideLengths=[0.1, 0.05, 0.05])
    mPrevious = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oGround))
    for i in range(4):
        if i % 2 == 0:
            n = mbs.AddNode(NodePoint(referenceCoordinates=[0.2*(i+1), 0, 0], initialCoordinates=[0.01, 0.02*i, 0],
                                      initialVelocities=[0, 0.1, 0.05*i]))
            mbs.AddObject(MassPoint(nodeNumber=n, mass=1))
            m0 = m1 = mbs.AddMarker(MarkerNodePosition(nodeNumber=n))
        else:
            A = RotXYZ2RotationMatrix([0.3, 0.2, 0.1*i])
            if not eulerParameters:
                n = mbs.AddNode(NodeRigidBodyRxyz(referenceCoordinates=[0.2*(i+1), 0.01, 0, 0.3, 0.2, 0.1*i],
                                                  initialVelocities=[0, 0.1, 0, 0.1, 0.2, 0.3]))
            elif explicit:
                n = mbs.AddNode(NodeRigidBodyRotVecLG(referenceCoordinates=[0.2*(i+1), 0, 0, 0.3, 0.2, 0.1*i],
                                                      initialVelocities=[0, 0.1, 0, 0.1, 0.2, 0.3]))
            else:
                ep = RotationMatrix2EulerParameters(A)
                n = mbs.AddNode(NodeRigidBodyEP(referenceCoordinates=[0.2*(i+1), 0.01, 0] + list(ep),
                                                initialVelocities=[0, 0.1, 0] + list(AngularVelocity2EulerParameters_t([0.1, 0.2, 0.3], ep))))
            b = mbs.AddObject(ObjectRigidBody(nodeNumber=n, mass=inertia.Mass(), inertia=inertia.GetInertia6D()))
            m0 = mbs.AddMarker(MarkerBodyPosition(bodyNumber=b, localPosition=[-0.05, 0.01, 0]))
            m1 = mbs.AddMarker(MarkerBodyPosition(bodyNumber=b, localPosition=[0.05, 0.01, 0.02]))
        addConnector(mbs, [mPrevious, m0])
        mPrevious = m1

    for k, velocity in enumerate([[0.1, -0.2, 0.3], [0, 0, 0]] if zeroLength else []):
        n = mbs.AddNode(NodePoint(referenceCoordinates=[1+k, 0, 0], initialVelocities=velocity))
        mbs.AddObject(MassPoint(nodeNumber=n, mass=1))
        addConnector(mbs, [mbs.AddMarker(MarkerBodyPosition(bodyNumber=oGround, localPosition=[1+k, 0, 0])),
                           mbs.AddMarker(MarkerNodePosition(nodeNumber=n))])

    n2D = mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[0.5, 0.3, 0.4], initialVelocities=[0.1, 0, 0.5]))
    b2D = mbs.AddObject(ObjectRigidBody2D(nodeNumber=n2D, mass=1, inertia=0.1))
    addConnector(mbs, [mbs.AddMarker(MarkerBodyPosition(bodyNumber=b2D, localPosition=[0.3, 0.05, 0])), mPrevious])
    mbs.Assemble()
    return mbs


def Jacobian(connector, numerical, factorODE2, factorODE2_t):
    """the system Jacobian at zero velocities - the Jacobian by automatic differentiation neglects dv/dq and domega/dq of
    the markers, which the numerical one contains -, on Tait-Bryan angles, whose numerical derivative has no
    normalization direction of Euler parameters, and without the connectors of zero length, whose direction the
    finite differences flip"""
    builder = Builder(connector)
    mbs = (BuildModel(connector, eulerParameters=False, zeroLength=False) if builder == BuildModel else
           builder(connector, eulerParameters=False))
    s = exu.SimulationSettings()
    s.timeIntegration.newton.numericalDifferentiation.doSystemWideDifferentiation = numerical
    solver = exu.MainSolverImplicitSecondOrder()
    solver.InitializeSolver(mbs, s)
    mbs.systemData.SetODE2Coordinates_t(0*mbs.systemData.GetODE2Coordinates_t())
    solver.ComputeJacobianODE2RHS(mbs, scalarFactor_ODE2=factorODE2, scalarFactor_ODE2_t=factorODE2_t)
    jacobian = np.array(solver.GetSystemJacobian())
    solver.FinalizeSolver(mbs, s)
    return jacobian


@pytest.mark.parametrize('connector', connectors)
@pytest.mark.parametrize('factors', [(1., 0.), (0., 1.), (0.7, 0.3)])
def test_theJacobianByADIsTheNumericalOne(connector, factors):
    numerical = Jacobian(connector, True, *factors)
    analytic = Jacobian(connector, False, *factors)
    assert np.abs(analytic - numerical).max() <= 1e-5 * np.abs(numerical).max() + 1e-7 #the noise of numerical differentiation


#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#constraints on the connector interface (#2745): equations as templates of the marker kinematics, C_q by automatic
#differentiation, the reaction forces without C_q
def BuildConstraintModel(kind):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    oGround = mbs.AddObject(ObjectGround())
    if kind == 'Coordinate': #mass points tied by coordinate constraints, to the ground and to each other with a factor
        nGround = mbs.AddNode(NodePointGround())
        mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0))
        nodes = [mbs.AddNode(NodePoint(referenceCoordinates=[0.2*i, 0, 0], initialVelocities=[0.1, 0.2*i, 0.3])) for i in range(3)]
        for n in nodes:
            mbs.AddObject(MassPoint(nodeNumber=n, mass=1))
            mbs.AddLoad(Force(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=n)), loadVector=[1, -9.81, 0.5]))
        mbs.AddObject(ObjectConnectorCoordinate(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[0], coordinate=1))]))
        for i in range(2):
            mbs.AddObject(ObjectConnectorCoordinate(markerNumbers=[mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[i], coordinate=1)),
                                                                   mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[i+1], coordinate=1+i))],
                                                    factor1=2., offset=0.01*i))
    elif kind in ['RevoluteZ', 'PrismaticX']: #a chain of rigid bodies; one joint with rotated marker frames
        inertia = InertiaCuboid(density=1000, sideLengths=[0.2, 0.05, 0.05])
        mPrevious = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround))
        Joint = ObjectJointRevoluteZ if kind == 'RevoluteZ' else ObjectJointPrismaticX
        for i in range(3):
            ep = RotationMatrix2EulerParameters(np.eye(3))
            n = mbs.AddNode(NodeRigidBodyEP(referenceCoordinates=[0.2*i+0.1, 0, 0] + list(ep),
                                            initialVelocities=[0.05, 0.1, 0] + list(AngularVelocity2EulerParameters_t([0, 0, 0.3], ep))))
            b = mbs.AddObject(ObjectRigidBody(nodeNumber=n, mass=inertia.Mass(), inertia=inertia.GetInertia6D()))
            rotation = RotXYZ2RotationMatrix([0.2, 0.1, 0.3]) if i == 1 else np.eye(3)
            mbs.AddObject(Joint(markerNumbers=[mPrevious, mbs.AddMarker(MarkerBodyRigid(bodyNumber=b, localHT=exu.HT(translation=[-0.1, 0, 0])))],
                                rotationMarker0=rotation, rotationMarker1=rotation))
            mPrevious = mbs.AddMarker(MarkerBodyRigid(bodyNumber=b, localHT=exu.HT(translation=[0.1, 0, 0])))
            mbs.AddLoad(Force(markerNumber=mbs.AddMarker(MarkerBodyPosition(bodyNumber=b)), loadVector=[1, -9.81*inertia.Mass(), 0.5]))
    elif kind == 'Generic': #a chain of rigid bodies with generic joints: rigid, revolute, universal with a free translation
        #in the frame of marker 0, a spherical one, and a revolute one with an offset (alternativeConstraints is refused, #3582)
        inertia = InertiaCuboid(density=1000, sideLengths=[0.2, 0.05, 0.05])
        mPrevious = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround))
        joints = [[1, 1, 1, 1, 1, 1], [1, 1, 1, 0, 1, 1], [1, 0, 1, 1, 0, 0], [1, 1, 1, 0, 0, 0], [1, 1, 1, 1, 1, 0]]
        for (i, axes) in enumerate(joints):
            ep = RotationMatrix2EulerParameters(np.eye(3))
            n = mbs.AddNode(NodeRigidBodyEP(referenceCoordinates=[0.2*i+0.1, 0, 0] + list(ep),
                                            initialVelocities=[0.05, 0.1, 0] + list(AngularVelocity2EulerParameters_t([0.1, 0, 0.3], ep))))
            b = mbs.AddObject(ObjectRigidBody(nodeNumber=n, mass=inertia.Mass(), inertia=inertia.GetInertia6D()))
            rotation = RotXYZ2RotationMatrix([0.2, 0.1, 0.3]) if i == 4 else np.eye(3)
            mbs.AddObject(ObjectJointGeneric(markerNumbers=[mPrevious, mbs.AddMarker(MarkerBodyRigid(bodyNumber=b, localHT=exu.HT(translation=[-0.1, 0, 0])))],
                                             constrainedAxes=axes,
                                             rotationMarker0=rotation, rotationMarker1=rotation))
            mPrevious = mbs.AddMarker(MarkerBodyRigid(bodyNumber=b, localHT=exu.HT(translation=[0.1, 0, 0])))
            mbs.AddLoad(Force(markerNumber=mbs.AddMarker(MarkerBodyPosition(bodyNumber=b)), loadVector=[1, -9.81*inertia.Mass(), 0.5]))
    elif kind == 'GenericSlopes': #two ANCF beams at a right angle, clamped and joined at the corner by generic joints
        #between slope nodes, whose rotation is the frame of their slopes (#2763)
        section = exu.BeamSection()
        section.stiffnessMatrix = np.diag([1000, 400, 400, 2, 3, 3])
        section.inertia = np.diag([0.02, 0.01, 0.01])
        section.massPerLength = 1
        nodes = [mbs.AddNode(NodePointSlope23(referenceCoordinates=p+slopes)) for (p, slopes) in
                 [([0, 0, 0], [0, 1, 0, 0, 0, 1]), ([0.3, 0, 0], [0, 1, 0, 0, 0, 1]), ([0.3, 0, 0], [-1, 0, 0, 0, 0, 1]), ([0.3, 0.3, 0], [-1, 0, 0, 0, 0, 1])]]
        for k in [0, 2]:
            mbs.AddObject(ObjectANCFBeam(nodeNumbers=[nodes[k], nodes[k+1]], length=0.3, sectionData=section))
        mbs.AddObject(ObjectJointGeneric(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround)), mbs.AddMarker(MarkerNodeRigid(nodeNumber=nodes[0]))]))
        mbs.AddObject(ObjectJointGeneric(markerNumbers=[mbs.AddMarker(MarkerNodeRigid(nodeNumber=nodes[1])), mbs.AddMarker(MarkerNodeRigid(nodeNumber=nodes[2]))],
                                         rotationMarker1=RotXYZ2RotationMatrix([0, 0, -0.5*np.pi])))
        mbs.AddLoad(Force(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=nodes[3])), loadVector=[0, 0, -1]))
    elif kind == 'Prismatic2D': #2D bodies sliding on each other, one with a free rotation
        mPrevious = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround))
        for i in range(3):
            n = mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[0.2*i+0.1, 0, 0], initialVelocities=[0.1, 0, 0.2*i]))
            b = mbs.AddObject(ObjectRigidBody2D(nodeNumber=n, mass=1, inertia=0.01))
            mbs.AddObject(ObjectJointPrismatic2D(markerNumbers=[mPrevious, mbs.AddMarker(MarkerBodyRigid(bodyNumber=b, localHT=exu.HT(translation=[-0.1, 0, 0])))],
                                                 constrainRotation=(i != 1)))
            mPrevious = mbs.AddMarker(MarkerBodyRigid(bodyNumber=b, localHT=exu.HT(translation=[0.1, 0, 0])))
            mbs.AddLoad(Force(markerNumber=mbs.AddMarker(MarkerBodyPosition(bodyNumber=b)), loadVector=[1, -9.81, 0]))
    elif kind == 'Revolute2D':
        mPrevious = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oGround))
        for i in range(3):
            n = mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[0.2*i+0.1, 0, 0], initialVelocities=[0, 0, 0.2*i]))
            b = mbs.AddObject(ObjectRigidBody2D(nodeNumber=n, mass=1, inertia=0.01))
            mbs.AddObject(ObjectJointRevolute2D(markerNumbers=[mPrevious, mbs.AddMarker(MarkerBodyPosition(bodyNumber=b, localPosition=[-0.1, 0, 0]))]))
            mPrevious = mbs.AddMarker(MarkerBodyPosition(bodyNumber=b, localPosition=[0.1, 0, 0]))
            mbs.AddLoad(Force(markerNumber=mbs.AddMarker(MarkerBodyPosition(bodyNumber=b)), loadVector=[0, -9.81, 0]))
    elif kind == 'SuperElement': #ObjectFFRFreducedOrder on Euler parameters, held at its faces by a generic joint on
        #MarkerSuperElementRigid, with a turned and shifted localHT, and a spherical joint on MarkerSuperElementPosition:
        #C_q along the Euler parameters of the reference frame
        import os
        from exudyn.FEM import FEMmodel, HCBstaticModeSelection, ObjectFFRFreducedOrderInterface
        from exudyn.utilities import MarkerSuperElementRigid, MarkerSuperElementPosition, HomogeneousTransformation
        fem = FEMmodel()
        fem.LoadFromFile(os.path.join(os.path.dirname(__file__), '../TestModels/testData/netgenTestMesh'), mode='NPZ')
        xRight = np.max(fem.GetNodePositionsAsArray()[:, 0])
        faces = [fem.GetNodesInPlane([0, 0, 0], [-1, 0, 0]), fem.GetNodesInPlane([xRight, 0, 0], [1, 0, 0])]
        weights = [fem.GetNodeWeightsFromSurfaceAreas(nodes) for nodes in faces]
        fem.ComputeHurtyCraigBamptonModes(interfaces=[fem.GetInterface(nodes, weights) for (nodes, weights) in zip(faces[:1], weights[:1])], nEigenModes=4, useSparseSolver=False, computationMode=HCBstaticModeSelection.RBE2)
        cms = ObjectFFRFreducedOrderInterface(fem, rigidBodyNodeType=exu.NodeType.RotationEulerParameters)
        ffrf = cms.AddObjectFFRFreducedOrder(mbs, positionRef=[0.1, 0.2, 0], rotationMatrixRef=RotXYZ2RotationMatrix([0.2, 0.1, 0.3]),
                                             gravity=[0, -9.81, 0])
        body = ffrf['oFFRFreducedOrder']
        mRigid = mbs.AddMarker(MarkerSuperElementRigid(bodyNumber=body, meshNodeNumbers=np.array(faces[0]), weightingFactors=weights[0],
                                                       localHT=HomogeneousTransformation(RotXYZ2RotationMatrix([0.3, -0.2, 0.1]), [0.02, 0.01, -0.03])))
        mbs.AddObject(ObjectJointGeneric(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround, localHT=exu.HT(translation=[0.1, 0.2, 0]))), mRigid],
                                         constrainedAxes=[1, 1, 1, 1, 0, 1]))
        mPosition = mbs.AddMarker(MarkerSuperElementPosition(bodyNumber=body, meshNodeNumbers=np.array(faces[1]), weightingFactors=weights[1]))
        mbs.AddObject(ObjectJointSpherical(markerNumbers=[mbs.AddMarker(MarkerBodyPosition(bodyNumber=oGround, localPosition=[0.1 + xRight, 0.2, 0])),
                                                          mPosition], constrainedAxes=[0, 1, 1]))
    else:
        #consistent initial positions: the distance constraint gets a gap of 0.05 between its markers
        inertia = InertiaCuboid(density=1000, sideLengths=[0.2, 0.05, 0.05])
        offset = 0.1 if kind == 'Spherical' else 0.075
        mPrevious = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oGround, localPosition=[0, 0.01, 0]))
        for i in range(3):
            ep = RotationMatrix2EulerParameters(np.eye(3))
            n = mbs.AddNode(NodeRigidBodyEP(referenceCoordinates=[0.2*i+0.1, 0, 0] + list(ep),
                                            initialVelocities=[0, 0.1, 0] + list(AngularVelocity2EulerParameters_t([0.1, 0.2, 0.3], ep))))
            b = mbs.AddObject(ObjectRigidBody(nodeNumber=n, mass=inertia.Mass(), inertia=inertia.GetInertia6D()))
            mBody = mbs.AddMarker(MarkerBodyPosition(bodyNumber=b, localPosition=[-offset, 0.01, 0]))
            if kind == 'Spherical':
                mbs.AddObject(ObjectJointSpherical(markerNumbers=[mPrevious, mBody], constrainedAxes=[1, 1, 1] if i != 1 else [1, 0, 1]))
            else:
                mbs.AddObject(ObjectConnectorDistance(markerNumbers=[mPrevious, mBody], distance=0.1-offset if i == 0 else 0.2-2*offset))
            mPrevious = mbs.AddMarker(MarkerBodyPosition(bodyNumber=b, localPosition=[offset, 0.01, 0]))
            mbs.AddLoad(Force(markerNumber=mbs.AddMarker(MarkerBodyPosition(bodyNumber=b)), loadVector=[0, 0, -9.81*inertia.Mass()]))
    mbs.Assemble()
    return mbs


constraintKinds = ['Spherical', 'Distance', 'Revolute2D', 'Coordinate', 'RevoluteZ', 'PrismaticX', 'Prismatic2D', 'Generic', 'GenericSlopes',
                   'SuperElement']


def PerturbedCoordinates(mbs):
    """the coordinates perturbed at random, the Euler parameters back on the unit sphere, where the Jacobians are
    defined; and the Euler parameter blocks (first index, reference values)"""
    rng = np.random.default_rng(1)
    q = mbs.systemData.GetODE2Coordinates() + 0.02*rng.standard_normal(len(mbs.systemData.GetODE2Coordinates()))
    eulerParameterBlocks = [(mbs.GetNodeODE2Index(i) + 3, np.array(mbs.GetNode(i)['referenceCoordinates'])[3:7])
                            for i in range(mbs.systemData.NumberOfNodes()) if mbs.GetNode(i)['nodeType'] == 'RigidBodyEP']
    for (k, reference) in eulerParameterBlocks:
        ep = q[k:k+4] + reference
        q[k:k+4] = ep/np.linalg.norm(ep) - reference
    return (q, eulerParameterBlocks)


def ConstraintJacobians(kind):
    """at perturbed coordinates and Lagrange multipliers: C_q of JacobianAE - by automatic differentiation, and along the
    Euler parameters from the equations at the frame moved along them (#3201) -, C_q by finite differences of the
    algebraic equations, and the block of the reaction forces in the ODE2 rows of JacobianAE, which has no part along
    the Euler parameters"""
    mbs = BuildConstraintModel(kind)
    s = exu.SimulationSettings()
    solver = exu.MainSolverImplicitSecondOrder()
    solver.InitializeSolver(mbs, s)
    (q, eulerParameterBlocks) = PerturbedCoordinates(mbs)
    rng = np.random.default_rng(1)
    n = len(q)
    nAE = len(mbs.systemData.GetAECoordinates())
    mbs.systemData.SetODE2Coordinates(q)
    mbs.systemData.SetAECoordinates(rng.standard_normal(nAE))
    jacobian0 = np.array(solver.GetSystemJacobian())  #ComputeJacobianAE adds to what the solver holds
    solver.ComputeJacobianAE(mbs, scalarFactor_ODE2=1., scalarFactor_ODE2_t=0., scalarFactor_ODE1=1., velocityLevel=False)
    jacobianAD = (np.array(solver.GetSystemJacobian()) - jacobian0)[-nAE:, :n]
    reactionJacobian = (np.array(solver.GetSystemJacobian()) - jacobian0)[:n, -nAE:]

    def Equations(qq):
        mbs.systemData.SetODE2Coordinates(qq)
        solver.ComputeAlgebraicEquations(mbs)
        return np.array(solver.GetSystemResidual())[-nAE:]
    h = 1e-6
    jacobianFD = np.array([(Equations(q + h*np.eye(n)[j]) - Equations(q - h*np.eye(n)[j]))/(2*h) for j in range(n)]).T
    mbs.systemData.SetODE2Coordinates(q)
    solver.FinalizeSolver(mbs, s)
    return jacobianAD, jacobianFD, reactionJacobian


def ConstraintNewtonResidual(kind, multipliers):
    """the ODE2 part of the static residual - with the reaction forces C_q^T lambda - at the perturbed coordinates of
    ConstraintJacobians and the given Lagrange multipliers"""
    mbs = BuildConstraintModel(kind)
    s = exu.SimulationSettings()
    solver = exu.MainSolverStatic()
    solver.InitializeSolver(mbs, s)
    (q, eulerParameterBlocks) = PerturbedCoordinates(mbs)
    mbs.systemData.SetODE2Coordinates(q)
    lam = multipliers(len(mbs.systemData.GetAECoordinates()))
    mbs.systemData.SetAECoordinates(lam)
    solver.ComputeNewtonResidual(mbs, s)
    residual = np.array(solver.GetSystemResidual())[:len(q)]
    solver.FinalizeSolver(mbs, s)
    return residual, lam


@pytest.mark.parametrize('kind', constraintKinds)
def test_theReactionForcesWithoutCqAreCqTimesLambda(kind):
    """the reaction forces, projected per marker without C_q, are the block of the reaction forces of JacobianAE times
    lambda - C_q^T without its part along the Euler parameters, which the marker Jacobians do not have (#3201)"""
    rng = np.random.default_rng(2)
    (residual0, zero) = ConstraintNewtonResidual(kind, lambda n: np.zeros(n))
    (residual, lam) = ConstraintNewtonResidual(kind, lambda n: rng.standard_normal(n))
    (jacobianAD, jacobianFD, reactionJacobian) = ConstraintJacobians(kind)
    reaction = residual - residual0
    assert np.abs(reaction).max() > 0.1
    reactionCq = reactionJacobian @ lam
    assert min(np.abs(reaction - reactionCq).max(), np.abs(reaction + reactionCq).max()) < 1e-12 * np.abs(reaction).max()


@pytest.mark.parametrize('kind', constraintKinds)
def test_theConstraintJacobianByADIsTheNumericalOne(kind):
    """C_q of JacobianAE against finite differences of the equations, along the Euler parameters too (#3201)"""
    (jacobianAD, jacobianFD, reactionJacobian) = ConstraintJacobians(kind)
    assert np.abs(jacobianFD).max() > 0.1
    assert np.abs(jacobianAD - jacobianFD).max() < 1e-6 * np.abs(jacobianFD).max()


def DropOnContact(kind, ballRigid, groundRigid):
    """a ball, a rigid body, dropped onto a ground sphere or triangle without friction, through rigid markers or
    markers without orientation; returns the position of the ball after the impact"""
    from exudyn.utilities import NodeGenericData, ObjectContactSphereSphere, ObjectContactSphereTriangle, LoadForceVector
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    oGround = mbs.AddObject(ObjectGround())
    r = 0.1
    inertia = InertiaCuboid(1000, [0.1, 0.12, 0.14])
    node = mbs.AddNode(NodeRigidBodyEP(referenceCoordinates=[0.02, 0.01, r + 0.05] + list(RotationMatrix2EulerParameters(RotXYZ2RotationMatrix([0.3, 0.2, 0.1]))),
                                       initialVelocities=[0.3, 0, 0] + list(AngularVelocity2EulerParameters_t([1, 2, 3], RotationMatrix2EulerParameters(RotXYZ2RotationMatrix([0.3, 0.2, 0.1]))))))
    oBall = mbs.AddObject(ObjectRigidBody(nodeNumber=node, mass=inertia.mass, inertia=inertia.GetInertia6D()))
    Marker = lambda rigid: MarkerBodyRigid if rigid else MarkerBodyPosition
    mBall = mbs.AddMarker(Marker(ballRigid)(bodyNumber=oBall))
    mbs.AddLoad(LoadForceVector(markerNumber=mBall, loadVector=[0, 0, -9.81*inertia.mass]))
    law = dict(contactStiffness=1e6, contactDamping=1e3, dynamicFriction=0)
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=4, initialCoordinates=[0, 0, 0, 0]))
    if kind == 'sphere':
        R = 1
        mGround = mbs.AddMarker(Marker(groundRigid)(bodyNumber=oGround, localPosition=[0.1, 0.1, -R]))
        mbs.AddObject(ObjectContactSphereSphere(markerNumbers=[mGround, mBall], nodeNumber=nData, spheresRadii=[R, r], **law))
    else:
        mGround = mbs.AddMarker(Marker(groundRigid)(bodyNumber=oGround))
        mbs.AddObject(ObjectContactSphereTriangle(markerNumbers=[mBall, mGround], nodeNumber=nData, sphereRadius=r,
                                                  trianglePoints=exu.Vector3DList([[-1, -1, 0], [1, -1, 0], [0, 1, 0]]), **law))
    mbs.Assemble()
    s = exu.SimulationSettings()
    s.timeIntegration.numberOfSteps = 400
    s.timeIntegration.endTime = 0.2
    s.solution.file.write = False
    s.timeIntegration.verboseMode = 0
    mbs.SolveDynamic(s)
    return np.array(mbs.GetNodeOutput(node, exu.OutputVariableType.Position))


@pytest.mark.parametrize('kind', ['sphere', 'triangle'])
def test_theContactsTakeMarkersWithoutOrientation(kind):
    """without friction a contact needs no torque: on markers without orientation - on either side of the spheres, on the
    sphere of the triangle contact, whose triangle is given in the frame of its marker - the ball moves as on rigid
    markers (#2745)"""
    reference = DropOnContact(kind, True, True)
    assert reference[2] > 0.09 #the ball bounced, it did not fall through
    cases = [(False, True), (True, False), (False, False)] if kind == 'sphere' else [(False, True)]
    for (ballRigid, groundRigid) in cases:
        assert np.abs(DropOnContact(kind, ballRigid, groundRigid) - reference).max() < 1e-12
