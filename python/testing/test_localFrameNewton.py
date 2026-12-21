#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN test file
#
# Details:  newton.modifiedNewtonInLocalFrame, the modified Newton with the kept Jacobian turned with the
#           local frames of the nodes and of the joints' equations: per node type and per joint, a chain
#           spins about the ground; in the local frame the kept Jacobian fits (nearly) all steps, so the run
#           needs far fewer Jacobians, with the same solution within the Newton tolerance. A node without a
#           frame is not transformed: the result is the same as with modified Newton.
#
# Usage:    pytest python/testing/test_localFrameNewton.py
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-17
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import numpy as np
import pytest

import exudyn as exu
from exudyn.utilities import (ObjectGround, NodeRigidBody2D, ObjectRigidBody2D, InertiaCuboid, NodePoint2DSlope1,
                              ObjectANCFCable2D, NodePointSlope1, ObjectANCFCable, NodePointSlope23, ObjectANCFBeam,
                              MarkerBodyPosition, MarkerNodePosition, ObjectJointRevolute2D, ObjectJointSpherical,
                              Force, NodePointGround, MarkerNodeCoordinate, CoordinateConstraint,
                              MaterialSolidNeoHooke, MarkerSuperElementPosition, MarkerBodyRigid, MarkerBodyMass,
                              LoadMassProportional, ObjectJournalBearing, ObjectJointRollingDisc, InertiaCylinder)


def Solve(mbs, localFrame, tEnd=0.5, stepSize=1e-3):
    """solve with generalized-alpha and modified Newton; returns the Newton iterations, the Jacobians and the final
    coordinates"""
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.timeIntegration.endTime = tEnd
    settings.timeIntegration.numberOfSteps = int(round(tEnd/stepSize))
    settings.timeIntegration.verboseMode = 0
    settings.solution.file.write = False
    settings.timeIntegration.newton.modifiedNewtonInLocalFrame = localFrame
    mbs.SolveDynamic(settings)
    solver = mbs.sys['dynamicSolver']
    return solver.it.newtonStepsCount, solver.it.newtonJacobiCount, mbs.systemData.GetODE2Coordinates()


def SpinningChain(nodeType, localFrame, nLinks=6, length=0.2, omega=2*np.pi):
    """a chain of nLinks bodies with springs at their ends, started straight and spinning about z around the
    ground point"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    oGround = mbs.AddObject(ObjectGround())
    w = np.array([0, 0, omega])
    bodies = []
    for i in range(nLinks):
        com = np.array([(i+0.5)*length, 0, 0])
        if nodeType == 'RigidBody2D':
            node = mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[com[0], 0, 0],
                                               initialVelocities=[0, omega*com[0], omega]))
            bodies.append(mbs.AddObject(ObjectRigidBody2D(nodeNumber=node, mass=0.4, inertia=0.4*length**2/12)))
        elif nodeType == 'Point':
            bodies.append(mbs.CreateMassPoint(referencePosition=com, mass=0.4, initialVelocity=np.cross(w, com)))
        else:
            bodies.append(mbs.CreateRigidBody(referencePosition=com, inertia=InertiaCuboid(1000., [length, 0.02, 0.02]),
                                              nodeType=nodeType, initialVelocity=np.cross(w, com),
                                              initialAngularVelocity=w))
    for i in range(nLinks):
        if nodeType == 'Point': #springs between the mass points; the first from the origin, half a link long
            mbs.CreateSpringDamper(itemNumbers=[oGround if i == 0 else bodies[i-1], bodies[i]],
                                   referenceLength=0.5*length if i == 0 else length, stiffness=1e4, damping=1.)
        else:
            mbs.CreateSpringDamper(itemNumbers=[oGround if i == 0 else bodies[i-1], bodies[i]],
                                   localPosition0=[0, 0, 0] if i == 0 else [0.5*length, 0, 0],
                                   localPosition1=[-0.5*length, 0, 0], referenceLength=0, stiffness=1e4, damping=1.)
    return Solve(mbs, localFrame)


def JointChain(joint, localFrame, nLinks=4, length=0.3, omega=4*np.pi):
    """a chain of nLinks rigid bodies (Euler parameters) connected by joints, spinning about z under gravity"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    previous = mbs.AddObject(ObjectGround())
    w = np.array([0, 0, omega])
    axes = [[0, 0, 1], [0, 1, 0], [1, 0, 0], [0, 1, 0]]
    for i in range(nLinks):
        com = np.array([(i+0.5)*length, 0, 0])
        body = mbs.CreateRigidBody(referencePosition=com, inertia=InertiaCuboid(2000., [length, 0.06, 0.06]),
                                   nodeType=exu.NodeType.RotationEulerParameters, initialVelocity=np.cross(w, com),
                                   initialAngularVelocity=w, gravity=[0, 0, -9.81])
        position = [i*length, 0, 0]
        if joint == 'RevoluteZ':
            mbs.CreateRevoluteJoint(itemNumbers=[previous, body], position=position, axis=axes[i], useGlobalFrame=True)
        elif joint == 'Spherical':
            mbs.CreateSphericalJoint(itemNumbers=[previous, body], position=position, useGlobalFrame=True)
        elif joint == 'Generic': #the free rotation about z at the ground, then about y
            mbs.CreateGenericJoint(itemNumbers=[previous, body], position=position, useGlobalFrame=True,
                                   constrainedAxes=[1, 1, 1, 1, 1, 0] if i == 0 else [1, 1, 1, 1, 0, 1])
        previous = body
    return Solve(mbs, localFrame)


def SlopeChain(nodeType, localFrame, nElements=4, length=1., omega=2*np.pi, hingeByCoordinates=False):
    """a flexible ANCF pendulum, hinged at its first node, spinning about z, under gravity in -y (2D) or -z (3D)"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    lElement = length/nElements
    nodes = []
    for i in range(nElements+1):
        x = i*lElement
        if nodeType == 'Point2DSlope1':
            nodes.append(mbs.AddNode(NodePoint2DSlope1(referenceCoordinates=[x, 0, 1, 0],
                                                       initialVelocities=[0, omega*x, 0, omega])))
        elif nodeType == 'PointSlope1':
            nodes.append(mbs.AddNode(NodePointSlope1(referenceCoordinates=[x, 0, 0, 1, 0, 0],
                                                     initialVelocities=[0, omega*x, 0, 0, omega, 0])))
        else:
            nodes.append(mbs.AddNode(NodePointSlope23(referenceCoordinates=[x, 0, 0, 0, 1, 0, 0, 0, 1],
                                                      initialVelocities=[0, omega*x, 0, -omega, 0, 0, 0, 0, 0])))
    for i in range(nElements):
        nodePair = [nodes[i], nodes[i+1]]
        if nodeType == 'Point2DSlope1':
            mbs.AddObject(ObjectANCFCable2D(nodeNumbers=nodePair, length=lElement, massPerLength=1.,
                                            bendingStiffness=2., axialStiffness=1e5))
        elif nodeType == 'PointSlope1':
            mbs.AddObject(ObjectANCFCable(nodeNumbers=nodePair, length=lElement, massPerLength=1.,
                                          bendingStiffness=2., axialStiffness=1e5))
        else:
            section = exu.BeamSection()
            section.stiffnessMatrix = np.diag([1e5, 1e4, 1e4, 5., 2., 2.])
            section.massPerLength = 1
            section.inertia = 1e-4*np.eye(3)
            mbs.AddObject(ObjectANCFBeam(nodeNumbers=nodePair, length=lElement, sectionData=section))
    oGround = mbs.AddObject(ObjectGround())
    markers = [mbs.AddMarker(MarkerBodyPosition(bodyNumber=oGround)), mbs.AddMarker(MarkerNodePosition(nodeNumber=nodes[0]))]
    if hingeByCoordinates: #the position coordinates of the first node held by CoordinateConstraint, its slope free
        mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
        for k in range(2 if nodeType == 'Point2DSlope1' else 3):
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[0], coordinate=k))]))
    elif nodeType == 'Point2DSlope1':
        mbs.AddObject(ObjectJointRevolute2D(markerNumbers=markers))
    else:
        mbs.AddObject(ObjectJointSpherical(markerNumbers=markers))
    gravity = [0, -9.81*lElement, 0] if nodeType == 'Point2DSlope1' else [0, 0, -9.81*lElement]
    for node in nodes:
        mbs.AddLoad(Force(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=node)), loadVector=gravity))
    return Solve(mbs, localFrame, tEnd=0.5)


@pytest.mark.parametrize('nodeType', ['RigidBody2D', exu.NodeType.RotationEulerParameters,
                                      exu.NodeType.RotationRotationVector, exu.NodeType.RotationRxyz])
def test_theLocalFrameKeepsTheJacobianOfASpinningChain(nodeType):
    iterationsModified, jacobiansModified, qModified = SpinningChain(nodeType, localFrame=False)
    iterations, jacobians, q = SpinningChain(nodeType, localFrame=True)
    assert jacobians == 1
    assert jacobians <= jacobiansModified
    assert iterations < 0.9*iterationsModified
    assert np.max(np.abs(q - qModified)) < 1e-6


@pytest.mark.parametrize('joint', ['RevoluteZ', 'Spherical', 'Generic'])
def test_theJointEquationsTurnWithTheirMarkers(joint):
    iterationsModified, jacobiansModified, qModified = JointChain(joint, localFrame=False)
    iterations, jacobians, q = JointChain(joint, localFrame=True)
    assert jacobians <= 0.2*jacobiansModified
    assert np.max(np.abs(q - qModified)) < 1e-6


@pytest.mark.parametrize('nodeType', ['Point2DSlope1', 'PointSlope1', 'PointSlope23'])
def test_theSlopeNodesTurnWithTheirSlopes(nodeType):
    iterationsModified, jacobiansModified, qModified = SlopeChain(nodeType, localFrame=False)
    iterations, jacobians, q = SlopeChain(nodeType, localFrame=True)
    assert jacobians <= 0.1*jacobiansModified
    assert iterations < iterationsModified
    assert np.max(np.abs(q - qModified)) < 1e-6


def test_aNodeWithoutAFrameIsNotTransformed():
    iterationsModified, jacobiansModified, qModified = SpinningChain('Point', localFrame=False)
    iterations, jacobians, q = SpinningChain('Point', localFrame=True)
    assert (iterations, jacobians) == (iterationsModified, jacobiansModified)
    assert np.array_equal(q, qModified)


@pytest.mark.parametrize('useModifiedNewton', [True, False])
def test_theLocalFrameActsOnlyWithModifiedNewton(useModifiedNewton):
    """with useModifiedNewton=False the local frame has no effect: full Newton, a Jacobian in every iteration"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    node = mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[0.1, 0, 0], initialVelocities=[0, 1, 10]))
    mbs.AddObject(ObjectRigidBody2D(nodeNumber=node, mass=1, inertia=0.1))
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.timeIntegration.endTime = 0.1
    settings.timeIntegration.numberOfSteps = 100
    settings.timeIntegration.verboseMode = 0
    settings.solution.file.write = False
    settings.timeIntegration.newton.useModifiedNewton = useModifiedNewton
    settings.timeIntegration.newton.modifiedNewtonInLocalFrame = True
    mbs.SolveDynamic(settings)
    it = mbs.sys['dynamicSolver'].it
    if useModifiedNewton:
        assert it.newtonJacobiCount == 1
    else:
        assert it.newtonJacobiCount == it.newtonStepsCount


def test_aCoordinateConstraintKeepsOnlyTheBlocksItActsOn():
    """the position of the first node held by CoordinateConstraint: its position block gets no frame, its slope and
    the other nodes keep theirs (#4265)"""
    iterationsModified, jacobiansModified, qModified = SlopeChain('Point2DSlope1', localFrame=False, hingeByCoordinates=True)
    iterations, jacobians, q = SlopeChain('Point2DSlope1', localFrame=True, hingeByCoordinates=True)
    assert jacobians <= 0.1*jacobiansModified
    assert np.max(np.abs(q - qModified)) < 1e-6


def test_aNodeDrivenByCoordinateConstraintsGetsNoFrame():
    """a hub body turned by CoordinateConstraint on its angle, a spinning chain attached: not more Jacobians than
    modified Newton (#4265)"""
    def Model(localFrame):
        SC = exu.SystemContainer()
        mbs = SC.AddSystem()
        mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
        omega = 2*np.pi
        hub = mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[0, 0, 0], initialVelocities=[0, 0, omega]))
        oHub = mbs.AddObject(ObjectRigidBody2D(nodeNumber=hub, mass=1, inertia=0.1))
        for k in range(3):
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=hub, coordinate=k))],
                                               offsetUserFunction=(lambda mbs, t, itemNumber, lOffset: omega*t) if k == 2 else 0))
        previous, length = oHub, 0.2
        for i in range(4):
            x = (i + 0.5)*length
            node = mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[x, 0, 0], initialVelocities=[0, omega*x, omega]))
            body = mbs.AddObject(ObjectRigidBody2D(nodeNumber=node, mass=0.4, inertia=0.4*length**2/12))
            mbs.CreateSpringDamper(itemNumbers=[previous, body], localPosition0=[0 if i == 0 else 0.5*length, 0, 0],
                                   localPosition1=[-0.5*length, 0, 0], referenceLength=0, stiffness=1e4, damping=1.)
            previous = body
        return Solve(mbs, localFrame)
    iterationsModified, jacobiansModified, qModified = Model(False)
    iterations, jacobians, q = Model(True)
    assert jacobians <= jacobiansModified
    assert np.max(np.abs(q - qModified)) < 1e-6


def SpinningOnAFixedFrame(connector, localFrame):
    """a body spinning against a frame fixed in space: a journal in its bearing on the ground, or a disc rolling on the
    ground plane, also with a pendulum on a revolute joint at its center"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    oGround = mbs.AddObject(ObjectGround())
    mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround))
    if connector == 'JournalBearing':
        node = mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[0, 0, 0], initialVelocities=[0, 0, 100]))
        journal = mbs.AddObject(ObjectRigidBody2D(nodeNumber=node, mass=10., inertia=1e-3))
        mbs.AddLoad(LoadMassProportional(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=journal)), loadVector=[0, -9.81, 0]))
        mbs.AddObject(ObjectJournalBearing(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=journal)), mGround],
                                           journalRadius=0.02-1e-4, bearingRadius=0.02, bearingLength=0.01,
                                           viscosity=0.04, contactStiffness=1e8))
        return Solve(mbs, localFrame)
    r = 0.2
    disc = mbs.CreateRigidBody(referencePosition=[0, 0, r], inertia=InertiaCylinder(1000., 0.05, r, axis=0),
                               nodeType=exu.NodeType.RotationEulerParameters, initialVelocity=[0, -2, 0],
                               initialAngularVelocity=[2/r, 0, 0], gravity=[0, 0, -9.81])
    mbs.AddObject(ObjectJointRollingDisc(markerNumbers=[mGround, mbs.AddMarker(MarkerBodyRigid(bodyNumber=disc))],
                                         discRadius=r, discAxis=[1, 0, 0], planeNormal=[0, 0, 1]))
    if connector == 'RollingDiscWithPendulum': #a pendulum on a revolute joint at the center of the disc
        pendulum = mbs.CreateRigidBody(referencePosition=[0.05, 0.05, r], inertia=InertiaCuboid(1000., [0.02, 0.1, 0.02]),
                                       nodeType=exu.NodeType.RotationEulerParameters, initialVelocity=[0, -2, 0],
                                       gravity=[0, 0, -9.81])
        mbs.CreateRevoluteJoint(itemNumbers=[disc, pendulum], position=[0.05, 0, r], axis=[1, 0, 0], useGlobalFrame=True)
    return Solve(mbs, localFrame)


@pytest.mark.parametrize('connector', ['JournalBearing', 'RollingDisc', 'RollingDiscWithPendulum'])
def test_theNodesOfARollingDiscOrAJournalGetNoFrame(connector):
    """ObjectJournalBearing and ObjectJointRollingDisc act in a frame fixed in space, against which their body spins:
    its nodes get no frame, so the run is that of modified Newton; joints on such a node take no rotation from it"""
    iterationsModified, jacobiansModified, qModified = SpinningOnAFixedFrame(connector, localFrame=False)
    iterations, jacobians, q = SpinningOnAFixedFrame(connector, localFrame=True)
    assert jacobians <= jacobiansModified
    assert np.max(np.abs(q - qModified)) < 1e-6
    if connector != 'RollingDiscWithPendulum': #no other node with a frame
        assert (iterations, jacobians) == (iterationsModified, jacobiansModified)
        assert np.array_equal(q, qModified)


def SolidRotor(localFrame,linearKinematics=False, joint=False, twoObjects=False, omega=50.):
    """a bar of Hex8 elements (ObjectSolidFEM) spinning about z: free about its center, or held at the face x = 0 by a
    spherical joint on MarkerSuperElementPosition; twoObjects: the two halves as two objects on shared nodes"""
    from exudyn.FEM import FEMmodel
    from exudyn.FEM.nonlinear import CreateSolidFEM
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    fem = FEMmodel()
    x0 = 0. if joint else -0.5
    fem.CreateBlockMesh(size=[1., 0.1, 0.1], divisions=[4, 1, 1], elementType='Hex8',
                        transformation=exu.HT(translation=[x0, -0.05, -0.05]))
    material = MaterialSolidNeoHooke(density=1000., youngsModulus=2e7, poissonsRatio=0.3)
    if twoObjects:
        fem.AddElementSet('first', [0, 1])
        fem.AddElementSet('second', [2, 3])
        [oMesh, nodes] = CreateSolidFEM(mbs, fem, material, elementSet='first')
        CreateSolidFEM(mbs, fem, material, elementSet='second', nodeNumbers=nodes)
    else:
        [oMesh, nodes] = CreateSolidFEM(mbs, fem, material, linearKinematics=linearKinematics)
    for (node, position) in zip(nodes, fem.GetNodePositionsAsArray()):
        mbs.SetNodeParameter(node, 'initialVelocities', list(np.cross([0, 0, omega], position)))
    if joint:
        face = fem.GetNodesInPlane([0, 0, 0], [1, 0, 0])
        mFace = mbs.AddMarker(MarkerSuperElementPosition(bodyNumber=oMesh, meshNodeNumbers=face,
                                                         weightingFactors=[1/len(face)]*len(face)))
        mbs.AddObject(ObjectJointSpherical(markerNumbers=[mbs.AddMarker(MarkerBodyPosition(bodyNumber=mbs.AddObject(ObjectGround()))), mFace]))
    return Solve(mbs, localFrame, tEnd=0.2)


@pytest.mark.parametrize('case', ['free', 'joint', 'twoObjects'])
def test_theNodesOfASolidMeshTurnWithTheMesh(case):
    """ObjectSolidFEM gives its point nodes a frame; a marker on its mesh nodes takes their mean rotation"""
    options = dict(joint=(case == 'joint'), twoObjects=(case == 'twoObjects'))
    iterationsModified, jacobiansModified, qModified = SolidRotor(False, **options)
    iterations, jacobians, q = SolidRotor(True, **options)
    assert jacobians <= 2
    assert jacobians <= 0.1*jacobiansModified
    assert np.max(np.abs(q - qModified)) < 1e-6


def test_aSolidMeshWithLinearKinematicsGivesNoFrame():
    """the Jacobian of linearKinematics is constant in the fixed frame: no frame, the same as modified Newton"""
    iterationsModified, jacobiansModified, qModified = SolidRotor(False, linearKinematics=True)
    iterations, jacobians, q = SolidRotor(True, linearKinematics=True)
    assert (iterations, jacobians) == (iterationsModified, jacobiansModified)
    assert np.array_equal(q, qModified)
