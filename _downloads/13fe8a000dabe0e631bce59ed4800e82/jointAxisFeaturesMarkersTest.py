#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  JointAxisFeatures of joints given by rigid markers in itemNumbers: the joint coordinate between two markers
#           (MarkerRelativeRotationCoordinate, MarkerRelativeTranslationCoordinate). A pendulum on a revolute joint
#           and a slider on a prismatic joint, each built with the bodies and with markers (a MarkerBodyRigid turned
#           against the joint frame, a MarkerNodeRigid), give the same motion; a reduced flexible rotor
#           (ObjectFFRFreducedOrder) on a revolute joint at a MarkerSuperElementRigid, with a spring, a limit and a
#           torque, whose joint coordinate follows the rotation of its marker. The relative coordinate markers between
#           the MarkerKinematicTreeRigid of a kinematic tree are its joint coordinates, and springs on them act on its
#           joints. A disc on a revolute joint with axisFeatures turns twice, measured over the turns by SensorMarker
#           with Coordinates on the joint coordinate marker and by SensorObject with RotationVector on the joint.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-04
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import os
import exudyn as exu
from exudyn.utilities import * #includes itemInterface, rigidBodyUtilities and JointAxisFeatures
from exudyn.FEM import *
from exudyn.misc.mainSystemExtensions import AddJointAxisFeatures
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)
errors = 0
def Check(condition, text):
    global errors
    if not condition:
        errors += 1
        exu.Print('FAILED:', text)

def Settings(tEnd, h):
    simulationSettings = exu.SimulationSettings()
    simulationSettings.timeIntegration.numberOfSteps = int(round(tEnd/h))
    simulationSettings.timeIntegration.endTime = tEnd
    simulationSettings.timeIntegration.verboseMode = 0
    simulationSettings.timeIntegration.newton.relativeTolerance = 1e-10 #the switches of friction and limits amplify the differences of the iterations of bodies and markers
    simulationSettings.solution.file.write = False
    simulationSettings.solution.sensors.writePeriod = h
    return simulationSettings

#1) rigid bodies: the same joint by the bodies and by markers
inertia = InertiaCuboid(density=1000, sideLengths=[0.6, 0.1, 0.1])
pendulumAxis = JointAxisFeatures(stiffness=20, damping=0.5, offset=0.3, limitsUpper=0.4, limitsStiffness=1e4,
                                 dynamicFriction=0.2, stickingStiffness=1e4, stickingDamping=10)
sliderAxis = JointAxisFeatures(stiffness=200, damping=2, limitsLower=-0.05, limitsUpper=0.05, limitsStiffness=1e5)
smoothAxes = [JointAxisFeatures(stiffness=20, damping=0.5, offset=0.3), JointAxisFeatures(stiffness=200, damping=2)]
def RigidModel(useMarkers, axes):
    """a pendulum about z at [0,0,0] and a slider along x with a force, with the features axes of the two joints; returns the
    joint coordinates over time"""
    (pendulumAxis, sliderAxis) = axes
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    oGround = mbs.CreateGround()
    oPendulum = mbs.CreateRigidBody(inertia=inertia, referencePosition=[0.3, 0, 0], initialAngularVelocity=[0, 0, 6],
                                    initialVelocity=[0, 1.8, 0], gravity=[0, -9.81, 0])
    oSlider = mbs.CreateRigidBody(inertia=inertia, referencePosition=[0, 1, 0], initialVelocity=[-0.5, 0, 0],
                                  nodeType=exu.NodeType.RotationRotationVector)
    mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=oSlider)), loadVector=[-15, 0, 0]))
    if useMarkers: #a marker turned about x against the joint frame, and the node of the slider
        mPendulum = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oPendulum, localHT=exu.HT(rotation=RotationMatrixX(0.7), translation=[-0.3, 0, 0])))
        oRevolute = mbs.CreateRevoluteJoint(itemNumbers=[oGround, mPendulum], position=[], axis=[0, 0, 1], axisFeatures=pendulumAxis)
        oPrismatic = mbs.CreatePrismaticJoint(itemNumbers=[oGround, mbs.AddMarker(MarkerNodeRigid(nodeNumber=mbs.GetObject(oSlider)['nodeNumber']))],
                                              position=[], axis=[1, 0, 0], axisFeatures=sliderAxis)
    else:
        oRevolute = mbs.CreateRevoluteJoint(itemNumbers=[oGround, oPendulum], position=[0, 0, 0], axis=[0, 0, 1], axisFeatures=pendulumAxis)
        oPrismatic = mbs.CreatePrismaticJoint(itemNumbers=[oGround, oSlider], position=[0, 1, 0], axis=[1, 0, 0], axisFeatures=sliderAxis)
    sensors = [mbs.AddSensor(SensorMarker(markerNumber=joint.createInfo.axisMarkerNumber, storeInternal=True,
                                          outputVariableType=exu.OutputVariableType.Coordinates)) for joint in [oRevolute, oPrismatic]]
    if useMarkers:
        Check(mbs.GetMarker(oRevolute.createInfo.axisMarkerNumber)['markerType'] == 'RelativeRotationCoordinate', 'the revolute joint of markers: MarkerRelativeRotationCoordinate')
        Check(mbs.GetMarker(oPrismatic.createInfo.axisMarkerNumber)['markerType'] == 'RelativeTranslationCoordinate', 'the prismatic joint of markers: MarkerRelativeTranslationCoordinate')
        Check('axisBodyMarkerNumber0' in oRevolute.createInfo, 'the marker added at the joint frame of the ground')
    else:
        Check(mbs.GetMarker(oRevolute.createInfo.axisMarkerNumber)['markerType'] == 'BodiesRelativeRotationCoordinate', 'the revolute joint of bodies: the markers of bodies')
    mbs.Assemble()
    mbs.SolveDynamic(Settings(1, 1e-3))
    return [mbs.GetSensorStoredData(s)[:, 1] for s in sensors]

#smooth features: the same to round-off; with friction and limits the switches amplify the round-off
testResult = 0.
for (axes, tolerance) in [(smoothAxes, 1e-11), ([pendulumAxis, sliderAxis], 1e-6)]:
    (bodies, markers) = (RigidModel(False, axes), RigidModel(True, axes))
    for i in range(2):
        difference = np.abs(bodies[i] - markers[i]).max()
        exu.Print('joint', i, ': range', bodies[i].min(), bodies[i].max(), ', difference of bodies and markers', difference)
        Check(difference < tolerance, 'joint ' + str(i) + ': the same motion with bodies and with markers')
    testResult += float(np.abs(markers[0]).sum() + np.abs(markers[1]).sum())*1e-3
Check(bodies[0].max() > 0.4 and bodies[1].min() < -0.049, 'the motions reach the limits')

#2) a reduced flexible rotor on a revolute joint at its left plane: a spring and a limit on the axis, a torque
inputFileName = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'testData', 'rotorDiscTest')
fem = FEMmodel()
fem.ImportFromAbaqusInputFile(inputFileName+'.inp', typeName='Instance', name='rotor-1')
fem.ReadMassMatrixFromAbaqus(inputFileName+'MASS1.mtx')
fem.ReadStiffnessMatrixFromAbaqus(inputFileName+'STIF1.mtx')
nodesLeft = fem.GetNodesInPlane([0,0,0], [0,0,1])
nodesRight = fem.GetNodesInPlane([0,0,0.5], [0,0,1])
fem.ComputeHurtyCraigBamptonModes(interfaces=[nodesLeft, nodesRight], nEigenModes=0, useSparseSolver=True,
                                  computationMode=HCBstaticModeSelection.RBE2)

SC = exu.SystemContainer()
mbs = SC.AddSystem()
cms = ObjectFFRFreducedOrderInterface(fem)
oRotor = cms.AddObjectFFRFreducedOrder(mbs, positionRef=[0,0,0], stiffnessProportionalDamping=1e-3)['oFFRFreducedOrder']
oGround = mbs.CreateGround()
mLeft = mbs.AddMarker(MarkerSuperElementRigid(bodyNumber=oRotor, meshNodeNumbers=nodesLeft,
                                              weightingFactors=np.ones(len(nodesLeft))/len(nodesLeft)))
mRight = mbs.AddMarker(MarkerSuperElementRigid(bodyNumber=oRotor, meshNodeNumbers=nodesRight,
                                               weightingFactors=np.ones(len(nodesRight))/len(nodesRight)))
oJoint = mbs.CreateRevoluteJoint(itemNumbers=[oGround, mLeft], position=[], axis=[0, 0, 1],
                                 axisFeatures=JointAxisFeatures(stiffness=50, damping=1, limitsUpper=0.5, limitsStiffness=1e5, limitsDamping=100))
mbs.AddLoad(LoadTorqueVector(markerNumber=mRight, loadVector=[0, 0, 60]))
sAngle = mbs.AddSensor(SensorMarker(markerNumber=oJoint.createInfo.axisMarkerNumber, storeInternal=True,
                                    outputVariableType=exu.OutputVariableType.Coordinates))
sRotation = mbs.AddSensor(SensorMarker(markerNumber=mLeft, storeInternal=True, outputVariableType=exu.OutputVariableType.Rotation))
mbs.Assemble()
mbs.SolveDynamic(Settings(0.5, 1e-3))
angle = mbs.GetSensorStoredData(sAngle)[:, 1]
rotationZ = mbs.GetSensorStoredData(sRotation)[:, 3]
exu.Print('rotor: largest angle', angle.max(), ', at the end', angle[-1], ', against the rotation of its marker', np.abs(angle - rotationZ).max())
Check(np.abs(angle - rotationZ).max() < 1e-6, 'the joint coordinate of the rotor is the rotation of its marker')
Check(0.5 < angle.max() < 0.55, 'the rotor stops at the limit')
testResult += float(np.abs(angle).sum())*1e-3

#3) the markers of a kinematic tree: a revolute link about z and a prismatic link along x on the ground; the relative
#   coordinate markers between the ground and link 0 and between the links are the two joint coordinates, and springs
#   on them move the tree as springs on its coordinates
def TreeModel(springsOnMarkers):
    """a kinematic tree of a revolute and a prismatic link with a spring on each joint; returns the joint coordinates and the
    values of the relative coordinate markers over time"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    oGround = mbs.CreateGround()
    L = 0.6
    nTree = mbs.AddNode(NodeGenericODE2(referenceCoordinates=[0, 0], initialCoordinates=[0.2, 0.1],
                                        initialCoordinates_t=[2, -0.5], numberOfODE2Coordinates=2))
    oTree = mbs.AddObject(ObjectKinematicTree(nodeNumber=nTree, jointTypes=[exu.JointType.RevoluteZ, exu.JointType.PrismaticX],
                          linkParents=[-1, 0], jointTransformations=exu.Matrix3DList([np.eye(3)]*2),
                          jointOffsets=exu.Vector3DList([[0, 0, 0], [L, 0, 0]]),
                          linkInertiasCOM=exu.Matrix3DList([inertia.InertiaCOM()]*2), linkCOMs=exu.Vector3DList([[L/2, 0, 0]]*2),
                          linkMasses=[inertia.Mass()]*2, gravity=[0, -9.81, 0]))
    mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround))
    mLink0 = mbs.AddMarker(MarkerKinematicTreeRigid(objectNumber=oTree, linkNumber=0))
    mLink0End = mbs.AddMarker(MarkerKinematicTreeRigid(objectNumber=oTree, linkNumber=0, localHT=exu.HT(translation=[L, 0, 0])))
    mLink1 = mbs.AddMarker(MarkerKinematicTreeRigid(objectNumber=oTree, linkNumber=1))
    mAngle = mbs.AddMarker(MarkerRelativeRotationCoordinate(markerNumbers=[mGround, mLink0], axis0=[0, 0, 1]))
    mSlide = mbs.AddMarker(MarkerRelativeTranslationCoordinate(markerNumbers=[mLink0End, mLink1], axis0=[1, 0, 0]))
    if springsOnMarkers:
        springMarkers = [mAngle, mSlide]
    else:
        springMarkers = [mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nTree, coordinate=i)) for i in range(2)]
    mFixed = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for (m, k) in zip(springMarkers, [200, 500]):
        mbs.AddObject(CoordinateSpringDamper(markerNumbers=[mFixed, m], stiffness=k, damping=2))
    sensors = [mbs.AddSensor(SensorMarker(markerNumber=m, storeInternal=True, outputVariableType=exu.OutputVariableType.Coordinates))
               for m in [mAngle, mSlide]]
    sNode = mbs.AddSensor(SensorNode(nodeNumber=nTree, storeInternal=True, outputVariableType=exu.OutputVariableType.Coordinates))
    mbs.Assemble()
    mbs.SolveDynamic(Settings(0.5, 1e-3))
    return (mbs.GetSensorStoredData(sNode)[:, 1:3], np.array([mbs.GetSensorStoredData(s)[:, 1] for s in sensors]).T)

(treeNode, treeMarkers) = TreeModel(False)
(treeNodeM, treeMarkersM) = TreeModel(True)
exu.Print('kinematic tree: markers against the joint coordinates', np.abs(treeMarkers - treeNode).max(),
          ', springs on markers against springs on coordinates', np.abs(treeNodeM - treeNode).max())
Check(np.abs(treeMarkers - treeNode).max() < 1e-12, 'the relative coordinate markers of a kinematic tree are its joint coordinates')
Check(np.abs(treeNodeM - treeNode).max() < 1e-10, 'springs on the relative coordinate markers of a kinematic tree act on its joints')
Check(np.abs(treeNode[:, 0]).max() > 0.2, 'the tree moves')
testResult += float(np.abs(treeNodeM).sum())*1e-3

#4) the refusals: a position marker, and a marker added after the relative coordinate marker
mPosition = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oGround))
try:
    AddJointAxisFeatures(mbs, 'refused', [oGround, mPosition], [0,0,0], [0,0,0], np.eye(3), np.eye(3), 5, JointAxisFeatures(damping=1))
    Check(False, 'no error for a position marker')
except ValueError as e:
    Check('features' in str(e) and 'MarkerBodyRigid' in str(e), 'the error names the rigid markers: ' + str(e))
mbs2 = SC.AddSystem()
mA = mbs2.AddMarker(MarkerBodyRigid(bodyNumber=mbs2.CreateGround()))
mbs2.AddMarker(MarkerRelativeRotationCoordinate(markerNumbers=[mA, 2], axis0=[0,0,1]))
mbs2.AddMarker(MarkerBodyRigid(bodyNumber=mbs2.CreateRigidBody(inertia=inertia)))
try:
    mbs2.Assemble()
    Check(False, 'no error for a marker added after')
except exu.ExudynError as e:
    Check('added before' in str(e), 'the error says the order: ' + str(e))

#5) the rotation over several turns: a disc on a revolute joint with axisFeatures, built with the bodies and with a
#   marker of the disc, accelerated by a torque through two turns; the joint coordinate (SensorMarker with Coordinates on
#   createInfo.axisMarkerNumber, continued by the data node of the marker) and the rotation of the joint (SensorObject
#   with RotationVector, continued from the last stored row) follow the angle beyond +-pi, against the closed form
#   phi = omega0*t + alpha*t^2/2 (to the error of the integrator); the relative coordinate marker gives no RotationVector
disc = InertiaCylinder(density=1000, length=0.05, outerRadius=0.2, axis=2)
(omega0, torque, tEnd) = (4., 0.3, 2.)
alpha = torque/disc.InertiaCOM()[2, 2]
SC = exu.SystemContainer()
mbs = SC.AddSystem()
oGround = mbs.CreateGround()
angleSensors = []
for useMarkers in [False, True]:
    oDisc = mbs.CreateRigidBody(inertia=disc, referencePosition=[0.5*useMarkers, 0, 0], initialAngularVelocity=[0, 0, omega0])
    mbs.AddLoad(LoadTorqueVector(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=oDisc)), loadVector=[0, 0, torque]))
    itemNumbers = [oGround, mbs.AddMarker(MarkerNodeRigid(nodeNumber=mbs.GetObject(oDisc)['nodeNumber']))] if useMarkers else [oGround, oDisc]
    oDiscJoint = mbs.CreateRevoluteJoint(itemNumbers=itemNumbers, position=[] if useMarkers else [0, 0, 0], axis=[0, 0, 1],
                                         axisFeatures=JointAxisFeatures(damping=0)) #only the joint coordinate
    angleSensors += [mbs.AddSensor(SensorMarker(markerNumber=oDiscJoint.createInfo.axisMarkerNumber, storeInternal=True,
                                                outputVariableType=exu.OutputVariableType.Coordinates)),
                     mbs.AddSensor(SensorObject(objectNumber=oDiscJoint, storeInternal=True,
                                                outputVariableType=exu.OutputVariableType.RotationVector))]
mbs.Assemble()
mbs.SolveDynamic(Settings(tEnd, 1e-3))
angles = [mbs.GetSensorStoredData(s)[:, 1] for s in angleSensors[0::2]] + [mbs.GetSensorStoredData(s)[:, 3] for s in angleSensors[1::2]]
time = mbs.GetSensorStoredData(angleSensors[0])[:, 0]
phi = omega0*time + 0.5*alpha*time**2
deviation = max(np.abs(angle - phi).max() for angle in angles)
difference = max(np.abs(angle - angles[0]).max() for angle in angles)
exu.Print('disc: angle at the end', angles[0][-1], '=', angles[0][-1]/(2*np.pi), 'turns, largest deviation from the closed form', deviation, ', between the sensors', difference)
Check(angles[0][-1] > 4*np.pi, 'the disc turns more than twice')
Check(deviation < 1e-4, 'the angle follows the closed form over the turns')
Check(difference < 1e-10, 'joint coordinate and RotationVector of the joint, with bodies and with a marker, the same')
try:
    mbs.AddSensor(SensorMarker(markerNumber=oDiscJoint.createInfo.axisMarkerNumber, storeInternal=True,
                               outputVariableType=exu.OutputVariableType.RotationVector))
    mbs.Assemble()
    Check(False, 'no error for RotationVector of the relative coordinate marker')
except exu.ExudynError as e:
    Check('RotationVector' in str(e) and 'Coordinates' in str(e), 'the error names the outputs of the marker: ' + str(e))
testResult += float(sum(angle[-1] for angle in angles))*1e-3

testResult += errors
exu.Print('failed checks:', errors)
exu.Print('solution of jointAxisFeaturesMarkersTest=', testResult)
exu.sys['testResult'] = testResult
exu.sys['testTolerance'] = 1e-9 #the modes of the rotor by the sparse eigensolver, whose BLAS kernels depend on the CPU: 4e-11
