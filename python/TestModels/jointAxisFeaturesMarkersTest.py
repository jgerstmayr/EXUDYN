#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  JointAxisFeatures of joints given by rigid markers in itemNumbers: the joint coordinate between two markers
#           (MarkerRelativeRotationCoordinate, MarkerRelativeTranslationCoordinate). A pendulum on a revolute joint
#           and a slider on a prismatic joint, each built with the bodies and with markers (a MarkerBodyRigid turned
#           against the joint frame, a MarkerNodeRigid), give the same motion; a reduced flexible rotor
#           (ObjectFFRFreducedOrder) on a revolute joint at a MarkerSuperElementRigid, with a spring, a limit and a
#           torque, whose joint coordinate follows the rotation of its marker.
#
# Author:   Johannes Gerstmayr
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
inputFileName = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'testData', 'rotorDiscTest')
fem = FEMinterface()
fem.ImportFromAbaqusInputFile(inputFileName+'.inp', typeName='Instance', name='rotor-1')
fem.ReadMassMatrixFromAbaqus(inputFileName+'MASS1.mtx')
fem.ReadStiffnessMatrixFromAbaqus(inputFileName+'STIF1.mtx')
nodesLeft = fem.GetNodesInPlane([0,0,0], [0,0,1])
nodesRight = fem.GetNodesInPlane([0,0,0.5], [0,0,1])
fem.ComputeHurtyCraigBamptonModes(boundaryNodesList=[nodesLeft, nodesRight], nEigenModes=0, useSparseSolver=True,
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

#3) the refusals: a position marker, and a marker added after the relative coordinate marker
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

testResult += errors
exu.Print('failed checks:', errors)
exu.Print('solution of jointAxisFeaturesMarkersTest=', testResult)
exu.sys['testResult'] = testResult
