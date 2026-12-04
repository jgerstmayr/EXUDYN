#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  A gear stage with backlash: a pinion, driven by a PD servo, turns a gear wheel with a pendulum arm through
#           ratio 3; the servo swings the arm in a step from 60 degrees left of the bottom to 60 degrees right. The
#           mesh is an ObjectConnectorCoordinateSpringDamperExt on the joint angles of the two shafts, with factor0 =
#           -1/n for the external mesh, and a backlash of the circumferential play of the teeth over the pitch radius
#           of the wheel; the stage on the right has the same mesh stiffness without play. While the arm passes the
#           bottom, the gravity torque reverses and the wheel of the left stage crosses the play: it runs ahead of
#           the pinion and hits the other flanks, which the stage without play does not do.
#
# Author:   Johannes Gerstmayr
# Date:     2026-12-04
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
import exudyn.graphics as graphics
from exudyn.machines import InvoluteGear
import numpy as np
from exudyn import cMath #the functions of the C++ code, the same bits on every platform

SC = exu.SystemContainer()
mbs = SC.AddSystem()

#gears: pinion (motor) and wheel (load), ratio n = 3
(module, nTeeth0, nTeeth1, width) = (0.012, 10, 30, 0.02)
n = nTeeth1/nTeeth0
(r0, r1) = (0.5*module*nTeeth0, 0.5*module*nTeeth1) #pitch radii
circumferentialBacklash = 0.005             #the play of the teeth on the pitch circle; exaggerated to be seen
backlash = circumferentialBacklash/r1       #the play in the angle of the wheel, as factor1 = 1
(kMesh, dMesh) = (1e4, 20.)                 #mesh stiffness and damping, as torques on the wheel
(kServo, dServo) = (200., 8.)               #PD servo of the pinion
(density, armLength, ballMass) = (2700., 0.35, 2.)
phiStart = -np.pi/3                         #the arm, 60 degrees left of the bottom
swing = 2*np.pi/3                           #the step of the arm
gravity = [0, -9.81, 0]

gGround = graphics.CheckerBoard(point=[0.35, 0.05, -0.06], normal=[0, 0, 1], size=1.4, nTiles=14)
oGround = mbs.CreateGround(graphicsDataList=[gGround])
nGround = mbs.AddNode(NodePointGround())
mGroundCoordinate = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0))

def AddShaft(position, inertia, graphicsList):
    """a rigid body on a revolute joint about z, and the marker of its continuous joint angle"""
    body = mbs.CreateRigidBody(referencePosition=position, inertia=inertia, gravity=gravity, graphicsDataList=graphicsList)
    mbs.CreateRevoluteJoint(itemNumbers=[oGround, body], position=position, axis=[0, 0, 1], show=False)
    nData = mbs.AddNode(NodeGenericData(initialCoordinates=[0], numberOfDataCoordinates=1)) #for more than half a turn
    marker = mbs.AddMarker(MarkerBodiesRelativeRotationCoordinate(bodyNumbers=[oGround, body], nodeNumber=nData, axis0=[0, 0, 1]))
    return (body, marker)

stages = []
for (stage, play) in enumerate([backlash, 0.]):
    x = 0.7*stage
    #the wheel with the arm and its ball, the arm at phiStart from the bottom
    gearWheel = InvoluteGear(module=module, nTeeth=nTeeth1, backlash=0.5*circumferentialBacklash if play else 0)
    armDirection = np.array([cMath.sin(phiStart), -cMath.cos(phiStart), 0])
    gWheel = [graphics.InvoluteGear(gearWheel, width=width, centerPoint=[0, 0, 0], radius=0.02,
                                    color=graphics.color.dodgerblue, smoothNormals=True),
              graphics.Cylinder(pAxis=[0, 0, 0.5*width], vAxis=armLength*armDirection, radius=0.008, color=graphics.color.grey),
              graphics.Sphere(point=armLength*armDirection + [0, 0, 0.5*width], radius=0.04, color=graphics.color.red, nTiles=24)]
    inertiaWheel = (InertiaCylinder(density, width, r1, axis=2)
                    + InertiaSphere(ballMass, 0.04).Translated(armLength*armDirection + [0, 0, 0.5*width]))
    (bodyWheel, mWheel) = AddShaft([x, 0, 0], inertiaWheel, gWheel)

    #the pinion above, its teeth in the gaps of the wheel; for the wheel turning by phiStart, it turns by -n*phiStart
    gearPinion = InvoluteGear(module=module, nTeeth=nTeeth0, backlash=0.5*circumferentialBacklash if play else 0)
    gPinion = [graphics.InvoluteGear(gearPinion, width=width, centerPoint=[0, 0, 0], radius=0.01, relativeAngleOffset=np.pi/nTeeth0,
                                     color=graphics.color.orange, smoothNormals=True),
               graphics.Cylinder(pAxis=[0, 0, -0.05], vAxis=[0, 0, 0.1], radius=0.012, color=graphics.color.grey)]
    (bodyPinion, mPinion) = AddShaft([x, r0 + r1, 0], InertiaCylinder(7800., width, r0, axis=2), gPinion)

    #the mesh: q = phiWheel + phiPinion/n, the play about q = 0
    nDataMesh = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=4, initialCoordinates=[0]*4))
    if play:
        oMesh = mbs.AddObject(ObjectConnectorCoordinateSpringDamperExt(markerNumbers=[mPinion, mWheel], nodeNumber=nDataMesh,
                              factor0=-1/n, factor1=1, backlash=play, backlashStiffness=kMesh, backlashDamping=dMesh,
                              visualization=VObjectConnectorCoordinateSpringDamperExt(show=False)))
    else:
        oMesh = mbs.AddObject(ObjectConnectorCoordinateSpringDamperExt(markerNumbers=[mPinion, mWheel],
                              factor0=-1/n, factor1=1, stiffness=kMesh, damping=dMesh,
                              visualization=VObjectConnectorCoordinateSpringDamperExt(show=False)))
    #the PD servo of the pinion; its set value follows in the PreStepUserFunction
    oServo = mbs.AddObject(ObjectConnectorCoordinateSpringDamperExt(markerNumbers=[mGroundCoordinate, mPinion],
                           stiffness=kServo, damping=dServo, visualization=VObjectConnectorCoordinateSpringDamperExt(show=False)))
    sWheel = mbs.AddSensor(SensorMarker(markerNumber=mWheel, outputVariableType=exu.OutputVariableType.Coordinates, storeInternal=True,
                                        name='wheel angle' + (' with backlash' if play else '')))
    sMesh = mbs.AddSensor(SensorObject(objectNumber=oMesh, outputVariableType=exu.OutputVariableType.Displacement, storeInternal=True,
                                       name='q of the mesh' + (' with backlash' if play else '')))
    stages.append((oServo, sWheel, sMesh))

#the step of the set value of the pinion: the arm swings by swing, the pinion by -n*swing
(tStep0, tStep1) = (0.2, 1.0)
def PreStepUserFunction(mbs, t):
    setValue = SmoothStep(t, tStep0, tStep1, 0, -n*swing)
    setRate = SmoothStepDerivative(t, tStep0, tStep1, 0, -n*swing)
    for (oServo, sWheel, sMesh) in stages:
        mbs.SetObjectParameter(oServo, 'offset', setValue)
        mbs.SetObjectParameter(oServo, 'velocityOffset', setRate)
    return True
mbs.SetPreStepUserFunction(PreStepUserFunction)

mbs.Assemble()

tEnd = 3
stepSize = 1e-3
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.numberOfSteps = int(tEnd/stepSize)
simulationSettings.timeIntegration.endTime = tEnd
simulationSettings.timeIntegration.discontinuous.useRecommendedStepSize = True #steps to the flank contacts
simulationSettings.timeIntegration.newton.useModifiedNewton = True
simulationSettings.timeIntegration.verboseMode = 1
simulationSettings.solution.file.write = False
simulationSettings.solution.storeInternal = True #for the SolutionViewer
simulationSettings.solution.sensors.writePeriod = 2e-3

SC.visualizationSettings.view0.scene.drawWorldBasis = False
SC.visualizationSettings.loads.show = False
SC.visualizationSettings.openGL.multiSampling = 4
SC.visualizationSettings.openGL.lineWidth = 2
SC.visualizationSettings.openGL.light0.position = [0.4, 1.2, 1.5, 0]
SC.visualizationSettings.openGL.light0.lightRadius = 0.1   #soft shadows in the raytracer
SC.visualizationSettings.openGL.light0.shadow = 0.3
SC.visualizationSettings.view0.window.renderWindowSize = [1600, 1000]

mbs.SolveDynamic(simulationSettings)

for (oServo, sWheel, sMesh) in stages:
    exu.Print(mbs.GetSensor(sWheel)['name'], ': final', mbs.GetSensorValues(sWheel), ', target', swing,
              '; largest |q|', np.max(np.abs(mbs.GetSensorStoredData(sMesh)[:, 1])))

mbs.SolutionViewer()

mbs.PlotSensor([stages[0][1], stages[1][1]], closeAll=True)
mbs.PlotSensor([stages[0][2], stages[1][2]], newFigure=True)
