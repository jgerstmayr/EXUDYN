#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  A gear stage with backlash: a pinion, driven by a PD servo, turns a gear wheel with a pendulum arm through
#           ratio 3; the servo turns the arm by 60 degrees, from 56 degrees left of the bottom to 4 degrees right of it,
#           and holds it there. The mesh is an ObjectConnectorCoordinateSpringDamperExt on the joint angles of the two
#           shafts, with factor0 = -1/n for the external mesh; the stage on the left has play, the stage on the right the
#           same mesh stiffness without play. The play of the left stage is that of the drawn teeth, by
#           exudyn.machines.InvoluteGearMesh: the center distance 4 mm larger than the standard one gives 3.1 mm of play
#           on the pitch circle (the contact ratio drops from 1.59 to 1.18), and both gears are generated with a
#           backlash of 6 mm (each tooth 3 mm thinner); together 9.1 mm, 2.75 degrees of the wheel and 8.3 degrees of
#           the pinion, exaggerated to be seen; this is the backlash of the connector. With play, the arm at the start
#           falls through half the play onto the flanks of the pinion, crosses the play when the servo accelerates it
#           faster than gravity and back when the servo slows it down; past the bottom, gravity turns it back through
#           the play onto the other flanks, where it rests 1.4 degrees (half the play) behind the arm without play.
#           The damping dMesh of the flanks acts only in contact, dPlay inside the play (oil, bearings); with the end
#           position at the bottom (phiStart = -60 degrees) the arm swings as a pendulum inside the play at about
#           0.7 Hz (ball 2 kg on 0.45 m, wheel 0.51 kgm^2), for ever with dPlay = 0, settling with dPlay of about
#           1 Nms/rad. The arm without play stops at its end position: the servo, 200 Nm/rad and 8 Nms/rad, is
#           1800 Nm/rad and 72 Nms/rad at the wheel, damping ratio 1.1, and the mesh is stiffer.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-04
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
import exudyn.graphics as graphics
from exudyn.machines import InvoluteGear, InvoluteGearMesh
import numpy as np
from exudyn import cMath #the functions of the C++ code, the same bits on every platform

SC = exu.SystemContainer()
mbs = SC.AddSystem()

#gears: pinion (motor) and wheel (load), ratio n = 3; the pinion wider, so that the faces do not coincide
(module, nTeeth0, nTeeth1, widthPinion, widthWheel) = (0.009, 14, 42, 0.03, 0.02) #14 teeth: no interference without undercut
n = nTeeth1/nTeeth0
(centerDistanceIncrease, toothBacklash) = (0.004, 0.006) #the play of the stage on the left; exaggerated to be seen
(kMesh, dMesh) = (1e4, 2.)                  #mesh stiffness and damping, as torques on the wheel; with play those of the flank contact
dPlay = 0.0                                 #damping inside the play (oil, bearings), Nms/rad at the wheel
(kServo, dServo) = (200., 8.)               #PD servo of the pinion
(density, armLength, ballMass) = (2700., 0.45, 2.)
phiStart = -56*np.pi/180                    #the arm, 56 degrees left of the bottom
swing = np.pi/3                             #the motion of the arm by the servo, to 4 degrees past the bottom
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
for stage in range(2):
    hasPlay = (stage == 0)
    x = 0.7*stage
    gearWheel = InvoluteGear(module=module, nTeeth=nTeeth1, backlash=toothBacklash if hasPlay else 0)
    gearPinion = InvoluteGear(module=module, nTeeth=nTeeth0, backlash=toothBacklash if hasPlay else 0)
    mesh = InvoluteGearMesh(gearPinion, gearWheel, centerDistance=gearPinion.pitchRadius + gearWheel.pitchRadius
                            + (centerDistanceIncrease if hasPlay else 0))
    play = mesh['backlash']/gearWheel.pitchRadius #the play in the angle of the wheel, as factor1 = 1
    if hasPlay:
        exu.Print('play on the pitch circle:', round(mesh['backlash'], 6), 'm, of the wheel', round(play*180/np.pi, 3),
                  'deg, of the pinion', round(n*play*180/np.pi, 3), 'deg; contact ratio', round(mesh['contactRatio'], 3))

    #the wheel with the arm and its ball, the arm at phiStart from the bottom; a gap of the wheel on top (y-axis)
    armDirection = np.array([cMath.sin(phiStart), -cMath.cos(phiStart), 0])
    gWheel = [graphics.InvoluteGear(gearWheel, width=widthWheel, centerPoint=[0, 0, 0], radius=0.02,
                                    color=graphics.color.dodgerblue, smoothNormals=True),
              graphics.Cylinder(pAxis=[0, 0, 0.5*widthWheel], vAxis=armLength*armDirection, radius=0.008, color=graphics.color.grey),
              graphics.Sphere(point=armLength*armDirection + [0, 0, 0.5*widthWheel], radius=0.04, color=graphics.color.red, nTiles=24)]
    inertiaWheel = (InertiaCylinder(density, widthWheel, gearWheel.pitchRadius, axis=2)
                    + InertiaSphere(ballMass, 0.04).Translated(armLength*armDirection + [0, 0, 0.5*widthWheel]))
    (bodyWheel, mWheel) = AddShaft([x, 0, 0], inertiaWheel, gWheel)

    #the pinion above, turned by half a tooth pitch: its tooth in the middle of the gap of the wheel
    gPinion = [graphics.InvoluteGear(gearPinion, width=widthPinion, centerPoint=[0, 0, 0], radius=0.01, relativeAngleOffset=0.5,
                                     color=graphics.color.orange, smoothNormals=True),
               graphics.Cylinder(pAxis=[0, 0, -0.05], vAxis=[0, 0, 0.1], radius=0.012, color=graphics.color.grey)]
    (bodyPinion, mPinion) = AddShaft([x, mesh['centerDistance'], 0], InertiaCylinder(7800., widthPinion, gearPinion.pitchRadius, axis=2), gPinion)

    #the mesh: q = phiWheel + phiPinion/n, the play about q = 0
    if hasPlay:
        nDataMesh = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=4, initialCoordinates=[0]*4))
        oMesh = mbs.AddObject(ObjectConnectorCoordinateSpringDamperExt(markerNumbers=[mPinion, mWheel], nodeNumber=nDataMesh,
                              factor0=-1/n, factor1=1, damping=dPlay, backlash=play, backlashStiffness=kMesh, backlashDamping=dMesh,
                              visualization=VObjectConnectorCoordinateSpringDamperExt(show=False)))
    else:
        oMesh = mbs.AddObject(ObjectConnectorCoordinateSpringDamperExt(markerNumbers=[mPinion, mWheel],
                              factor0=-1/n, factor1=1, stiffness=kMesh, damping=dMesh,
                              visualization=VObjectConnectorCoordinateSpringDamperExt(show=False)))
    #the PD servo of the pinion; its set value follows in the PreStepUserFunction
    oServo = mbs.AddObject(ObjectConnectorCoordinateSpringDamperExt(markerNumbers=[mGroundCoordinate, mPinion],
                           stiffness=kServo, damping=dServo, visualization=VObjectConnectorCoordinateSpringDamperExt(show=False)))
    name = ' with play' if hasPlay else ' without play'
    sWheel = mbs.AddSensor(SensorMarker(markerNumber=mWheel, outputVariableType=exu.OutputVariableType.Coordinates, storeInternal=True,
                                        name='wheel angle' + name))
    sMesh = mbs.AddSensor(SensorObject(objectNumber=oMesh, outputVariableType=exu.OutputVariableType.Displacement, storeInternal=True,
                                       name='q of the mesh' + name))
    stages.append((oServo, sWheel, sMesh, play))

#the set value of the pinion: the arm moves by swing, the pinion by -n*swing
(tStep0, tStep1) = (0.2, 0.7)
def PreStepUserFunction(mbs, t):
    setValue = SmoothStep(t, tStep0, tStep1, 0, -n*swing)
    setRate = SmoothStepDerivative(t, tStep0, tStep1, 0, -n*swing)
    for (oServo, sWheel, sMesh, play) in stages:
        mbs.SetObjectParameter(oServo, 'offset', setValue)
        mbs.SetObjectParameter(oServo, 'velocityOffset', setRate)
    return True
mbs.SetPreStepUserFunction(PreStepUserFunction)

mbs.Assemble()

tEnd = 4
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

for (oServo, sWheel, sMesh, play) in stages:
    angles = mbs.GetSensorStoredData(sWheel)
    late = angles[angles[:, 0] >= tEnd - 1.5, 1] - swing #the last 1.5 s, about two periods of the pendulum, about the end position
    exu.Print(mbs.GetSensor(sWheel)['name'], ': swing of the arm in the last 1.5 s',
              round((late.max() - late.min())*180/np.pi, 3), 'deg; play', round(play*180/np.pi, 3), 'deg')

mbs.SolutionViewer()

mbs.PlotSensor([stages[0][1], stages[1][1]], closeAll=True)
mbs.PlotSensor([stages[0][2], stages[1][2]], newFigure=True)
