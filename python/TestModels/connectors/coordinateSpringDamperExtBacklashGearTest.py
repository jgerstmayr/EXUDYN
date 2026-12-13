#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  A gear stage with backlash by ObjectConnectorCoordinateSpringDamperExt between two shafts: the motor angle
#           phi0 is prescribed, forth and back, the load phi1 has a bearing with stick-slip friction (a second
#           connector to the ground, bristle model); ratio n = 4 by factor0 = 1/n, factor1 = 1, so that
#           q = phi1 - phi0/n and the backlash b are load angles. While the load slides, it lags behind phi0/n on a
#           flank by b/2 + fd/kb; at the reversal the friction holds it until the motor has crossed the play and
#           pressed the other flank by (fd + fso)/kb: the load angle over phi0/n is a hysteresis of width
#           b + 2*fd/kb. The flank switch of the gear and the stick-slip switch of the bearing happen in the same
#           steps. The result is the measured width of the hysteresis over the exact one, plus the lost motion of the
#           motor from stick to slip of the load over n*(b + (2*fd + fso)*(1/kb + 1/kStick) - db*vq/kb), the play, the
#           flanks and the bristle of the bearing; the flank damping db carries a part of the force at the slip, with
#           the speed vq = -dphi0/dt/n of q while the load sticks; measured within the motor angle of one step.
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
import numpy as np
from exudyn import cMath #the functions of the C++ code, the same bits on every platform

testIsActive = exu.sys.get('testIsActive', False)

(n, backlash, kMesh, dMesh) = (4., 0.05, 1e3, 10.)          #gear ratio, backlash [rad of the load], flank stiffness and damping
(J0, J1) = (0.01, 1e-3)                                     #inertias of motor and load; small: the load is quasi-static
(fd, fso, kStick, dStick) = (2., 1., 1e4, 5.)                #the bearing friction of the load
(amplitude, period) = (2., 4.)                              #the motor angle: amplitude*(1 - cos(2*pi*t/period))/2
(stepSize, tEnd) = (1e-3, period)

def UFmotorAngle(mbs, t, itemNumber, lOffset):
    return 0.5*amplitude*(1 - cMath.cos(2*np.pi*t/period))

SC = exu.SystemContainer()
mbs = SC.AddSystem()
nGround = mbs.AddNode(NodePointGround())
mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0))
(r0, r1) = (0.05, 0.2) #pitch radii of the drawing, r1/r0 = n
nMotor = mbs.AddNode(Node1D(referenceCoordinates=[0]))
nLoad = mbs.AddNode(Node1D(referenceCoordinates=[0]))
mbs.AddObject(ObjectRotationalMass1D(nodeNumber=nMotor, inertia=J0, referencePosition=[-r0, 0, 0],
              visualization=VObjectRotationalMass1D(graphicsData=[graphics.Cylinder(pAxis=[0, 0, -0.01], vAxis=[0, 0, 0.02], radius=r0,
                                                                                    color=graphics.color.orange, nTiles=32, addEdges=True)])))
mbs.AddObject(ObjectRotationalMass1D(nodeNumber=nLoad, inertia=J1, referencePosition=[r1, 0, 0],
              visualization=VObjectRotationalMass1D(graphicsData=[graphics.Cylinder(pAxis=[0, 0, -0.01], vAxis=[0, 0, 0.02], radius=r1,
                                                                                    color=graphics.color.dodgerblue, nTiles=64, addEdges=True)])))
mMotor = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nMotor, coordinate=0))
mLoad = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nLoad, coordinate=0))
mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mMotor], offsetUserFunction=UFmotorAngle))

#the gear: q = phi1 - phi0/n, a free play of width b (in load angles) with the mesh stiffness at the flanks
nDataGear = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=4, initialCoordinates=[0]*4))
mbs.AddObject(ObjectConnectorCoordinateSpringDamperExt(markerNumbers=[mMotor, mLoad], nodeNumber=nDataGear,
              factor0=1/n, factor1=1, backlash=backlash, backlashStiffness=kMesh, backlashDamping=dMesh,
              visualization=VObjectConnectorCoordinateSpringDamperExt(show=False)))
#the bearing of the load: stick-slip friction
nDataBearing = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=3, initialCoordinates=[0]*3))
mbs.AddObject(ObjectConnectorCoordinateSpringDamperExt(markerNumbers=[mGround, mLoad], nodeNumber=nDataBearing,
              dynamicFrictionForce=fd, staticFrictionOffsetForce=fso, stickingStiffness=kStick, stickingDamping=dStick,
              exponentialDecayStatic=1e-3, visualization=VObjectConnectorCoordinateSpringDamperExt(show=False)))

sMotor = mbs.AddSensor(SensorNode(nodeNumber=nMotor, outputVariableType=exu.OutputVariableType.Coordinates, storeInternal=True))
sLoad = mbs.AddSensor(SensorNode(nodeNumber=nLoad, outputVariableType=exu.OutputVariableType.Coordinates, storeInternal=True))
sBearing = mbs.AddSensor(SensorNode(nodeNumber=nDataBearing, outputVariableType=exu.OutputVariableType.Coordinates, storeInternal=True))
mbs.Assemble()

simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.endTime = tEnd
simulationSettings.timeIntegration.numberOfSteps = int(round(tEnd/stepSize))
simulationSettings.timeIntegration.newton.useModifiedNewton = False
simulationSettings.timeIntegration.verboseMode = 0
simulationSettings.solution.file.write = False
simulationSettings.solution.storeInternal = not testIsActive #for the SolutionViewer
simulationSettings.solution.sensors.writePeriod = stepSize
mbs.SolveDynamic(simulationSettings)

(t, phi0) = (mbs.GetSensorStoredData(sMotor)[:, 0], mbs.GetSensorStoredData(sMotor)[:, 1])
phi1 = mbs.GetSensorStoredData(sLoad)[:, 1]
q = phi1 - phi0/n
#the lag while sliding forth and back, at the largest speeds
qForth = np.interp(0.25*period, t, q)
qBack = np.interp(0.75*period, t, q)
width = qBack - qForth
widthExact = backlash + 2*fd/kMesh
#the lost motion: the motor angle from the stick of the load at the reversal until it slips back; the friction mode,
#data coordinate 0 of the bearing, is 0 while sticking
frictionMode = mbs.GetSensorStoredData(sBearing)[:, 1]
iStick = np.argmax((frictionMode == 0) & (t > 0.25*period))
iSlip = iStick + np.argmax(frictionMode[iStick:] != 0)
lostMotion = phi0[iStick] - phi0[iSlip]
vq = -0.5*amplitude*2*np.pi/period*cMath.sin(2*np.pi*t[iSlip]/period)/n #the speed of q at the slip, the load at rest
lostMotionExact = n*(backlash + (2*fd + fso)*(1/kMesh + 1/kStick) - dMesh*vq/kMesh)
exu.Print('lag forth', qForth, ', back', qBack, ', exact', -0.5*widthExact, ',', 0.5*widthExact)
exu.Print('width of the hysteresis over the exact one', width/widthExact)
exu.Print('lost motion of the motor', lostMotion, ', exact', lostMotionExact, ', ratio', lostMotion/lostMotionExact)

testResult = width/widthExact + lostMotion/lostMotionExact
exu.Print('solution of coordinateSpringDamperExtBacklashGearTest=', testResult)
exu.sys['testResult'] = testResult

if not testIsActive:
    mbs.SolutionViewer()
