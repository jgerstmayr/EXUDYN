#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The backlash of ObjectConnectorCoordinateSpringDamperExt. (1) The force law: the relative coordinate is
#           driven across the play of width b about the offset and back by a CoordinateConstraint; the force of a
#           free play (stiffness 0) and of a softened one (stiffness > 0) follows
#           f = k*e + kb*(e - sat(e)), e = q - offset, sat(e) = min(max(e, -b/2), b/2), at every step. (2) The play
#           moves with the offset: a massless drive, the connector between the ground and a load, whose set value -
#           the offset - is ramped to X in a PreStepUserFunction, against a constant load force tau; at rest the load
#           lags behind X by e = -(tau + kb*b/2)/(k + kb) on the lower flank. (3) Limit stops and backlash in one
#           connector: a second load driven beyond its upper limit stop rests at
#           q = (-tau + (k + kb)*X - kb*b/2 + kLimits*sUpper)/(k + kb + kLimits). The result is the largest error of the
#           force law plus the final positions of both loads.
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

testIsActive = exu.sys.get('testIsActive', False)

SC = exu.SystemContainer()
mbs = SC.AddSystem()
nGround = mbs.AddNode(NodePointGround())
mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0))
mbs.AddObject(ObjectGround())

def AddMass(mass, y, initialCoordinate=0, initialVelocity=0):
    node = mbs.AddNode(Node1D(referenceCoordinates=[0], initialCoordinates=[initialCoordinate], initialVelocities=[initialVelocity]))
    mbs.AddObject(ObjectMass1D(nodeNumber=node, mass=mass, referencePosition=[0, y, 0],
                               visualization=VObjectMass1D(graphicsData=[graphics.Brick(size=[0.05]*3, color=graphics.color.steelblue)])))
    return (node, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=node, coordinate=0)))

#(1) the force law across the play, swept up from qStart to qEnd in tSweep and down again
(backlash, kFlank, offset) = (0.2, 1e3, 0.05)
(qStart, qEnd, tSweep) = (-0.3, 0.4, 1.)
def UFsweep(mbs, t, itemNumber, lOffset):
    return qStart + (qEnd - qStart)*(t/tSweep if t <= tSweep else 2 - t/tSweep)

(nSweep, mSweep) = AddMass(1e-3, 0, initialCoordinate=qStart, initialVelocity=(qEnd - qStart)/tSweep)
mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mSweep], offsetUserFunction=UFsweep))
sensorsSweep = []
stiffnessList = [0, 50.] #a free play and a softened one
flankState0 = qStart - offset + 0.5*backlash #the sweep starts in the lower flank: its penetration is the initial state
for k in stiffnessList:
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=4, initialCoordinates=[0, 0, 0, flankState0]))
    oSweep = mbs.AddObject(ObjectConnectorCoordinateSpringDamperExt(markerNumbers=[mGround, mSweep], nodeNumber=nData,
                           stiffness=k, offset=offset, backlash=backlash, backlashStiffness=kFlank,
                           visualization=VObjectConnectorCoordinateSpringDamperExt(show=False)))
    sensorsSweep.append(mbs.AddSensor(SensorObject(objectNumber=oSweep, outputVariableType=exu.OutputVariableType.Force, storeInternal=True)))
sSweepPosition = mbs.AddSensor(SensorNode(nodeNumber=nSweep, outputVariableType=exu.OutputVariableType.Coordinates, storeInternal=True))

#(2), (3) massless drives with a play about the set value, against a load force; the second one beyond its limit stop
(kDrive, dDrive, bDrive, kbDrive, dbDrive, tau) = (20., 5., 0.1, 2e3, 20., 50.)
(sLower, sUpper, kLimits, dLimits) = (-1., 0.6, 1e3, 100.)
(tRamp, tEnd) = (1., 4.)
setValues = [0.4, 0.9]
drives = []
for (i, X) in enumerate(setValues):
    (nLoad, mLoad) = AddMass(1., 0.1*(i + 1))
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=4, initialCoordinates=[0]*4))
    oDrive = mbs.AddObject(ObjectConnectorCoordinateSpringDamperExt(markerNumbers=[mGround, mLoad], nodeNumber=nData,
                           stiffness=kDrive, damping=dDrive, backlash=bDrive, backlashStiffness=kbDrive, backlashDamping=dbDrive,
                           useLimitStops=True, limitStopsLower=sLower, limitStopsUpper=sUpper,
                           limitStopsStiffness=kLimits, limitStopsDamping=dLimits,
                           visualization=VObjectConnectorCoordinateSpringDamperExt(show=False)))
    mbs.AddLoad(LoadCoordinate(markerNumber=mLoad, load=-tau))
    drives.append((nLoad, oDrive, X))

def PreStepUserFunction(mbs, t):
    for (nLoad, oDrive, X) in drives: #the set value ramped to X, its rate as velocityOffset
        mbs.SetObjectParameter(oDrive, 'offset', X*min(t/tRamp, 1.))
        mbs.SetObjectParameter(oDrive, 'velocityOffset', X/tRamp if t < tRamp else 0.)
    return True
mbs.SetPreStepUserFunction(PreStepUserFunction)

mbs.Assemble()

simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.endTime = tEnd
simulationSettings.timeIntegration.numberOfSteps = 4000
simulationSettings.timeIntegration.discontinuous.useRecommendedStepSize = False #constant steps: the sensors at their ends, not interpolated
simulationSettings.timeIntegration.newton.useModifiedNewton = False
simulationSettings.timeIntegration.verboseMode = 0
simulationSettings.solution.file.write = False
simulationSettings.solution.storeInternal = not testIsActive #for the SolutionViewer
simulationSettings.solution.sensors.writePeriod = 1e-3
mbs.SolveDynamic(simulationSettings)

#(1) the force law at every stored step of the sweep
q = mbs.GetSensorStoredData(sSweepPosition)[:, 1]
sweep = mbs.GetSensorStoredData(sSweepPosition)[:, 0] <= 2*tSweep
e = q - offset
dead = e - np.clip(e, -0.5*backlash, 0.5*backlash) #the penetration into a flank
errorLaw = 0
for (i, k) in enumerate(stiffnessList):
    force = mbs.GetSensorStoredData(sensorsSweep[i])[:, 1]
    errorLaw = max(errorLaw, np.max(np.abs(force - (k*e + kFlank*dead))[sweep]))
exu.Print('(1) largest error of the force law over the sweep:', errorLaw)
testResult = errorLaw

#(2), (3) the loads at rest
for (i, (nLoad, oDrive, X)) in enumerate(drives):
    qLoad = float(mbs.GetNodeOutput(nLoad, exu.OutputVariableType.Coordinates))
    if i == 0:
        qExact = X - (tau + kbDrive*bDrive/2)/(kDrive + kbDrive)
    else:
        qExact = (-tau + (kDrive + kbDrive)*X - kbDrive*bDrive/2 + kLimits*sUpper)/(kDrive + kbDrive + kLimits)
    exu.Print('(' + str(i + 2) + ') load at', qLoad, ', exact', qExact, ', difference', qLoad - qExact)
    testResult += qLoad

exu.Print('solution of coordinateSpringDamperExtBacklashTest=', testResult)
exu.sys['testResult'] = testResult

if not testIsActive:
    mbs.SolutionViewer()
