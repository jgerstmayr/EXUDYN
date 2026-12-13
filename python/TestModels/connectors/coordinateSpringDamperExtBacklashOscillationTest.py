#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  A free play of ObjectConnectorCoordinateSpringDamperExt: a mass of 1 kg moves at 1 m/s inside a backlash of
#           width b = 0.2 m with no stiffness and damping inside the play, and bounces elastically on the flanks of
#           stiffness 1e4 N/m. The period is T = 2*b/v0 + 2*pi*sqrt(m/k), the time through the play twice and two half
#           oscillations on the flanks. With timeIntegration.discontinuous.useRecommendedStepSize the steps in which a
#           flank is reached or left are repeated with the step to the switch; without it the flanks are jumped over
#           and the period is wrong. The result is the measured period over the exact one with and without the
#           recommendation, plus the final speed over v0 with it.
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

(mass, v0, backlash, kFlank) = (1., 1., 0.2, 1e4)
(stepSize, tEnd) = (2e-3, 2.)
periodExact = 2*backlash/v0 + 2*np.pi*np.sqrt(mass/kFlank)

def Run(useRecommendedStepSize, storeSolution=False):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    nGround = mbs.AddNode(NodePointGround())
    gFlanks = [graphics.Brick(centerPoint=[s*(0.5*backlash + 0.05), 0, 0], size=[0.05, 0.08, 0.08], color=graphics.color.grey) for s in [-1, 1]]
    mbs.AddObject(ObjectGround(visualization=VObjectGround(graphicsData=gFlanks)))
    node = mbs.AddNode(Node1D(referenceCoordinates=[0], initialVelocities=[v0]))
    mbs.AddObject(ObjectMass1D(nodeNumber=node, mass=mass,
                               visualization=VObjectMass1D(graphicsData=[graphics.Brick(size=[0.05]*3, color=graphics.color.steelblue)])))
    mCoord = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=node, coordinate=0))
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0))
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=4, initialCoordinates=[0]*4)) #the 4th: the flank state
    mbs.AddObject(ObjectConnectorCoordinateSpringDamperExt(markerNumbers=[mGround, mCoord], nodeNumber=nData,
                  stiffness=0, damping=0, backlash=backlash, backlashStiffness=kFlank, backlashDamping=0))
    sPosition = mbs.AddSensor(SensorNode(nodeNumber=node, outputVariableType=exu.OutputVariableType.Coordinates, storeInternal=True))
    mbs.Assemble()
    simulationSettings = exu.SimulationSettings()
    simulationSettings.timeIntegration.endTime = tEnd
    simulationSettings.timeIntegration.numberOfSteps = int(round(tEnd/stepSize))
    simulationSettings.timeIntegration.generalizedAlpha.spectralRadius = 1 #no numerical damping: the impacts are elastic
    simulationSettings.timeIntegration.discontinuous.useRecommendedStepSize = useRecommendedStepSize
    simulationSettings.timeIntegration.verboseMode = 0
    simulationSettings.solution.file.write = False
    simulationSettings.solution.storeInternal = storeSolution
    simulationSettings.solution.sensors.writePeriod = 1e-6 #every step, also the small ones at the flanks
    mbs.SolveDynamic(simulationSettings)

    #the times at which the mass passes the centre of the play upwards: inside the play it moves at constant speed,
    #so the linear interpolation between two steps is exact
    data = mbs.GetSensorStoredData(sPosition)
    (t, q) = (data[:, 0], data[:, 1])
    up = np.where((q[:-1] < 0) & (q[1:] >= 0))[0]
    crossings = t[up] - q[up]*(t[up + 1] - t[up])/(q[up + 1] - q[up])
    period = np.mean(np.diff(crossings))
    speed = abs(float(mbs.GetNodeOutput(node, exu.OutputVariableType.Coordinates_t)))
    return mbs, period, speed

(mbs, period, speed) = Run(True, storeSolution=not testIsActive)
(mbs0, period0, speed0) = Run(False)
exu.Print('exact period', periodExact)
exu.Print('with the recommended step size:    period over the exact one', period/periodExact, ', speed over v0', speed/v0)
exu.Print('without the recommended step size: period over the exact one', period0/periodExact, ', speed over v0', speed0/v0)

testResult = period/periodExact + period0/periodExact + speed/v0
exu.Print('solution of coordinateSpringDamperExtBacklashOscillationTest=', testResult)
exu.sys['testResult'] = testResult

if not testIsActive:
    mbs.SolutionViewer()
