#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The recommended step size of ObjectConnectorCoordinateSpringDamperExt at its limit stops: a mass of 1 kg at
#           1 m/s hits a stiff upper limit stop without damping, whose contact lasts pi*sqrt(m/k) = 3.1 ms, with steps of
#           10 ms. With timeIntegration.discontinuous.useRecommendedStepSize the steps in which the stop is reached or
#           left are repeated with the step to the switch: the penetration is v*sqrt(m/k) and the mass rebounds with
#           -1 m/s, as the elastic impact does; without it the stop is jumped over and the rebound is wrong. The result
#           is the penetration over the exact one less the rebound velocity, with the recommendation, plus the
#           penetration over the exact one without it.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-29
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
import exudyn.graphics as graphics
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

(mass, v0, kStop, limit) = (1., 1., 1e6, 0.1234)
(stepSize, tEnd) = (1e-2, 0.5)
penetrationExact = v0*np.sqrt(mass/kStop)

def Run(useRecommendedStepSize, storeSolution=False):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    nGround = mbs.AddNode(NodePointGround())
    node = mbs.AddNode(Node1D(referenceCoordinates=[0], initialVelocities=[v0]))
    mbs.AddObject(ObjectMass1D(nodeNumber=node, mass=mass,
                               visualization=VObjectMass1D(graphicsData=[graphics.Brick(size=[0.05]*3, color=graphics.color.steelblue)])))
    mCoord = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=node, coordinate=0))
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0))
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=3, initialCoordinates=[0, 0, 0]))
    mbs.AddObject(ObjectConnectorCoordinateSpringDamperExt(markerNumbers=[mGround, mCoord], nodeNumber=nData,
                  stiffness=0, damping=0, useLimitStops=True, limitStopsLower=-1, limitStopsUpper=limit,
                  limitStopsStiffness=kStop, limitStopsDamping=0))
    sPosition = mbs.AddSensor(SensorNode(nodeNumber=node, outputVariableType=exu.OutputVariableType.Coordinates,
                                         storeInternal=True))
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.timeIntegration.endTime = tEnd
    settings.timeIntegration.numberOfSteps = int(round(tEnd/stepSize))
    settings.timeIntegration.generalizedAlpha.spectralRadius = 1 #no numerical damping: the impact is elastic
    settings.timeIntegration.discontinuous.useRecommendedStepSize = useRecommendedStepSize
    settings.timeIntegration.verboseMode = 0
    settings.solution.file.write = False
    settings.solution.storeInternal = storeSolution
    settings.solution.sensors.writePeriod = 1e-6 #every step, also the small ones at the stop
    mbs.SolveDynamic(settings)
    penetration = np.max(mbs.GetSensorStoredData(sPosition)[:, 1]) - limit
    velocity = mbs.GetNodeOutput(node, exu.OutputVariableType.Coordinates_t)
    return mbs, penetration, velocity

(mbs, penetration, velocity) = Run(True, storeSolution=not testIsActive)
(mbs0, penetration0, velocity0) = Run(False)
exu.Print('with the recommended step size:    penetration over the exact one', penetration/penetrationExact, ', rebound velocity', velocity)
exu.Print('without the recommended step size: penetration over the exact one', penetration0/penetrationExact, ', rebound velocity', velocity0)

testResult = penetration/penetrationExact - velocity + penetration0/penetrationExact
exu.Print('solution of coordinateSpringDamperExtLimitStopStepTest=', testResult)
exu.sys['testResult'] = testResult

if not testIsActive:
    mbs.SolutionViewer()
