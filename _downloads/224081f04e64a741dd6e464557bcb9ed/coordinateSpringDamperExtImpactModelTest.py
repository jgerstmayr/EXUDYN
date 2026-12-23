#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The impact models of the limit stops and the flanks of the backlash of
#           ObjectConnectorCoordinateSpringDamperExt: masses of 1 kg at 1 m/s hit an undamped upper limit stop or the
#           upper flank of a backlash (stiffness 1e5), with impactModel GonthierCarvalhoMartins (restitution
#           coefficients 0.8, 0.5 and 0.2) and HuntCrossley (0.95); one flank moves with the offset. The rebound
#           velocity relative to the stop over the impact velocity is the restitution coefficient: the result is the
#           sum of the ratios of the rebound velocity ratio and the restitution coefficient, plus the number of masses
#           whose contact force never pulls.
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

(mass, v0, kStop, gap) = (1., 1., 1e5, 0.1)
(stepSize, tEnd) = (1e-4, 0.25)
vOffset = 0.2 #the velocity of the moving play

#(stop type, impact model, restitution coefficient, velocity of the offset)
cases = [('limits', exu.ContactImpactModel.GonthierCarvalhoMartins, 0.5, 0),
         ('backlash', exu.ContactImpactModel.GonthierCarvalhoMartins, 0.5, 0),
         ('limits', exu.ContactImpactModel.GonthierCarvalhoMartins, 0.8, 0),
         ('limits', exu.ContactImpactModel.GonthierCarvalhoMartins, 0.2, 0),
         ('limits', exu.ContactImpactModel.HuntCrossley, 0.95, 0),
         ('backlash', exu.ContactImpactModel.GonthierCarvalhoMartins, 0.5, vOffset),
         ]

SC = exu.SystemContainer()
mbs = SC.AddSystem()
nGround = mbs.AddNode(NodePointGround())
mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0))
mbs.AddObject(ObjectGround(visualization=VObjectGround(graphicsData=[graphics.Brick(centerPoint=[gap + 0.025, 0.1*i, 0],
              size=[0.05, 0.08, 0.08], color=graphics.color.grey) for i in range(len(cases))])))

nodes = []
connectors = []
sensorsForce = []
for (i, (stopType, impactModel, restitution, velocityOffset)) in enumerate(cases):
    node = mbs.AddNode(Node1D(referenceCoordinates=[0], initialVelocities=[v0]))
    mbs.AddObject(ObjectMass1D(nodeNumber=node, mass=mass, referencePosition=[0, 0.1*i, 0],
                               visualization=VObjectMass1D(graphicsData=[graphics.Brick(size=[0.05]*3, color=graphics.color.steelblue)])))
    mCoord = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=node, coordinate=0))
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=6, initialCoordinates=[0]*6))
    if stopType == 'backlash': #the upper flank of a play of width 2*gap about the offset, which moves with velocityOffset
        oConnector = mbs.AddObject(ObjectConnectorCoordinateSpringDamperExt(markerNumbers=[mGround, mCoord], nodeNumber=nData,
                                   backlash=2*gap, backlashStiffness=kStop, velocityOffset=velocityOffset,
                                   impactModel=impactModel, restitutionCoefficient=restitution))
    else:
        oConnector = mbs.AddObject(ObjectConnectorCoordinateSpringDamperExt(markerNumbers=[mGround, mCoord], nodeNumber=nData,
                                   useLimitStops=True, limitStopsLower=-1, limitStopsUpper=gap, limitStopsStiffness=kStop,
                                   impactModel=impactModel, restitutionCoefficient=restitution))
    nodes.append(node)
    connectors.append(oConnector)
    sensorsForce.append(mbs.AddSensor(SensorObject(objectNumber=oConnector, outputVariableType=exu.OutputVariableType.Force,
                                                   storeInternal=True)))

#the offset of the moving play: its set value, as for a drive
def PreStepUserFunction(mbs, t):
    for (i, case) in enumerate(cases):
        if case[3] != 0:
            mbs.SetObjectParameter(connectors[i], 'offset', case[3]*t)
    return True
mbs.SetPreStepUserFunction(PreStepUserFunction)
mbs.Assemble()

simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.endTime = tEnd
simulationSettings.timeIntegration.numberOfSteps = int(round(tEnd/stepSize))
simulationSettings.timeIntegration.generalizedAlpha.spectralRadius = 1 #no numerical damping
simulationSettings.timeIntegration.discontinuous.useRecommendedStepSize = True
simulationSettings.timeIntegration.verboseMode = 0
simulationSettings.solution.file.write = False
simulationSettings.solution.storeInternal = not testIsActive #for the SolutionViewer
simulationSettings.solution.sensors.writePeriod = stepSize
mbs.SolveDynamic(simulationSettings)

testResult = 0
for (i, node) in enumerate(nodes):
    (stopType, impactModel, restitution, velocityOffset) = cases[i]
    velocity = float(mbs.GetNodeOutput(node, exu.OutputVariableType.Coordinates_t))
    ratio = -(velocity - velocityOffset)/(v0 - velocityOffset) #rebound over impact velocity, relative to the stop
    impactVelocity = mbs.GetNodeOutput(mbs.GetObject(connectors[i])['nodeNumber'], exu.OutputVariableType.Coordinates)[4 if stopType == 'limits' else 5]
    minimumForce = np.min(mbs.GetSensorStoredData(sensorsForce[i])[:, 1])
    exu.Print(stopType, str(impactModel), 'e =', restitution, ': rebound velocity ratio', ratio,
              ', error', ratio/restitution - 1, ', impact velocity', impactVelocity, ', smallest contact force', minimumForce)
    testResult += ratio/restitution + (minimumForce >= 0)

exu.Print('solution of coordinateSpringDamperExtImpactModelTest=', testResult)
exu.sys['testResult'] = testResult

if not testIsActive:
    mbs.SolutionViewer()
