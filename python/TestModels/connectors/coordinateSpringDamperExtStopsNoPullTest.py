#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The limit stops and the flanks of the backlash of ObjectConnectorCoordinateSpringDamperExt push and never
#           pull: a mass of 1 kg at 1 m/s hits a damped upper limit stop (stiffness 1e4, damping 50), a second one the
#           upper flank of a backlash of the same stiffness and damping. The contact force k*x + d*v is clamped to
#           zero where the damper would pull, so the mass leaves the stop when the force vanishes, with the velocity
#           of the Kelvin-Voigt contact at that instant, before the penetration is zero. The result is the rebound
#           velocity of each mass over the analytical one, plus the number of masses whose contact force never pulls.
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

(mass, v0, kStop, dStop, gap) = (1., 1., 1e4, 50., 0.1)
(stepSize, tEnd) = (1e-4, 0.2)

#the Kelvin-Voigt contact from x = 0, v = v0 until its force k*x + d*v is zero: the velocity at that instant
omega = np.sqrt(kStop/mass)
zeta = dStop/(2*mass*omega)
omegaD = omega*np.sqrt(1 - zeta**2)
tRelease = (np.pi - cMath.atan(dStop*omegaD/(kStop - dStop**2/(2*mass))))/omegaD
vRelease = v0*cMath.exp(-zeta*omega*tRelease)*(cMath.cos(omegaD*tRelease) - zeta*omega/omegaD*cMath.sin(omegaD*tRelease))
exu.Print('release after', tRelease, 's with', vRelease, 'm/s; a pulling damper would release at', np.pi/omegaD,
          's with', -v0*cMath.exp(-zeta*omega*np.pi/omegaD), 'm/s')

SC = exu.SystemContainer()
mbs = SC.AddSystem()
nGround = mbs.AddNode(NodePointGround())
mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0))
gStop = [graphics.Brick(centerPoint=[gap + 0.025, 0.1*i, 0], size=[0.05, 0.08, 0.08], color=graphics.color.grey) for i in range(2)]
mbs.AddObject(ObjectGround(visualization=VObjectGround(graphicsData=gStop)))

nodes = []
sensorsForce = []
for (i, useBacklash) in enumerate([False, True]):
    node = mbs.AddNode(Node1D(referenceCoordinates=[0], initialVelocities=[v0]))
    mbs.AddObject(ObjectMass1D(nodeNumber=node, mass=mass, referencePosition=[0, 0.1*i, 0],
                               visualization=VObjectMass1D(graphicsData=[graphics.Brick(size=[0.05]*3, color=graphics.color.steelblue)])))
    mCoord = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=node, coordinate=0))
    if useBacklash: #the upper flank of a play of width 2*gap about the offset 0
        nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=4, initialCoordinates=[0]*4))
        oConnector = mbs.AddObject(ObjectConnectorCoordinateSpringDamperExt(markerNumbers=[mGround, mCoord], nodeNumber=nData,
                                   backlash=2*gap, backlashStiffness=kStop, backlashDamping=dStop))
    else:
        nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=3, initialCoordinates=[0]*3))
        oConnector = mbs.AddObject(ObjectConnectorCoordinateSpringDamperExt(markerNumbers=[mGround, mCoord], nodeNumber=nData,
                                   useLimitStops=True, limitStopsLower=-1, limitStopsUpper=gap,
                                   limitStopsStiffness=kStop, limitStopsDamping=dStop))
    nodes.append(node)
    sensorsForce.append(mbs.AddSensor(SensorObject(objectNumber=oConnector, outputVariableType=exu.OutputVariableType.Force,
                                                   storeInternal=True)))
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
    velocity = float(mbs.GetNodeOutput(node, exu.OutputVariableType.Coordinates_t))
    minimumForce = np.min(mbs.GetSensorStoredData(sensorsForce[i])[:, 1])
    exu.Print(['limit stop', 'backlash'][i] + ': rebound velocity over the analytical one', velocity/vRelease,
              ', smallest contact force', minimumForce)
    testResult += velocity/vRelease + (minimumForce >= 0)

exu.Print('solution of coordinateSpringDamperExtStopsNoPullTest=', testResult)
exu.sys['testResult'] = testResult

if not testIsActive:
    mbs.SolutionViewer()
