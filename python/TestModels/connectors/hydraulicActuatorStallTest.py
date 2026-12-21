#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  A hydraulic cylinder (ObjectConnectorHydraulicActuatorSimple) stalls against a stiff stop with its valves
#           open: the head side is connected to the pump, the rod side to the tank. The cylinder extends until the
#           stop holds it; then the head side reaches the system pressure and the rod side the tank pressure, with the
#           flow through the valves going to zero. Below the pressure difference transitionPressureDifference the flow
#           characteristic of the valve is a cubic polynomial instead of the square root, so that its derivative
#           stays finite and Newton's method converges at the stall. The end position is the static equilibrium of
#           the stop with the force of the two pressures.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-21
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

SC = exu.SystemContainer()
mbs = SC.AddSystem()

(pSystem, pTank) = (200e5, 1e5)        #system and tank pressure
(A0, A1) = (0.01, 0.006)               #cross sections of the head and the rod side
(x0, stopStiffness) = (0.6, 1e7)       #the position of the stop, where its spring is relaxed, and its stiffness

oGround = mbs.CreateGround(graphicsDataList=[graphics.Brick(centerPoint=[x0 + 0.05, 0, 0], size=[0.02, 0.3, 0.3],
                                                            color=graphics.color.grey)])
mass = mbs.CreateMassPoint(referencePosition=[x0, 0, 0], mass=100, drawSize=0.1)
nMass = mbs.GetObject(mass)['nodeNumber']

#the stop: a stiff spring on the coordinate of the mass, relaxed at x0
mCoordinate = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nMass, coordinate=0))
mGroundCoordinate = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
mbs.AddObject(CoordinateSpringDamper(markerNumbers=[mGroundCoordinate, mCoordinate], stiffness=stopStiffness,
                                     damping=1e4, visualization=VCoordinateSpringDamper(show=False)))

#the cylinder between the ground and the mass, both valves fully open: the head side to the pump, the rod side to the tank
nPressures = mbs.AddNode(NodeGenericODE1(referenceCoordinates=[0, 0], initialCoordinates=[pTank, pTank],
                                         numberOfODE1Coordinates=2))
oCylinder = mbs.AddObject(ObjectConnectorHydraulicActuatorSimple(
    markerNumbers=[mbs.AddMarker(MarkerBodyPosition(bodyNumber=oGround)), mbs.AddMarker(MarkerNodePosition(nodeNumber=nMass))],
    nodeNumbers=[nPressures], offsetLength=0.5, strokeLength=0.3, chamberCrossSection0=A0, chamberCrossSection1=A1,
    hoseVolume0=1e-3, hoseVolume1=1e-3, valveOpening0=1, valveOpening1=-1, oilBulkModulus=1.5e9, actuatorDamping=1e4,
    nominalFlow=2.5e-7, systemPressure=pSystem, tankPressure=pTank, useChamberVolumeChange=True,
    transitionPressureDifference=1e4, #the default: 0.1 bar
    visualization=VObjectConnectorHydraulicActuatorSimple(cylinderRadius=0.06, rodRadius=0.03, pistonRadius=0.05,
                                                          pistonLength=0.02, baseMountRadius=0.04, rodMountRadius=0.03)))
sPressures = mbs.AddSensor(SensorNode(nodeNumber=nPressures, storeInternal=True,
                                      outputVariableType=exu.OutputVariableType.Coordinates))
mbs.Assemble()

simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.numberOfSteps = 1000
simulationSettings.timeIntegration.endTime = 1   #the cylinder stalls at about 0.45 s
simulationSettings.timeIntegration.verboseMode = 1
simulationSettings.timeIntegration.newton.useModifiedNewton = True
simulationSettings.timeIntegration.generalizedAlpha.spectralRadius = 0.7
simulationSettings.solution.file.write = False
simulationSettings.solution.storeInternal = not testIsActive #for the SolutionViewer
simulationSettings.solution.sensors.writePeriod = 0.01

mbs.SolveDynamic(simulationSettings)

if not testIsActive:
    mbs.SolutionViewer()
    mbs.PlotSensor(sPressures, components=[0, 1], labels=['head side', 'rod side'], yLabel='pressure (Pa)')

#the stall: the pressures of pump and tank, and the stop compressed by the force of the cylinder
(p0, p1) = mbs.GetSensorValues(sPressures)
x = mbs.GetNodeOutput(nMass, exu.OutputVariableType.Position)[0]
xStatic = x0 + (pSystem*A0 - pTank*A1)/stopStiffness
exu.Print('pressures - pSystem, pTank:', p0 - pSystem, p1 - pTank, ', position', x, ', static', xStatic)

u = float(x + (p0 + p1)*1e-8)
exu.Print('solution of hydraulicActuatorStallTest=', u)
exu.sys['testResult'] = u
