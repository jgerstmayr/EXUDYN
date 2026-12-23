#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  A single-acting hydraulic cylinder (ObjectConnectorHydraulicActuatorSimple with chamberCrossSection1 = 0)
#           lifts a mass against gravity until its upper end stop holds it, then its valve opens to the tank and the
#           mass lowers it onto the lower end stop. The end stops are penalty stops at the stroke 0 and strokeLength,
#           whose state is in a NodeGenericData; at rest on a stop the mass is in the static equilibrium of the stop
#           with the pressure force and the weight, with the pressure of the pump or of the tank. The outputs Pressure
#           and Flow give the pressures of the chambers and the flows through the valves. A second cylinder stops with
#           the impact model HuntCrossley, which keeps the impact velocity in the second data coordinate.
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
import exudyn.cMath as cMath #the math functions of the C++ code, the same bits on every platform

testIsActive = exu.sys.get('testIsActive', False)
OV = exu.OutputVariableType

SC = exu.SystemContainer()
mbs = SC.AddSystem()

(pSystem, pTank) = (100e5, 1e5)     #system and tank pressure
(mass, g, A0) = (200., 9.81, 0.002) #the mass, gravity and the cross section of the head side
(offsetLength, strokeLength) = (0.5, 0.3)
(stopStiffness, stopDamping) = (1e7, 2e4)
nominalFlow = 3.3e-7
s0 = 0.05                           #the initial stroke
tLower = 1.                         #the valve opens to the tank at this time

oGround = mbs.CreateGround()
mBase = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oGround))

def Cylinder(x, impactModel, damping, restitution=1.):
    """a vertical single-acting cylinder at x, which carries a mass; returns the mass node, the cylinder, the pressure
    and the data node"""
    oMass = mbs.CreateMassPoint(referencePosition=[x, offsetLength + s0, 0], mass=mass, gravity=[0, -g, 0],
                                drawSize=0.08)
    nMass = mbs.GetObject(oMass)['nodeNumber']
    mBaseX = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oGround, localPosition=[x, 0, 0]))
    #the pressure p0 that holds the weight; p1 has no area and stays at the tank pressure, its valve closed
    nPressures = mbs.AddNode(NodeGenericODE1(referenceCoordinates=[0, 0], initialCoordinates=[mass*g/A0, pTank],
                                             numberOfODE1Coordinates=2))
    nStops = mbs.AddNode(NodeGenericData(initialCoordinates=[0]*(1 if impactModel == exu.ContactImpactModel.Linear else 2),
                                         numberOfDataCoordinates=1 if impactModel == exu.ContactImpactModel.Linear else 2))
    oCylinder = mbs.AddObject(ObjectConnectorHydraulicActuatorSimple(
        markerNumbers=[mBaseX, mbs.AddMarker(MarkerNodePosition(nodeNumber=nMass))], nodeNumbers=[nPressures, nStops],
        offsetLength=offsetLength, strokeLength=strokeLength, chamberCrossSection0=A0, chamberCrossSection1=0,
        hoseVolume0=1e-4, hoseVolume1=1e-4, valveOpening0=1, valveOpening1=0, oilBulkModulus=1.5e9,
        nominalFlow=nominalFlow, systemPressure=pSystem, tankPressure=pTank, useChamberVolumeChange=True,
        limitStopsStiffness=stopStiffness, limitStopsDamping=damping, impactModel=impactModel,
        restitutionCoefficient=restitution,
        visualization=VObjectConnectorHydraulicActuatorSimple(cylinderRadius=0.04, rodRadius=0.015, pistonRadius=0.035,
                                                              pistonLength=0.02, baseMountRadius=0.03, rodMountRadius=0.02)))
    return nMass, oCylinder, nPressures, nStops

(nMass, oCylinder, nPressures, nStops) = Cylinder(0, exu.ContactImpactModel.Linear, stopDamping)
(nMassHC, oCylinderHC, nPressuresHC, nStopsHC) = Cylinder(0.3, exu.ContactImpactModel.HuntCrossley, 0., restitution=0.5)

sPressure = mbs.AddSensor(SensorObject(objectNumber=oCylinder, outputVariableType=OV.Pressure, storeInternal=True))
sFlow = mbs.AddSensor(SensorObject(objectNumber=oCylinder, outputVariableType=OV.Flow, storeInternal=True))
sForce = mbs.AddSensor(SensorObject(objectNumber=oCylinder, outputVariableType=OV.Force, storeInternal=True))
sPosition = mbs.AddSensor(SensorNode(nodeNumber=nMass, outputVariableType=OV.Position, storeInternal=True))
sStops = mbs.AddSensor(SensorNode(nodeNumber=nStops, outputVariableType=OV.Coordinates, storeInternal=True))

def PreStepUserFunction(mbs, t):
    """the valves of the head sides: to the pump, from tLower on switched to the tank within 0.05 s"""
    for o in [oCylinder, oCylinderHC]:
        mbs.SetObjectParameter(o, 'valveOpening0', 1 - 2*min(1, max(0, (t - tLower)/0.05)))
    return True
mbs.SetPreStepUserFunction(PreStepUserFunction)

#a cylinder with end stops needs the data node
SC2 = exu.SystemContainer()
mbs2 = SC2.AddSystem()
nP2 = mbs2.AddNode(NodeGenericODE1(referenceCoordinates=[0, 0], initialCoordinates=[1e5, 1e5], numberOfODE1Coordinates=2))
n2 = mbs2.AddNode(NodePoint(referenceCoordinates=[0, 0.6, 0]))
mbs2.AddObject(ObjectMassPoint(nodeNumber=n2, mass=1))
mbs2.AddObject(ObjectConnectorHydraulicActuatorSimple(
    markerNumbers=[mbs2.AddMarker(MarkerBodyPosition(bodyNumber=mbs2.AddObject(ObjectGround()))), mbs2.AddMarker(MarkerNodePosition(nodeNumber=n2))],
    nodeNumbers=[nP2], offsetLength=0.5, strokeLength=0.3, chamberCrossSection0=A0, hoseVolume0=1e-4, hoseVolume1=1e-4,
    oilBulkModulus=1.5e9, nominalFlow=nominalFlow, limitStopsStiffness=stopStiffness))
errorPrintToConsole = exu.config.printToConsole
exu.config.printToConsole = False
try:
    mbs2.Assemble()
    missingDataNode = False
except exu.ExudynError:
    missingDataNode = True
exu.config.printToConsole = errorPrintToConsole
mbs.Assemble()

simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.numberOfSteps = 4000
simulationSettings.timeIntegration.endTime = 4.
simulationSettings.timeIntegration.verboseMode = 1
simulationSettings.timeIntegration.newton.useModifiedNewton = True
simulationSettings.timeIntegration.generalizedAlpha.spectralRadius = 0.7
simulationSettings.timeIntegration.discontinuous.useRecommendedStepSize = True #the steps to the switches of the stops
simulationSettings.solution.file.write = False
simulationSettings.solution.storeInternal = not testIsActive #for the SolutionViewer
simulationSettings.solution.sensors.writePeriod = 0.01

mbs.SolveDynamic(simulationSettings)

if not testIsActive:
    mbs.SolutionViewer()
    mbs.PlotSensor([sPosition, sPressure, sFlow], components=[1, 0, 0], labels=['position y', 'pressure p0', 'flow Q0'])

#static equilibria of the stops with the weight: k (s - L_s) = p_s A0 - m g at the upper and k s = p_t A0 - m g at the lower
sUpperStatic = strokeLength + (pSystem*A0 - mass*g)/stopStiffness
sLowerStatic = (pTank*A0 - mass*g)/stopStiffness
sLower = mbs.GetNodeOutput(nMass, OV.Position)[1] - offsetLength
sLowerHC = mbs.GetNodeOutput(nMassHC, OV.Position)[1] - offsetLength
pLower = mbs.GetObjectOutput(oCylinder, OV.Pressure)
dataHC = mbs.GetNodeOutput(nStopsHC, OV.Coordinates)

#the state at the upper stop, at the last stored time before the valve opens to the tank
iUpper = np.searchsorted(mbs.GetSensorStoredData(sPosition)[:, 0], tLower - 1e-8) - 1
sUpper = mbs.GetSensorStoredData(sPosition)[iUpper, 2] - offsetLength
pUpper = mbs.GetSensorStoredData(sPressure)[iUpper, 1:]
stateUpper = mbs.GetSensorStoredData(sStops)[iUpper, 1]

#the outputs: Pressure the coordinates of the node, Flow the flow through the valve of each stored pressure, while moving
pressures = mbs.GetSensorStoredData(sPressure)
flows = mbs.GetSensorStoredData(sFlow)
moving = (pressures[:, 0] > 0.05) & (pressures[:, 0] < 0.25) #extending, the valve open to the pump
flowExpected = nominalFlow*np.sqrt(pSystem - pressures[moving, 1])
errorFlow = np.max(np.abs(flows[moving, 1] - flowExpected))/nominalFlow/np.sqrt(pSystem)
errorPressure = np.max(np.abs(np.array(pLower) - mbs.GetNodeOutput(nPressures, OV.Coordinates)))
#the force of the cylinder at rest on the lower stop holds the weight: f = -p0 A0 + k s = -m g
forceLower = cMath.norm(mbs.GetObjectOutput(oCylinder, OV.Force))

exu.Print('upper stop: stroke - static', sUpper - sUpperStatic, ', state', stateUpper, ', pressures - [pSystem, pTank]',
          pUpper[0] - pSystem, pUpper[1] - pTank)
exu.Print('lower stop: stroke - static', sLower - sLowerStatic, ', HuntCrossley', sLowerHC - sLowerStatic,
          ', impact velocity', dataHC[1], ', pressure - pTank', pLower[0] - pTank, ', force - m g', forceLower - mass*g)
exu.Print('Flow against the valve, relative:', errorFlow, '; Pressure against the node:', errorPressure,
          '; missing data node raises:', missingDataNode)
checks = [abs(sUpper - sUpperStatic) < 1e-6, stateUpper > 0, abs(pUpper[0] - pSystem) < 1e2, pUpper[1] == pTank,
          abs(sLower - sLowerStatic) < 1e-6, abs(sLowerHC - sLowerStatic) < 1e-6, dataHC[0] < 0, dataHC[1] > 0.01,
          abs(pLower[0] - pTank) < 1e2, abs(forceLower - mass*g) < 1e-2*mass*g,
          errorFlow < 1e-12, errorPressure == 0, np.sum(moving) > 5, missingDataNode]
exu.Print('checks:', checks)

u = float(sum(checks) + sUpper + sLower + sLowerHC + dataHC[1]*0.1)
exu.Print('solution of hydraulicActuatorEndStopsTest=', u)
exu.sys['testResult'] = u
