#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  SensorUserFunction with itemNumbers (#2977): the user function gets the item numbers instead of sensor
#           numbers and reads the items through mbs - here the total kinetic energy of a group of three bodies,
#           a mass point, a rigid body and a 1D mass, which move freely, so that their energy is that of the start;
#           a sensor with both sensorNumbers and itemNumbers is refused at Assemble.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-10-13
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import numpy as np

SC = exu.SystemContainer()
mbs = SC.AddSystem()

#three bodies of different kinds, moving freely
m = 2.
massPoint = mbs.CreateMassPoint(referencePosition=[0, 0, 0], initialVelocity=[1, 2, 0], mass=m)
inertia = InertiaCuboid(density=1000, sideLengths=[0.2, 0.1, 0.1])
omega = [0, 0, 3]
rigidBody = mbs.CreateRigidBody(inertia=inertia, referencePosition=[1, 0, 0], initialVelocity=[0, 0.5, 0],
                                initialAngularVelocity=omega)
node1D = mbs.AddNode(Node1D(referenceCoordinates=[0], initialVelocities=[-1.5]))
mass1D = mbs.AddObject(Mass1D(nodeNumber=node1D, mass=m))

def UFkineticEnergy(mbs, t, numbers, factors, configuration):
    """the kinetic energy of the bodies whose numbers the sensor got"""
    return [sum(mbs.GetObjectOutputBody(i, exu.OutputVariableType.KineticEnergy, configuration=configuration)
                for i in numbers)]

sensor = mbs.AddSensor(SensorUserFunction(itemNumbers=[massPoint, rigidBody, mass1D], sensorUserFunction=UFkineticEnergy,
                                          storeInternal=True, writeToFile=False))
mbs.Assemble()

simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.numberOfSteps = 100
simulationSettings.timeIntegration.endTime = 1
simulationSettings.timeIntegration.verboseMode = 0
simulationSettings.solution.file.write = False
mbs.SolveDynamic(simulationSettings)

#the energy of the start: 1/2 m v^2 of the mass point and the 1D mass, 1/2 m v^2 + 1/2 omega^T J omega of the rigid body
exact = 0.5*m*(1**2 + 2**2) + 0.5*m*1.5**2 + 0.5*inertia.Mass()*0.5**2 + 0.5*np.array(omega) @ inertia.InertiaCOM() @ omega
energies = mbs.GetSensorStoredData(sensor)[:, 1]
error = np.max(np.abs(energies - exact)) #the generalized-alpha method dissipates a little of the rotation
direct = sum(mbs.GetObjectOutputBody(i, exu.OutputVariableType.KineticEnergy) for i in [massPoint, rigidBody, mass1D])
exu.Print('kinetic energy', energies[-1], 'exact', exact, '; largest error over time', error)

#both lists given: refused at Assemble
mbs2 = SC.AddSystem()
sensorB = mbs2.AddSensor(SensorNode(nodeNumber=mbs2.AddNode(NodePointGround()), storeInternal=True,
                                    outputVariableType=exu.OutputVariableType.Position))
mbs2.AddSensor(SensorUserFunction(sensorNumbers=[sensorB], itemNumbers=[0], sensorUserFunction=UFkineticEnergy))
refused = 0
try:
    mbs2.Assemble()
except ValueError as e:
    refused = int('sensorNumbers and itemNumbers are both given' in str(e))
exu.Print('both lists refused:', bool(refused))

u = energies[-1] + int(error > 1e-6) + int(energies[-1] != direct) + (1 - refused)
exu.Print('solution of sensorUserFunctionItemsTest=', u)

exu.sys['testResult'] = u
