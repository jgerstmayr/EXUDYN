#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The rotation of a joint over several turns: a disc on a revolute joint, accelerated by a torque, turns
#           about 5 times; SensorBody and SensorObject with continuousRotation=True measure its angle beyond +-pi,
#           against the closed form phi = omega0*t + alpha*t^2/2 and against a MarkerBodiesRelativeRotationCoordinate
#           with a data node, which continues the angle at every step. A second disc is driven over several turns
#           by an ObjectConnectorCoordinate on such a marker (a servo-constraint), its torque J*a. A second
#           simulation continues the first: the sensor starts from the wrapped value, unless
#           SetSensorContinuousReference gives the value to continue from.
#           The result is the number of checks that pass plus the final angles.
#
# Author:   Johannes Gerstmayr
# Date:     2026-11-30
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

oGround = mbs.CreateGround(referencePosition=[0,0,0])
nGround = mbs.AddNode(NodePointGround())
mGroundCoordinate = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0))

radius = 0.2
inertia = InertiaCylinder(density=1000, length=0.05, outerRadius=radius, axis=2)
Jz = inertia.GetInertia6D()[2]
omega0 = 10.     #initial angular velocity of the free disc
alpha = 5.       #its angular acceleration
torque = alpha*Jz
aServo = 8.      #angular acceleration prescribed for the driven disc

def Disc(x, color, omega=0):
    graphicsDisc = [graphics.Cylinder(pAxis=[0,0,-0.025], vAxis=[0,0,0.05], radius=radius, color=color, nTiles=32),
                    graphics.Brick(centerPoint=[0.6*radius,0,0.03], size=[0.8*radius,0.04,0.01], color=graphics.color.grey)]
    return mbs.CreateRigidBody(inertia=inertia, referencePosition=[x,0,0], initialAngularVelocity=[0,0,omega],
                               graphicsDataList=graphicsDisc)

#the free disc, accelerated by a torque about its joint axis
bFree = Disc(0, graphics.color.orange, omega0)
jFree = mbs.CreateRevoluteJoint(itemNumbers=[oGround, bFree], position=[0,0,0], axis=[0,0,1])
mbs.CreateTorque(itemNumber=bFree, loadVector=[0,0,torque])

#the driven disc: the relative rotation marker continues its angle in a data node; the coordinate constraint prescribes it
bDriven = Disc(0.6, graphics.color.dodgerblue)
jDriven = mbs.CreateRevoluteJoint(itemNumbers=[oGround, bDriven], position=[0.6,0,0], axis=[0,0,1])
nDataDriven = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=1, initialCoordinates=[0]))
mRelDriven = mbs.AddMarker(MarkerBodiesRelativeRotationCoordinate(bodyNumbers=[oGround, bDriven], axis0=[0,0,1],
                                                                 nodeNumber=nDataDriven))
oServo = mbs.AddObject(ObjectConnectorCoordinate(markerNumbers=[mGroundCoordinate, mRelDriven],
                       offsetUserFunction=lambda mbs, t, itemNumber, offset: 0.5*aServo*t**2,
                       offsetUserFunction_t=lambda mbs, t, itemNumber, offset: aServo*t))

#the angle of the free disc in a data node, continued at every step
nDataFree = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=1, initialCoordinates=[0]))
mbs.AddMarker(MarkerBodiesRelativeRotationCoordinate(bodyNumbers=[oGround, bFree], axis0=[0,0,1], nodeNumber=nDataFree))

sBody = mbs.AddSensor(SensorBody(bodyNumber=bFree, outputVariableType=exu.OutputVariableType.Rotation,
                                 continuousRotation=True, storeInternal=True))
sBodyWrapped = mbs.AddSensor(SensorBody(bodyNumber=bFree, outputVariableType=exu.OutputVariableType.Rotation,
                                        storeInternal=True))
sJoint = mbs.AddSensor(SensorObject(objectNumber=jFree, outputVariableType=exu.OutputVariableType.Rotation,
                                    continuousRotation=True, storeInternal=True))
sDataFree = mbs.AddSensor(SensorNode(nodeNumber=nDataFree, outputVariableType=exu.OutputVariableType.Coordinates,
                                     storeInternal=True))
sDriven = mbs.AddSensor(SensorBody(bodyNumber=bDriven, outputVariableType=exu.OutputVariableType.Rotation,
                                   continuousRotation=True, storeInternal=True))
sServo = mbs.AddSensor(SensorObject(objectNumber=oServo, outputVariableType=exu.OutputVariableType.Force,
                                    storeInternal=True))
mbs.Assemble()

tEnd = 2
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.numberOfSteps = 2000
simulationSettings.timeIntegration.endTime = tEnd
simulationSettings.solution.sensors.writePeriod = 0.01
simulationSettings.timeIntegration.verboseMode = 0
mbs.SolveDynamic(simulationSettings)

def Phi(t): return omega0*t + 0.5*alpha*t**2

checks = []
dataBody = mbs.GetSensorStoredData(sBody)
dataWrapped = mbs.GetSensorStoredData(sBodyWrapped)
dataJoint = mbs.GetSensorStoredData(sJoint)
dataFree = mbs.GetSensorStoredData(sDataFree)
times = dataBody[:,0]
errorBody = np.max(np.abs(dataBody[:,3] - Phi(times)))
exu.Print('free disc: angle at the end', dataBody[-1,3], ', closed form', Phi(tEnd), ', largest error', errorBody)
checks += [errorBody < 1e-4*Phi(tEnd), Phi(tEnd) > 8*np.pi]           #several turns, measured continuously; the error of the time integration
checks += [np.max(np.abs(dataWrapped[:,3])) <= np.pi]                  #without the flag: wrapped
checks += [np.max(np.abs(dataJoint[:,3] - dataBody[:,3])) < 1e-8]      #the joint measures the same
checks += [np.max(np.abs(dataFree[:,1] - dataBody[:,3])) < 1e-8]       #the marker with its data node as well
checks += [np.max(np.abs(dataBody[:,1:3])) < 1e-8]                     #no rotation about x and y
checks += [abs(mbs.GetSensorValues(sBody)[2] - dataBody[-1,3]) < 1e-12] #GetSensorValues continues from the last write

#the driven disc: over several turns, the torque that drives it
dataDriven = mbs.GetSensorStoredData(sDriven)
dataServo = mbs.GetSensorStoredData(sServo)
errorDriven = np.max(np.abs(dataDriven[:,3] - 0.5*aServo*dataDriven[:,0]**2))
exu.Print('driven disc: angle at the end', dataDriven[-1,3], ', largest error', errorDriven, ', torque', dataServo[-1,1], 'J*a =', Jz*aServo)
checks += [errorDriven < 1e-8, dataDriven[-1,3] > 4*np.pi]
checks += [abs(abs(dataServo[-1,1]) - Jz*aServo) < 1e-4*Jz*aServo]

#a second simulation continues the first: the sensor starts from the wrapped value, unless its reference is set
mbs.systemData.SetSystemState(mbs.systemData.GetSystemState(), configuration=exu.ConfigurationType.Initial)
simulationSettings.timeIntegration.startTime = tEnd
simulationSettings.timeIntegration.endTime = tEnd + 0.5
simulationSettings.timeIntegration.numberOfSteps = 500
simulationSettings.timeIntegration.generalizedAlpha.checkInitialConstraints = False #the drift of the velocity constraint at the end of the first
mbs.SolveDynamic(simulationSettings)
dataJoint2 = mbs.GetSensorStoredData(sJoint)
checks += [abs(dataJoint2[0,3] - Phi(tEnd)) > np.pi and abs(dataJoint2[0,3]) <= np.pi] #from the wrapped value

mbs.systemData.SetSystemState(mbs.systemData.GetSystemState(), configuration=exu.ConfigurationType.Initial)
mbs.SetSensorContinuousReference(sBody, [0, 0, mbs.GetNodeOutput(nDataFree, exu.OutputVariableType.Coordinates)])
simulationSettings.timeIntegration.startTime = tEnd + 0.5
simulationSettings.timeIntegration.endTime = tEnd + 1
mbs.SolveDynamic(simulationSettings)
dataBody3 = mbs.GetSensorStoredData(sBody)
errorBody3 = np.max(np.abs(dataBody3[:,3] - Phi(dataBody3[:,0])))
exu.Print('continued with SetSensorContinuousReference: angle at the end', dataBody3[-1,3], ', closed form',
          Phi(tEnd+1), ', largest error', errorBody3)
checks += [errorBody3 < 1e-4*Phi(tEnd+1)]

#the flag needs the output Rotation
mbs.AddSensor(SensorBody(bodyNumber=bFree, outputVariableType=exu.OutputVariableType.Position, continuousRotation=True))
try:
    mbs.Assemble()
    checks += [False]
except exu.ModelError:
    checks += [True]

u = sum(checks) + dataBody3[-1,3] + dataDriven[-1,3]
exu.Print('checks:', checks)
exu.Print('solution of sensorContinuousRotationTest=', u)
exu.sys['testResult'] = u

if not testIsActive:
    mbs.SolutionViewer()
    import exudyn.plot
    mbs.PlotSensor([sBody, sBodyWrapped, sDriven], components=[2,2,2], labels=['continuous', 'wrapped', 'driven'])
