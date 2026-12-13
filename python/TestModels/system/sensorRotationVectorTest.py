#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The rotation of bodies and joints over several turns, measured by sensors with the output RotationVector:
#           (a) a disc on a revolute joint, accelerated by a torque, turns about 5 times; SensorBody, SensorObject on
#               the joint, SensorMarker and SensorNode measure its angle beyond +-pi, against the closed form
#               phi = omega0*t + alpha*t^2/2 and against a MarkerBodiesRelativeRotationCoordinate with a data node,
#               which continues the angle at every step;
#           (b) three free bodies spinning about x, y and z: RotationVector follows the angle about each axis, while
#               the Tait-Bryan angles of Rotation wrap, about y already at 90 degrees;
#           (c) a second disc driven over several turns by an ObjectConnectorCoordinate on such a marker (a
#               servo-constraint), its torque J*a;
#           (d) a second simulation starts from the principal value, from a row set by SetSensorStoredData, or
#               continues the stored rows with solution.sensors.append;
#           (e) a write period too long for the rotation gives the warning sensor.rotationVectorWritePeriod; the index of
#               SetSensorStoredData counts as for a Python list; RotationVector needs storeInternal and is refused by
#               the Get...Output functions.
#           The result is the number of checks that pass plus the final angles.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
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
OVT = exu.OutputVariableType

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
omegaFree = 7.   #angular velocity of the free bodies of (b)

def Disc(position, color, angularVelocity=[0,0,0], inertiaDisc=inertia):
    graphicsDisc = [graphics.Cylinder(pAxis=[0,0,-0.025], vAxis=[0,0,0.05], radius=radius, color=color, nTiles=32),
                    graphics.Brick(centerPoint=[0.6*radius,0,0.03], size=[0.8*radius,0.04,0.01], color=graphics.color.grey)]
    return mbs.CreateRigidBody(inertia=inertiaDisc, referencePosition=position, initialAngularVelocity=angularVelocity,
                               graphicsDataList=graphicsDisc, returnDict=True)

#(a) the free disc, accelerated by a torque about its joint axis
dFree = Disc([0,0,0], graphics.color.orange, [0,0,omega0])
bFree = dFree['bodyNumber']
jFree = mbs.CreateRevoluteJoint(itemNumbers=[oGround, bFree], position=[0,0,0], axis=[0,0,1])
mbs.CreateTorque(itemNumber=bFree, loadVector=[0,0,torque])

#the angle of the free disc in a data node, continued at every step
nDataFree = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=1, initialCoordinates=[0]))
mbs.AddMarker(MarkerBodiesRelativeRotationCoordinate(bodyNumbers=[oGround, bFree], axis0=[0,0,1], nodeNumber=nDataFree))
mRigidFree = mbs.AddMarker(MarkerNodeRigid(nodeNumber=dFree['nodeNumber']))

sBody = mbs.AddSensor(SensorBody(bodyNumber=bFree, outputVariableType=OVT.RotationVector, storeInternal=True))
sBodyWrapped = mbs.AddSensor(SensorBody(bodyNumber=bFree, outputVariableType=OVT.Rotation, storeInternal=True))
sJoint = mbs.AddSensor(SensorObject(objectNumber=jFree, outputVariableType=OVT.RotationVector, storeInternal=True))
sMarker = mbs.AddSensor(SensorMarker(markerNumber=mRigidFree, outputVariableType=OVT.RotationVector, storeInternal=True))
sNode = mbs.AddSensor(SensorNode(nodeNumber=dFree['nodeNumber'], outputVariableType=OVT.RotationVector, storeInternal=True))
sDataFree = mbs.AddSensor(SensorNode(nodeNumber=nDataFree, outputVariableType=OVT.Coordinates, storeInternal=True))

#(b) three free bodies spinning about x, y and z, about principal axes; no joint
inertiaCube = InertiaCuboid(density=1000, sideLengths=[0.2,0.3,0.4])
sSpin = []
sSpinWrapped = []
for (i, axis) in enumerate(np.eye(3)):
    d = Disc([1.5, 0.6*i, 0], graphics.color.lightgreen, omegaFree*axis, inertiaCube)
    sSpin += [mbs.AddSensor(SensorBody(bodyNumber=d['bodyNumber'], outputVariableType=OVT.RotationVector, storeInternal=True))]
    sSpinWrapped += [mbs.AddSensor(SensorBody(bodyNumber=d['bodyNumber'], outputVariableType=OVT.Rotation, storeInternal=True))]

#(c) the driven disc: the relative rotation marker continues its angle in a data node; the coordinate constraint prescribes it
bDriven = Disc([0.6,0,0], graphics.color.dodgerblue)['bodyNumber']
jDriven = mbs.CreateRevoluteJoint(itemNumbers=[oGround, bDriven], position=[0.6,0,0], axis=[0,0,1])
nDataDriven = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=1, initialCoordinates=[0]))
mRelDriven = mbs.AddMarker(MarkerBodiesRelativeRotationCoordinate(bodyNumbers=[oGround, bDriven], axis0=[0,0,1],
                                                                 nodeNumber=nDataDriven))
oServo = mbs.AddObject(ObjectConnectorCoordinate(markerNumbers=[mGroundCoordinate, mRelDriven],
                       offsetUserFunction=lambda mbs, t, itemNumber, offset: 0.5*aServo*t**2,
                       offsetUserFunction_t=lambda mbs, t, itemNumber, offset: aServo*t))
sDriven = mbs.AddSensor(SensorObject(objectNumber=jDriven, outputVariableType=OVT.RotationVector, storeInternal=True))
sServo = mbs.AddSensor(SensorObject(objectNumber=oServo, outputVariableType=OVT.Force, storeInternal=True))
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
dataFree = mbs.GetSensorStoredData(sDataFree)
times = dataBody[:,0]
errorBody = np.max(np.abs(dataBody[:,3] - Phi(times)))
exu.Print('(a) free disc: angle at the end', dataBody[-1,3], ', closed form', Phi(tEnd), ', largest error', errorBody)
checks += [errorBody < 1e-4*Phi(tEnd), Phi(tEnd) > 8*np.pi]          #several turns, measured continuously; the error of the time integration
checks += [np.max(np.abs(dataWrapped[:,3])) <= np.pi]                 #Rotation wraps
for s in [sJoint, sMarker, sNode]:                                    #the joint, the marker and the node measure the same
    checks += [np.max(np.abs(mbs.GetSensorStoredData(s)[:,1:] - dataBody[:,1:])) < 1e-8]
checks += [np.max(np.abs(dataFree[:,1] - dataBody[:,3])) < 1e-8]      #the marker with its data node as well
checks += [np.max(np.abs(dataBody[:,1:3])) < 1e-8]                    #no rotation about x and y
checks += [abs(mbs.GetSensorValues(sBody)[2] - dataBody[-1,3]) < 1e-12] #GetSensorValues continues from the last row
checks += [len(mbs.GetSensorStoredData(sBody)) == len(times)]         #and stores nothing

#(b) the free bodies: the angle about each axis, while Rotation wraps
for i in range(3):
    dataSpin = mbs.GetSensorStoredData(sSpin[i])
    dataSpinWrapped = mbs.GetSensorStoredData(sSpinWrapped[i])
    checks += [np.max(np.abs(dataSpin[:,1+i] - omegaFree*dataSpin[:,0])) < 1e-5*omegaFree*tEnd] #the error of the time integration
    checks += [np.max(np.abs(np.delete(dataSpin[:,1:], i, axis=1))) < 1e-8]
    checks += [np.max(np.abs(dataSpinWrapped[:,1+i])) <= (0.5 if i == 1 else 1)*np.pi + 1e-12]
exu.Print('(b) free bodies: angles at the end', [mbs.GetSensorStoredData(s)[-1,1+i] for (i, s) in enumerate(sSpin)],
          ', omega*t =', omegaFree*tEnd)

#(c) the driven disc: over several turns, the torque that drives it
dataDriven = mbs.GetSensorStoredData(sDriven)
dataServo = mbs.GetSensorStoredData(sServo)
errorDriven = np.max(np.abs(dataDriven[:,3] - 0.5*aServo*dataDriven[:,0]**2))
exu.Print('(c) driven disc: angle at the end', dataDriven[-1,3], ', largest error', errorDriven, ', torque', dataServo[-1,1], 'J*a =', Jz*aServo)
checks += [errorDriven < 1e-8, dataDriven[-1,3] > 4*np.pi]
checks += [abs(abs(dataServo[-1,1]) - Jz*aServo) < 1e-4*Jz*aServo]

#(d) a second simulation: from the principal value; from a row set by SetSensorStoredData; with sensors.append
def Continue(t0, t1):
    mbs.systemData.SetSystemState(mbs.systemData.GetSystemState(), configuration=exu.ConfigurationType.Initial)
    simulationSettings.timeIntegration.startTime = t0
    simulationSettings.timeIntegration.endTime = t1
    simulationSettings.timeIntegration.numberOfSteps = 500
    simulationSettings.timeIntegration.generalizedAlpha.checkInitialConstraints = False #the drift of the velocity constraint at the end of the first
    mbs.SolveDynamic(simulationSettings)

Continue(tEnd, tEnd + 0.5)
dataJoint2 = mbs.GetSensorStoredData(sJoint)
checks += [abs(dataJoint2[0,3] - Phi(tEnd)) > np.pi and abs(dataJoint2[0,3]) <= np.pi] #from the principal value

mbs.SetSensorStoredData(sBody, -1, [tEnd + 0.5, 0, 0, mbs.GetNodeOutput(nDataFree, OVT.Coordinates)])
Continue(tEnd + 0.5, tEnd + 1)
dataBody3 = mbs.GetSensorStoredData(sBody)
errorBody3 = np.max(np.abs(dataBody3[:,3] - Phi(dataBody3[:,0])))
exu.Print('(d) continued from SetSensorStoredData: angle at the end', dataBody3[-1,3], ', closed form',
          Phi(tEnd+1), ', largest error', errorBody3)
checks += [errorBody3 < 1e-4*Phi(tEnd+1), dataBody3[0,0] == tEnd + 0.5]

mbs.SetSensorStoredData(sBody, -1, list(dataBody3[-1])) #a row set before appending counts for that simulation only
simulationSettings.solution.sensors.append = True
Continue(tEnd + 1, tEnd + 1.5)
simulationSettings.solution.sensors.append = False
dataBody4 = mbs.GetSensorStoredData(sBody)
checks += [len(dataBody4) > len(dataBody3), np.max(np.abs(dataBody4[:,3] - Phi(dataBody4[:,0]))) < 1e-4*Phi(tEnd+1.5)]

#(e) a write period too long: the joint turns about 3 rad between two writes
warningsBefore = exu.diagnostics.warnings.counts.get('sensor.rotationVectorWritePeriod', 0)
simulationSettings.solution.sensors.writePeriod = 0.11 #the joint turns about pi between two writes; the warning fires for pi/2 to 3 pi/2
Continue(tEnd + 1.5, tEnd + 2)
simulationSettings.solution.sensors.writePeriod = 0.01
checks += [exu.diagnostics.warnings.counts.get('sensor.rotationVectorWritePeriod', 0) > warningsBefore]
checks += [abs(mbs.GetSensorStoredData(sBody)[0,3]) <= np.pi] #without append from the principal value again

#the index of SetSensorStoredData as for a list: replace row 0 and the last row, append beyond the end; -1 of no rows appends
sEmpty = mbs.AddSensor(SensorBody(bodyNumber=bFree, storeInternal=True, outputVariableType=OVT.Position))
mbs.SetSensorStoredData(sEmpty, -1, [0, 1, 2, 3])
checks += [mbs.GetSensorStoredData(sEmpty).shape == (1, 4)]
nRows = len(mbs.GetSensorStoredData(sSpin[0]))
mbs.SetSensorStoredData(sSpin[0], 0, [0, 1, 2, 3])
sSpin[0].SetStoredData(-1, [9, 4, 5, 6]) #the same through the sensor index
mbs.SetSensorStoredData(sSpin[0], nRows + 5, [10, 7, 8, 9])
data = mbs.GetSensorStoredData(sSpin[0])
checks += [len(data) == nRows + 1, list(data[0]) == [0, 1, 2, 3], list(data[-2]) == [9, 4, 5, 6], list(data[-1]) == [10, 7, 8, 9]]
for (index, row) in [(-nRows - 2, [0, 0, 0, 0]), (0, [0, 0, 0])]: #out of range; wrong length
    try:
        mbs.SetSensorStoredData(sSpin[0], index, row)
        checks += [False]
    except (IndexError, ValueError):
        checks += [True]
try: #only for the Get...Output functions of a sensor
    mbs.GetObjectOutputBody(bFree, OVT.RotationVector)
    checks += [False]
except ValueError:
    checks += [True]
mbs.AddSensor(SensorBody(bodyNumber=bFree, outputVariableType=OVT.RotationVector)) #needs storeInternal
try:
    mbs.Assemble()
    checks += [False]
except exu.ModelError:
    checks += [True]

u = sum(checks) + dataBody3[-1,3] + dataDriven[-1,3]
exu.Print('checks:', checks)
exu.Print('solution of sensorRotationVectorTest=', u)
exu.sys['testResult'] = u

if not testIsActive:
    mbs.SolutionViewer()
    import exudyn.plot
    mbs.PlotSensor([sBody, sBodyWrapped, sDriven], components=[2,2,2], labels=['RotationVector', 'Rotation', 'driven'])
