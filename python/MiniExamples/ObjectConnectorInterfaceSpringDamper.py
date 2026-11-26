#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
# 
# Details:  Mini example for class ObjectConnectorInterfaceSpringDamper
# 
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
# 
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
import exudyn.graphics as graphics

import numpy as np

#create an environment for mini example
SC = exu.SystemContainer()
mbs = SC.AddSystem()

oGround=mbs.AddObject(ObjectGround(referencePosition= [0,0,0]))
nGround = mbs.AddNode(NodePointGround(referenceCoordinates=[0,0,0]))

#two rigid bodies joined by a layer at four points of a square of 0.2 x 0.2 in the y-z plane: x of marker 0 is normal
b0 = mbs.CreateRigidBody(inertia=InertiaCuboid(1000, [0.2, 0.2, 0.2]), referencePosition=[0, 0, 0], gravity=[0, -9.81, 0])
b1 = mbs.CreateRigidBody(inertia=InertiaCuboid(1000, [0.2, 0.2, 0.2]), referencePosition=[0.2, 0, 0], gravity=[0, -9.81, 0])
oGround = mbs.CreateGround()
mbs.CreateGenericJoint(itemNumbers=[oGround, b0], position=[0, 0, 0])
A = RotationMatrixY(0.5*pi) #the z axis of the markers, the normal of the layer, along x
m0 = mbs.AddMarker(MarkerBodyRigid(bodyNumber=b0, localHT=exu.HT(rotation=A, translation=[0.1, 0, 0])))
m1 = mbs.AddMarker(MarkerBodyRigid(bodyNumber=b1, localHT=exu.HT(rotation=A, translation=[-0.1, 0, 0])))
mbs.AddObject(ObjectConnectorInterfaceSpringDamper(markerNumbers=[m0, m1], normalStiffness=1e8, tangentialStiffness=1e8,
              normalDamping=1e4, tangentialDamping=1e4, integrationPoints=[[-0.1, -0.1], [0.1, -0.1], [0.1, 0.1], [-0.1, 0.1]],
              integrationWeights=[0.25]*4))
mbs.Assemble()
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.numberOfSteps = 100
simulationSettings.timeIntegration.endTime = 0.1
mbs.SolveDynamic(simulationSettings)
#the joined body hangs at the first: its position, little below the reference
exu.sys['testResult'] = mbs.GetObjectOutputBody(b1, exu.OutputVariableType.Position, [0, 0, 0])[0]

exu.Print("example for ObjectConnectorInterfaceSpringDamper completed, test result =", exu.sys['testResult'])

