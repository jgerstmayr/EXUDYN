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

#two rigid bodies joined at their frames: a rigid marker has no fields
b0 = mbs.CreateRigidBody(inertia=InertiaCuboid(1000, [0.2, 0.2, 0.2]), referencePosition=[0, 0, 0], gravity=[0, -9.81, 0])
b1 = mbs.CreateRigidBody(inertia=InertiaCuboid(1000, [0.2, 0.2, 0.2]), referencePosition=[0.2, 0, 0], gravity=[0, -9.81, 0])
oGround = mbs.CreateGround()
mbs.CreateGenericJoint(itemNumbers=[oGround, b0], position=[0, 0, 0])
m0 = mbs.AddMarker(MarkerBodyRigid(bodyNumber=b0, localPosition=[0.1, 0, 0]))
m1 = mbs.AddMarker(MarkerBodyRigid(bodyNumber=b1, localPosition=[-0.1, 0, 0]))
mbs.AddObject(ObjectConnectorInterfaceSpringDamper(markerNumbers=[m0, m1], stiffness=1e8, rotationalStiffness=1e6,
                                          damping=1e3, rotationalDamping=1e1))
mbs.Assemble()
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.numberOfSteps = 100
simulationSettings.timeIntegration.endTime = 0.1
mbs.SolveDynamic(simulationSettings)
#the joined body hangs at the first: its displacement is that of a rigid lever, small
exu.sys['testResult'] = mbs.GetObjectOutputBody(b1, exu.OutputVariableType.Position, [0, 0, 0])[0]

exu.Print("example for ObjectConnectorInterfaceSpringDamper completed, test result =", exu.sys['testResult'])

