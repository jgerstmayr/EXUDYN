#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
# 
# Details:  Mini example for class ObjectJointInterface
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
m0 = mbs.AddMarker(MarkerBodyRigid(bodyNumber=b0, localHT=exu.HT(translation=[0.1, 0, 0])))
m1 = mbs.AddMarker(MarkerBodyRigid(bodyNumber=b1, localHT=exu.HT(translation=[-0.1, 0, 0])))
oJoint = mbs.AddObject(ObjectJointInterface(markerNumbers=[m0, m1]))
mbs.Assemble()
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.numberOfSteps = 100
simulationSettings.timeIntegration.endTime = 0.1
mbs.SolveDynamic(simulationSettings)
#the joined body hangs at the first: the force on marker 0 is its weight, -8 kg times g
exu.sys['testResult'] = mbs.GetObjectOutput(oJoint, exu.OutputVariableType.ForceLocal)[1]

exu.Print("example for ObjectJointInterface completed, test result =", exu.sys['testResult'])

