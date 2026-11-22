#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
# 
# Details:  Mini example for class ObjectJointCurve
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

#a mass point slides under gravity on a straight line, inclined by 30 degrees, on the ground
import exudyn.curves as curves
ground = mbs.CreateGround()
mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground))
direction = [0.5*np.sqrt(3), -0.5, 0] #30 degrees down
segments = curves.CurveMatrix([curves.LineSegment([0, 0, 0], 2*np.array(direction))])
mCurve = mbs.AddMarker(MarkerRigidCurve(markerNumber=mGround, segments=segments))
mass = mbs.CreateMassPoint(referencePosition=[0, 0, 0], mass=1, gravity=[0, -10, 0],
                           graphicsDataList=[graphics.Sphere(radius=0.05, color=graphics.color.red)])
mMass = mbs.AddMarker(MarkerBodyPosition(bodyNumber=mass))
nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=2, initialCoordinates=[0, 0])) #segment 0, s = 0
joint = mbs.AddObject(ObjectJointCurve(markerNumbers=[mMass, mCurve], nodeNumber=nData))

mbs.Assemble()
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.endTime = 0.5
mbs.SolveDynamic(simulationSettings)
#s = g sin(30 deg) t^2/2 = 0.625
exu.sys['testResult'] = mbs.GetObjectOutput(joint, exu.OutputVariableType.SlidingCoordinate)

exu.Print("example for ObjectJointCurve completed, test result =", exu.sys['testResult'])

