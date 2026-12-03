#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
# 
# Details:  Mini example for class ObjectContactCircleCurve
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

#a wheel of radius 0.2 with its axis along y, dropped onto a fixed tube along x (the tube radius 0.02); the wheel
#moves only vertically
import exudyn.curves as curves
mTube = mbs.AddMarker(MarkerRigidCurve(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround)),
                      segments=curves.CurveMatrix([curves.LineSegment([-1,0,0], [1,0,0], normal=[0,0,1])])))
wheel = mbs.CreateRigidBody(inertia=InertiaCylinder(density=1000, length=0.02, outerRadius=0.2, axis=1),
                            referencePosition=[0,0,0.25], gravity=[0,0,-9.81])
mWheel = mbs.AddMarker(MarkerBodyRigid(bodyNumber=wheel))
mbs.AddObject(GenericJoint(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround, localHT=exu.HT(translation=[0,0,0.25]))), mWheel],
                           constrainedAxes=[1,1,0, 1,1,1]))
nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=5, initialCoordinates=[-1, 1, 0, 0, 0]))
mbs.AddObject(ObjectContactCircleCurve(markerNumbers=[mWheel, mTube], nodeNumber=nData, circleRadius=0.2, circleAxis=[0,1,0],
                                       curveRadius=0.02, contactStiffness=1e6, contactDamping=1e3))

mbs.Assemble()
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.numberOfSteps = 1000
mbs.SolveDynamic(simulationSettings)

#at rest on the tube: 0.2 + 0.02 - m*g/k
exu.sys['testResult'] = mbs.GetObjectOutputBody(wheel, exu.OutputVariableType.Position)[2]

exu.Print("example for ObjectContactCircleCurve completed, test result =", exu.sys['testResult'])

