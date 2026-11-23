#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
# 
# Details:  Mini example for class ObjectContactSphereCurve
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

#a ball dropped onto a tube along a circular arc in the x-y plane (radius 1, the tube radius 0.05), fixed to the ground
import exudyn.curves as curves
segments = curves.CurveMatrix([curves.ArcSegment(start=[1,0,0], tangent=[0,1,0], normal=[-1,0,0], radius=1, angle=np.pi)])
mTube = mbs.AddMarker(MarkerRigidCurve(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround)), segments=segments))
ball = mbs.CreateMassPoint(referencePosition=[0,1,0.3], mass=1, gravity=[0,0,-9.81],
                           graphicsDataList=[graphics.Sphere(radius=0.1, color=graphics.color.red)])
nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=5, initialCoordinates=[-1, 0.5*np.pi, 0, 0, 0]))
mbs.AddObject(ObjectContactSphereCurve(markerNumbers=[mbs.AddMarker(MarkerBodyPosition(bodyNumber=ball)), mTube],
                                       nodeNumber=nData, sphereRadius=0.1, curveRadius=0.05,
                                       contactStiffness=1e5, contactDamping=1e3))

mbs.Assemble()
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.numberOfSteps = 1000
mbs.SolveDynamic(simulationSettings)

#at rest on top of the tube: 0.05 + 0.1 - m*g/k
exu.sys['testResult'] = mbs.GetObjectOutputBody(ball, exu.OutputVariableType.Position)[2] #0.1499

exu.Print("example for ObjectContactSphereCurve completed, test result =", exu.sys['testResult'])

