#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
# 
# Details:  Mini example for class MarkerRigidCurve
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

#a circle of radius 0.5 in the frame of a rigid body, which is turned by 90 degrees about z
import exudyn.curves as curves
body = mbs.CreateRigidBody(inertia=InertiaSphere(mass=1, radius=0.1), referencePosition=[1, 0, 0],
                           referenceRotationMatrix=RotationMatrixZ(np.pi/2), gravity=[0, 0, 0])
mBody = mbs.AddMarker(MarkerBodyRigid(bodyNumber=body))
segments = curves.CurveMatrix([curves.ArcSegment([0.5, 0, 0], [0, 1, 0], [-1, 0, 0], 0.5, 2*np.pi)])
mCurve = mbs.AddMarker(MarkerRigidCurve(markerNumber=mBody, segments=segments))

mbs.Assemble()
#the point at a quarter of the circle: local [0, 0.5, 0], global [1, 0, 0] + RotationMatrixZ(pi/2) @ [0, 0.5, 0]
curve = mbs.GetMarkerCurveOutput(mCurve, s=0.25*np.pi)
exu.sys['testResult'] = curve['position'][0][0] #0.5

exu.Print("example for MarkerRigidCurve completed, test result =", exu.sys['testResult'])

