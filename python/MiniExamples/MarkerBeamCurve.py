#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
# 
# Details:  Mini example for class MarkerBeamCurve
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

#a curve along 4 cable elements on a straight line of length 2, from x=0 to x=2
nodes = [mbs.AddNode(NodePointSlope1(referenceCoordinates=[0.5*i, 0, 0, 1, 0, 0])) for i in range(5)]
elements = [mbs.AddObject(ObjectANCFCable(nodeNumbers=[nodes[i], nodes[i+1]], physicsLength=0.5, physicsMassPerLength=1,
                                          physicsBendingStiffness=1, physicsAxialStiffness=100)) for i in range(4)]
mCurve = mbs.AddMarker(MarkerBeamCurve(bodyNumbers=elements))

mbs.Assemble()
#the point at s = 1.2 in segment 2
curve = mbs.GetMarkerCurveOutput(mCurve, s=1.2)
exu.sys['testResult'] = curve['position'][0][0] #1.2

exu.Print("example for MarkerBeamCurve completed, test result =", exu.sys['testResult'])

