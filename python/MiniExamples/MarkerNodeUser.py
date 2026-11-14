#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
# 
# Details:  Mini example for class MarkerNodeUser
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

#two mass points on x, coupled by a constraint on the sum of their coordinates
nA = mbs.AddNode(NodePoint(referenceCoordinates=[0,0,0], initialVelocities=[0.5,0,0]))
nB = mbs.AddNode(NodePoint(referenceCoordinates=[1,0,0], initialVelocities=[-0.5,0,0]))
mbs.AddObject(MassPoint(nodeNumber=nA, mass=1))
mbs.AddObject(MassPoint(nodeNumber=nB, mass=1))
def UFsum(mbs, t, itemNumber, qRef, qTotal, q_t, parameters):
    return (qTotal[0]-qRef[0]) + (qTotal[3]-qRef[3]) #the sum of the x-displacements
def UFsumJacobian(mbs, t, itemNumber, qRef, qTotal, q_t, parameters):
    return [1,0,0, 1,0,0]
mSum = mbs.AddMarker(MarkerNodeUser(nodeNumbers=[nA, nB], coordinateUserFunction=UFsum,
                                    coordinateJacobianUserFunction=UFsumJacobian))
mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mSum]))

mbs.Assemble()
mbs.SolveDynamic()

#the constraint keeps the sum zero: the nodes keep their opposite velocities, B is at -0.5 at t=1
exu.sys['testResult'] = mbs.GetNodeOutput(nB, exu.OutputVariableType.Displacement)[0]

exu.Print("example for MarkerNodeUser completed, test result =", exu.sys['testResult'])

