#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
# 
# Details:  Mini example for class LoadDistributed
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

#a mass point held by a spring in the centrifugal field of a rotation about the z axis
node = mbs.AddNode(NodePoint(referenceCoordinates=[1,0,0]))
mbs.AddObject(MassPoint(nodeNumber=node, mass=2))
mNode = mbs.AddMarker(MarkerNodePosition(nodeNumber=node))
mGround = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oGround, localPosition=[1,0,0]))
mbs.AddObject(CartesianSpringDamper(markerNumbers=[mGround, mNode], stiffness=[100,100,100]))
#the field at the node, with the weight 2 of the point: the parameters are the point on the axis and omega
mbs.AddLoad(LoadDistributed(markerNumber=mNode, distributedLoadType=exu.DistributedLoadType.Centrifugal,
                            parameters=[0,0,0, 0,0,3], pointWeight=2))

mbs.Assemble()
mbs.SolveStatic()

#k u = m omega^2 (1 + u): u = 18/82
exu.sys['testResult'] = mbs.GetNodeOutput(node, exu.OutputVariableType.Displacement)[0] #0.21951219512195122

exu.Print("example for LoadDistributed completed, test result =", exu.sys['testResult'])

