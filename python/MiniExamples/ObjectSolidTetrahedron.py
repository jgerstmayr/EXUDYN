#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
# 
# Details:  Mini example for class ObjectSolidTetrahedron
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

#one TET4 of steel, the face z = 0 clamped, pulled at its top corner
steel = mbs.AddMaterial(MaterialSolidBasic(density=7850, youngsModulus=2.1e11, poissonsRatio=0.3))
corners = [[0,0,0], [1,0,0], [0,1,0], [0,0,1]]
nodes = [mbs.AddNode(NodePoint(referenceCoordinates=p)) for p in corners]
oTet = mbs.AddObject(ObjectSolidTetrahedron(nodeNumbers=nodes, materialNumber=steel))
for node in nodes[:3]:
    mbs.AddObject(ObjectConnectorCartesianSpringDamper(markerNumbers=[mbs.AddMarker(MarkerNodePosition(nodeNumber=node)),
                  mbs.AddMarker(MarkerBodyPosition(bodyNumber=oGround, localPosition=corners[nodes.index(node)]))],
                  stiffness=[1e12]*3))
mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=nodes[3])), loadVector=[0,0,1e8]))

mbs.Assemble()
mbs.SolveStatic()

#the vertical displacement of the loaded corner
exu.sys['testResult'] = mbs.GetNodeOutput(nodes[3], exu.OutputVariableType.Displacement)[2]

exu.Print("example for ObjectSolidTetrahedron completed, test result =", exu.sys['testResult'])

