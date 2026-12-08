#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
# 
# Details:  Mini example for class ObjectSolidElement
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

#one HEX8 of steel, the cube [0,1]^3, the face z = 0 held, pulled at its top face by 1e8 N
steel = mbs.AddMaterial(MaterialSolidBasic(density=7850, youngsModulus=2.1e11, poissonsRatio=0.3))
corners = [[0,0,0], [1,0,0], [1,1,0], [0,1,0], [0,0,1], [1,0,1], [1,1,1], [0,1,1]]
nodes = [mbs.AddNode(NodePoint(referenceCoordinates=p)) for p in corners]
oHex = mbs.AddObject(ObjectSolidElement(nodeNumbers=nodes, materialNumber=steel))
mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
for (node, p) in zip(nodes[:4], corners[:4]): #z = 0 held, the x and y of the corner at the origin
    for c in [2] + ([0, 1] if p == [0,0,0] else ([1] if p[1] == 0 else ([0] if p[0] == 0 else []))):
        mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=node, coordinate=c))]))
for node in nodes[4:]:
    mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=node)), loadVector=[0,0,0.25e8]))

mbs.Assemble()
mbs.SolveStatic()

#the vertical displacement of the top face, near sigma/E = 1e8/2.1e11 = 4.76e-4 (geometrically nonlinear)
exu.sys['testResult'] = mbs.GetObjectOutputBody(oHex, exu.OutputVariableType.Displacement, localPosition=[1,1,1])[2]

exu.Print("example for ObjectSolidElement completed, test result =", exu.sys['testResult'])

