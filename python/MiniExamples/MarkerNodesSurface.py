#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
# 
# Details:  Mini example for class MarkerNodesSurface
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

#a cube of single tetrahedra under a pressure on its top face z = 1, on symmetry conditions: a uniaxial stress -p
from exudyn.FEM import FEMmodel
fem = FEMmodel()
fem.CreateBlockMesh(size=[1, 1, 1], divisions=[1, 1, 1])
material = mbs.AddMaterial(MaterialSolidBasic(youngsModulus=1000, poissonsRatio=0.3))
nodes = [mbs.AddNode(NodePoint(referenceCoordinates=list(x))) for x in fem.GetNodePositionsAsArray()]
for element in fem.GetSolidElements():
    mbs.AddObject(ObjectSolidTetrahedron(nodeNumbers=[nodes[i] for i in element], materialNumber=material,
                                         linearKinematics=True))
#the lists of the FEMmodel as they are: the nodes in the order of the mesh nodes, the faces as rows of mesh nodes
top = fem.GetSolidElementFaceNodes(fem.GetSolidElementFaces(fem.GetNodesInPlane([0, 0, 1], [0, 0, 1])))
mTop = mbs.AddMarker(MarkerNodesSurface(nodeNumbers=nodes, faces=top))
mbs.AddLoad(LoadSurfacePressure(markerNumber=mTop, pressure=2))
mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0))
for k in range(3): #the planes x = 0, y = 0 and z = 0 fixed in their normal direction
    for i in fem.GetNodesInPlane([0, 0, 0], np.eye(3)[k]):
        mNode = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[i], coordinate=k))
        mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mNode]))

mbs.Assemble()
mbs.SolveStatic()

#the top face moves by -p/E
exu.sys['testResult'] = mbs.GetNodeOutput(nodes[fem.GetNodeAtPoint([1, 1, 1])], exu.OutputVariableType.Displacement)[2] #-0.002

exu.Print("example for MarkerNodesSurface completed, test result =", exu.sys['testResult'])

