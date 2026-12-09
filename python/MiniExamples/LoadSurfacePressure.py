#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
# 
# Details:  Mini example for class LoadSurfacePressure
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

#a cube of tetrahedra on symmetry conditions under a pressure on its top face z = 1: a uniaxial stress -p
from exudyn.FEM import FEMmodel
from exudyn.FEM.nonlinear import CreateSolidFEM
fem = FEMmodel()
fem.CreateBlockMesh(size=[1, 1, 1], divisions=[1, 1, 1])
[body, nodes] = CreateSolidFEM(mbs, fem, mbs.AddMaterial(MaterialSolidBasic(density=1000, youngsModulus=1000, poissonsRatio=0.3)),
                               linearKinematics=True)
top = fem.GetSolidElementFaceNodes(fem.GetSolidElementFaces(fem.GetNodesInPlane([0, 0, 1], [0, 0, 1])))
mTop = mbs.AddMarker(MarkerSuperElementSurface(bodyNumber=body, faces=top))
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

exu.Print("example for LoadSurfacePressure completed, test result =", exu.sys['testResult'])

