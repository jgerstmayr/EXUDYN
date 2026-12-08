#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
# 
# Details:  Mini example for class MarkerSuperElementCurve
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

#a curve along the mesh nodes on an edge of a block of tetrahedra (ObjectSolidFEM)
from exudyn.FEM import FEMmodel
from exudyn.FEM.nonlinear import CreateSolidFEM
fem = FEMmodel()
fem.CreateBlockMesh(size=[2, 0.2, 0.2], divisions=[8, 1, 1], transformation=exu.HT(translation=[0, -0.1, -0.1]))
[body, meshNodes] = CreateSolidFEM(mbs, fem, mbs.AddMaterial(MaterialSolidBasic(density=1000, youngsModulus=1e7, poissonsRatio=0.3)))
positions = fem.GetNodePositionsAsArray()
edge = sorted(fem.GetNodesOnLine([0, -0.1, -0.1], [2, -0.1, -0.1]), key=lambda i: positions[i][0])
mCurve = mbs.AddMarker(MarkerSuperElementCurve(bodyNumber=body, sampleParameters=[positions[i][0] for i in edge],
                                               meshNodeNumbers=edge))

mbs.Assemble()
#the point at s = 1.2: on the edge
curve = mbs.GetMarkerCurveOutput(mCurve, s=1.2)
exu.sys['testResult'] = curve['position'][0][0] #1.2

exu.Print("example for MarkerSuperElementCurve completed, test result =", exu.sys['testResult'])

