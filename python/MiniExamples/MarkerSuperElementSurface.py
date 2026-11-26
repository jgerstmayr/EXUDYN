#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
# 
# Details:  Mini example for class MarkerSuperElementSurface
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

#the surface of a cube of tetrahedra (ObjectSolidFEM), its triangles outward
from exudyn.FEM import FEMinterface
from exudyn.FEM.nonlinear import CreateSolidFEM
fem = FEMinterface()
fem.CreateTetrahedralBlockMesh(size=[1, 1, 1], divisions=[2, 2, 2])
fem.VolumeToSurfaceElements()
[body, meshNodes] = CreateSolidFEM(mbs, fem, mbs.AddMaterial(MaterialSolidBasic(density=1000, youngsModulus=1e7, poissonsRatio=0.3)))
mSurface = mbs.AddMarker(MarkerSuperElementSurface(bodyNumber=body, faces=fem.GetSurfaceTriangles()))

mbs.Assemble()
#the point of the surface closest to [0.3, 0.4, 2], on the top face z = 1, its normal along +z
patch = [i for i in range(len(fem.GetSurfaceTriangles())) if mbs.GetMarkerSurfaceOutput(mSurface, patch=i, u=0.5, v=0.5)['normal'][2] > 0.99][0]
surface = mbs.GetMarkerSurfaceOutput(mSurface, patch=patch, u=0.5, v=0.5)
exu.sys['testResult'] = surface['position'][2] + surface['normal'][2] #2

exu.Print("example for MarkerSuperElementSurface completed, test result =", exu.sys['testResult'])

