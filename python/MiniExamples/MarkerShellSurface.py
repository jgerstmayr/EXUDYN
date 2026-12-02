#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
# 
# Details:  Mini example for class MarkerShellSurface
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

#a square plate of 2x2 elements in the plane z = 0, of thickness 0.02; the surface two-sided, its faces at z = +-0.01
from exudyn.shells import ShellMesh
plate = ShellMesh(vertices=[[0,0,0],[1,0,0],[1,1,0],[0,1,0]], numberOfElementsX=2, numberOfElementsY=2,
                  youngsModulus=2e9, poissonsRatio=0.3, density=1000, thickness=0.02)
plate.CreateANCFThinPlateElements(mbs)
mSurface = mbs.AddMarker(MarkerShellSurface(bodyNumbers=plate.elementNumbers))

mbs.Assemble()
#the middle of the first element on the midsurface, at [0.25, 0.25, 0], its normal along z
surface = mbs.GetMarkerSurfaceOutput(mSurface, patch=0, u=0.5, v=0.5)
exu.sys['testResult'] = surface['position'][0] + surface['position'][2] + surface['normal'][2] #1.25

exu.Print("example for MarkerShellSurface completed, test result =", exu.sys['testResult'])

