#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
# 
# Details:  Mini example for class ObjectReducedSolidForces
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

#one TET4 of steel, its corner 3 moving along z on the single modal coordinate of a NodeGenericODE2
steel = mbs.AddMaterial(MaterialSolidBasic(density=7850, youngsModulus=2.1e11, poissonsRatio=0.3))
corners = [[0,0,0], [1,0,0], [0,1,0], [0,0,1]]
Psi = np.zeros((12, 1))
Psi[11, 0] = 1 #the z-displacement of corner 3
nModal = mbs.AddNode(NodeGenericODE2(numberOfODE2Coordinates=1, referenceCoordinates=[0], initialCoordinates=[0], initialCoordinates_t=[0]))
mbs.AddObject(ObjectGenericODE2(nodeNumbers=[nModal], massMatrix=[[1000]])) #the mass of the reduced body
oForces = mbs.AddObject(ObjectReducedSolidForces(nodeNumber=nModal, referencePositions=corners, modeBasis=Psi,
                                                 elementNodes=[[0,1,2,3]], elementWeights=[1], materialNumbers=[steel]))
mbs.AddLoad(LoadCoordinate(markerNumber=mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nModal, coordinate=0)), load=1e10))

mbs.Assemble()
mbs.SolveStatic()

#the stretch of corner 3: 0.1677, stiffer than the linear 1e10/(E/6 (1-nu)/((1+nu)(1-2 nu))) = 0.2122
exu.sys['testResult'] = mbs.GetNodeOutput(nModal, exu.OutputVariableType.Coordinates)

exu.Print("example for ObjectReducedSolidForces completed, test result =", exu.sys['testResult'])

