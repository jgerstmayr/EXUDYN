#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
# 
# Details:  Mini example for class ObjectSolidFEM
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

#a cube of six TET4 of a soft material, the face z = 0 clamped, under gravity
material = mbs.AddMaterial(MaterialSolidBasic(density=1000, youngsModulus=1e6, poissonsRatio=0.3))
corners = [[i % 2, (i//2) % 2, i//4] for i in range(8)]
nodes = [mbs.AddNode(NodePoint(referenceCoordinates=p)) for p in corners]
elements = [[0,1,3,7], [0,3,2,7], [0,2,6,7], [0,6,4,7], [0,4,5,7], [0,5,1,7]]
oMesh = mbs.AddObject(ObjectSolidFEM(nodeNumbers=nodes, elementNodes=elements, materialNumbers=[material]))
for k in range(4): #the corners at z = 0 on spherical joints
    mNode = mbs.AddMarker(MarkerNodePosition(nodeNumber=nodes[k]))
    mGround = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oGround, localPosition=corners[k]))
    mbs.AddObject(SphericalJoint(markerNumbers=[mGround, mNode]))
mbs.AddLoad(LoadMassProportional(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=oMesh)), loadVector=[0,0,-9.81]))

mbs.Assemble()
settings = exu.SimulationSettings()
settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
mbs.SolveStatic(settings)

#the vertical displacement of the top corner
exu.sys['testResult'] = mbs.GetNodeOutput(nodes[7], exu.OutputVariableType.Displacement)[2]

exu.Print("example for ObjectSolidFEM completed, test result =", exu.sys['testResult'])

