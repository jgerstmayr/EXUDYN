#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
# 
# Details:  Mini example for class MarkerSuperElementInterface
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

from exudyn.FEM import FEMinterface, ObjectFFRFreducedOrderInterface, HCBstaticModeSelection
#a block of tetrahedra reduced with a flexible interface element at each end
fem = FEMinterface()
fem.CreateTetrahedralBlockMesh(size=[1, 0.2, 0.2], divisions=[4, 1, 1])
fem.ComputeMassAndStiffnessMatrices(MaterialSolidBasic(density=1000, youngsModulus=1e6, poissonsRatio=0.3))
ends = [fem.GetNodesInPlane([0, 0, 0], [1, 0, 0]), fem.GetNodesInPlane([1, 0, 0], [1, 0, 0])]
fem.ComputeHurtyCraigBamptonModes(ends, 2, computationMode=HCBstaticModeSelection.FlexibleIE,
                                  interfaceFields=['stretch'])
body = ObjectFFRFreducedOrderInterface(fem).AddObjectFFRFreducedOrder(mbs)
tip = fem.interfaces[1]
mTip = mbs.AddMarker(MarkerSuperElementInterface(bodyNumber=body['oFFRFreducedOrder'], meshNodeNumbers=tip['nodes'],
                                                 weightingFactors=tip['weights'], interfaceFields=tip['fields']))
mbs.Assemble()
#the tip face is in its reference configuration: no stretch
exu.sys['testResult'] = sum(abs(mbs.GetMarkerOutput(mTip, exu.OutputVariableType.Coordinates))) #0

exu.Print("example for MarkerSuperElementInterface completed, test result =", exu.sys['testResult'])

