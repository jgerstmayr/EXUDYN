#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
# 
# Details:  Mini example for class ObjectContactSphereSurface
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

#a ball dropped onto a square plane patch of the ground, its normal along +z
import exudyn.surfaces as surfaces
patches = surfaces.SurfaceMatrix([surfaces.PlanePatch(corner=[-1,-1,0], edgeU=[2,0,0], edgeV=[0,2,0])])
mPlane = mbs.AddMarker(MarkerRigidSurface(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround)), patches=patches))
ball = mbs.CreateMassPoint(referencePosition=[0.2,0.1,0.3], mass=1, gravity=[0,0,-9.81],
                           graphicsDataList=[graphics.Sphere(radius=0.1, color=graphics.color.red)])
nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=6, initialCoordinates=[-1, 0.5, 0.5, 0, 0, 0]))
mbs.AddObject(ObjectContactSphereSurface(markerNumbers=[mbs.AddMarker(MarkerBodyPosition(bodyNumber=ball)), mPlane],
                                         nodeNumber=nData, sphereRadius=0.1, contactStiffness=1e5, contactDamping=1e3))

mbs.Assemble()
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.numberOfSteps = 1000
mbs.SolveDynamic(simulationSettings)

#at rest on the plane: 0.1 - m*g/k
exu.sys['testResult'] = mbs.GetObjectOutputBody(ball, exu.OutputVariableType.Position)[2] #0.0999019

exu.Print("example for ObjectContactSphereSurface completed, test result =", exu.sys['testResult'])

