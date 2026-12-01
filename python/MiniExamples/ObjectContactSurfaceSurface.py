#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
# 
# Details:  Mini example for class ObjectContactSurfaceSurface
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

#a rigid cube, given by its bottom face, dropped onto a plane patch of the ground
import exudyn.surfaces as surfaces
a, m = 0.2, 2.
cube = mbs.CreateRigidBody(referencePosition=[0,0,0.5*a+0.01], inertia=InertiaCuboid(m/a**3, [a,a,a]), gravity=[0,0,-9.81],
                           graphicsDataList=[graphics.Brick(size=[a,a,a], color=graphics.color.red)])
bottom = surfaces.SurfaceMatrix([surfaces.PlanePatch(corner=[-0.5*a,-0.5*a,-0.5*a], edgeU=[0,a,0], edgeV=[a,0,0])]) #normal -z
mBottom = mbs.AddMarker(MarkerRigidSurface(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=cube)), patches=bottom))
ground = surfaces.SurfaceMatrix([surfaces.PlanePatch(corner=[-1,-1,0], edgeU=[2,0,0], edgeV=[0,2,0])]) #normal +z
mGround = mbs.AddMarker(MarkerRigidSurface(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround)), patches=ground))
nPoints = 3*3 #pointsPerPatch**2 points on the one patch of surface 0
nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=6*nPoints, initialCoordinates=[-1, 0.5, 0.5, 1, 0, 0]*nPoints))
mbs.AddObject(ObjectContactSurfaceSurface(markerNumbers=[mBottom, mGround], nodeNumber=nData, pointsPerPatch=3,
                                          contactStiffness=1e8, contactDamping=4e5))

mbs.Assemble()
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.numberOfSteps = 500
simulationSettings.timeIntegration.endTime = 0.5
mbs.SolveDynamic(simulationSettings)

#at rest: the bottom penetrates by the pressure m*g/a**2 over the stiffness per area
exu.sys['testResult'] = mbs.GetObjectOutputBody(cube, exu.OutputVariableType.Position)[2] #0.1 - m*g/(k*a**2) = 0.0999951

exu.Print("example for ObjectContactSurfaceSurface completed, test result =", exu.sys['testResult'])

