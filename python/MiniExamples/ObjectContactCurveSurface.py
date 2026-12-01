#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
# 
# Details:  Mini example for class ObjectContactCurveSurface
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

#a flexible beam of 4 elements dropped onto a plane patch of the ground, its normal along +z
import exudyn.surfaces as surfaces
from exudyn.beams import GenerateBeamElementsAlongLine
rT, rhoA = 0.02, 1.5
section = exu.BeamSection()
section.stiffnessMatrix = np.diag([2e5, 8e4, 8e4, 15, 20, 20]) #EA, GA_y, GA_z, GJ, EI_y, EI_z
section.dampingMatrix = 1e-3*section.stiffnessMatrix
section.massPerLength = rhoA
section.inertia = rhoA*rT**2/4*np.diag([2, 1, 1])
beam = GenerateBeamElementsAlongLine(mbs, [0,0,0.03], [1,0,0.03], 4, gravity=[0,0,-9.81],
                                     beamTemplate=ObjectBeamGeometricallyExact(sectionData=section))
mCurve = mbs.AddMarker(MarkerBeamCurve(bodyNumbers=beam['elements']))
patches = surfaces.SurfaceMatrix([surfaces.PlanePatch(corner=[-1,-1,0], edgeU=[3,0,0], edgeV=[0,2,0])])
mPlane = mbs.AddMarker(MarkerRigidSurface(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround)), patches=patches))
nPoints = 4*4 #4 Gauss points in each of the 4 segments
nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=6*nPoints, initialCoordinates=[-1, 0.5, 0.5, 1, 0, 0]*nPoints))
mbs.AddObject(ObjectContactCurveSurface(markerNumbers=[mCurve, mPlane], nodeNumber=nData, curveRadius=rT,
                                        contactStiffness=1e5, contactDamping=1e3))

mbs.Assemble()
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.numberOfSteps = 500
simulationSettings.timeIntegration.endTime = 0.5
simulationSettings.timeIntegration.newton.relativeTolerance = 1e-6
mbs.SolveDynamic(simulationSettings)

#at rest on the plane: the axis at the radius minus the penetration of the weight per length, rhoA*g/k
exu.sys['testResult'] = mbs.GetNodeOutput(beam['nodes'][2], exu.OutputVariableType.Position)[2] #0.01985

exu.Print("example for ObjectContactCurveSurface completed, test result =", exu.sys['testResult'])

