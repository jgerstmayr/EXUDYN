#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
# 
# Details:  Mini example for class ObjectJointCurve2D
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

#a mass point driven by a tangential force along a quarter circle of 2D geometrically exact beams, clamped at both ends
nodes = [mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[np.cos(phi), np.sin(phi), phi + 0.5*np.pi]))
         for phi in np.linspace(0, 0.5*np.pi, 9)]
elements = [mbs.AddObject(ObjectBeamGeometricallyExact2D(nodeNumbers=[nodes[i], nodes[i+1]], length=np.pi/16,
            massPerLength=1, crossSectionInertia=1e-3, bendingStiffness=1e3,
            axialStiffness=1e5, shearStiffness=1e5)) for i in range(8)]
mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
for node in [nodes[0], nodes[-1]]:
    for k in range(3):
        mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=node, coordinate=k))]))
mCurve = mbs.AddMarker(MarkerBeamCurve(bodyNumbers=elements))

mass = mbs.CreateMassPoint(referencePosition=[1, 0, 0], mass=0.1, create2D=True,
                           graphicsDataList=[graphics.Sphere(radius=0.03, color=graphics.color.red)])
nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=2, initialCoordinates=[0, 0])) #segment 0, s = 0
joint = mbs.AddObject(ObjectJointCurve2D(markerNumbers=[mbs.AddMarker(MarkerBodyPosition(bodyNumber=mass)), mCurve],
                                         nodeNumber=nData, axialForce=0.1))

mbs.Assemble()
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.endTime = 0.5
mbs.SolveDynamic(simulationSettings)
#the mass moves along the stiff arc nearly as along a line: s = F/(2 m) t^2 = 0.125; the arc yields a little
exu.sys['testResult'] = mbs.GetObjectOutput(joint, exu.OutputVariableType.SlidingCoordinate)

exu.Print("example for ObjectJointCurve2D completed, test result =", exu.sys['testResult'])

