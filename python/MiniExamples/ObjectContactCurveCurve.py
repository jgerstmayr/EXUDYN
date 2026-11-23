#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
# 
# Details:  Mini example for class ObjectContactCurveCurve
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

#a rod of 1 kg, a rigid tube along x, dropped crosswise onto a fixed tube along y
import exudyn.curves as curves
mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround))
mFixed = mbs.AddMarker(MarkerRigidCurve(markerNumber=mGround,
                       segments=curves.CurveMatrix([curves.LineSegment([0,-1,0], [0,1,0], normal=[0,0,1])])))
rod = mbs.CreateRigidBody(inertia=InertiaCylinder(density=1000, length=1, outerRadius=0.02, axis=0),
                          referencePosition=[0,0,0.05], gravity=[0,0,-9.81])
mRod = mbs.AddMarker(MarkerRigidCurve(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=rod)),
                     segments=curves.CurveMatrix([curves.LineSegment([-0.5,0,0], [0.5,0,0], normal=[0,0,1])])))
nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=7, initialCoordinates=[-1, 0.5, -1, 1, 0, 0, 0]))
mbs.AddObject(ObjectContactCurveCurve(markerNumbers=[mRod, mFixed], nodeNumber=nData, curveRadius0=0.02, curveRadius1=0.02,
                                      contactStiffness=1e5, contactDamping=1e3))
#the rod held upright and not turning
mbs.AddObject(GenericJoint(markerNumbers=[mGround, mbs.AddMarker(MarkerBodyRigid(bodyNumber=rod))],
                           constrainedAxes=[1,1,0, 1,1,1]))

mbs.Assemble()
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.numberOfSteps = 1000
mbs.SolveDynamic(simulationSettings)

#at rest on the fixed tube: 0.04 - m*g/k, m the mass of the rod
exu.sys['testResult'] = mbs.GetObjectOutputBody(rod, exu.OutputVariableType.Position)[2]

exu.Print("example for ObjectContactCurveCurve completed, test result =", exu.sys['testResult'])

