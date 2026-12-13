#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  A carriage sliding through a valley on two flexible rails: each rail is a bar of TET10 elements bent to a
#           circular arc, reduced to an ObjectFFRFreducedOrder by Hurty-Craig-Bampton modes with the two end faces as
#           interfaces, clamped at both ends. The carriage, a rigid body with its heavy load off the middle, runs on the
#           rails with two ObjectJointCurve on MarkerSuperElementCurve markers along the top of the rails, which deform
#           with the modes; the joint on the first rail also locks the pitch of the carriage. Released on one side, the
#           carriage swings through the valley without friction, the rails bend under it, the one under the load more.
#           The SolutionViewer shows the deflection of the rails as contour colors; the console prints the largest
#           deflection of each rail and the energy of the carriage at the start and the end.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-26
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import exudyn.curves as curves
from exudyn.FEM import FEMmodel, ObjectFFRFreducedOrderInterface, HCBstaticModeSelection
from exudyn import cMath
import numpy as np

#the rails: an arc of radius R about the center [0, 0, R] over the angles -arcAngle/2 ... arcAngle/2, rectangular
#section width x height, of a stiff polymer; the distance of the rails along y
(R, arcAngle) = (1.5, 2*np.pi/3)
(width, height) = (0.06, 0.04)
railDistance = 0.5
material = MaterialSolidBasic(density=1200, youngsModulus=1e9, poissonsRatio=0.35)
divisions = [40, 2, 2]
nEigenModes = 12
#the carriage: mass, its center above the rails and off the middle towards rail 0, the start angle on the arc
(carriageMass, centerHeight, eccentricity) = (40., 0.15, 0.12)
startAngle = -0.85*0.5*arcAngle
endTime = 2.5
g = [0, 0, -9.81]

SC = exu.SystemContainer()
mbs = SC.AddSystem()
ground = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 0, -0.05], size=3.6)])

#the mesh of a rail, straight block mapped onto the arc: x the arc length of the mid line, z the radial coordinate
#(positive towards the center), y the width
arcLength = R*arcAngle
topRadius = R - 0.5*height
fem = FEMmodel()
fem.CreateBlockMesh(size=[arcLength, width, height], divisions=divisions, elementType='Tet10', transformation=exu.HT(translation=[0, -0.5*width, -0.5*height]))
ends = [fem.GetNodesInPlane([0, 0, 0], [1, 0, 0]), fem.GetNodesInPlane([arcLength, 0, 0], [1, 0, 0])]
block = fem.nodes['Position'].copy()
angle = -0.5*arcAngle + block[:, 0]/R
r = R - block[:, 2]
fem.nodes['Position'] = np.column_stack([r*np.sin(angle), block[:, 1], R - r*np.cos(angle)])
fem.ComputeMassAndStiffnessMatrices(material)
fem.ComputeHurtyCraigBamptonModes(interfaces=ends, nEigenModes=nEigenModes, useSparseSolver=True,
                                  computationMode=HCBstaticModeSelection.RBE2)

#the top of the rail, the curve of the joints, in the coordinates of the mesh
startTop = [topRadius*cMath.sin(-0.5*arcAngle), 0, R - topRadius*cMath.cos(-0.5*arcAngle)]
topCurve = curves.CurveMatrix([curves.ArcSegment(start=startTop, tangent=[cMath.cos(0.5*arcAngle), 0, -cMath.sin(0.5*arcAngle)],
                                                 normal=[cMath.sin(0.5*arcAngle), 0, cMath.cos(0.5*arcAngle)],
                                                 radius=topRadius, angle=arcAngle)])
topLength = topRadius*arcAngle
samples = fem.CurveSamples(topCurve, [topLength*i/40 for i in range(41)], numberOfNodes=6)

rails = []
for k in range(2):
    y = (k - 0.5)*railDistance
    rail = ObjectFFRFreducedOrderInterface(fem).AddObjectFFRFreducedOrder(mbs, positionRef=[0, y, 0], gravity=g,
                                                                        color=[0.2, 0.5, 0.8, 1.])
    oRail = rail['oFFRFreducedOrder']
    #the frame of the rail is the first end face, fixed to the ground; the second end clamped by a joint
    mbs.AddObject(ObjectJointGeneric(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground, localHT=exu.HT(translation=[0, y, 0]))),
                                                    mbs.AddMarker(MarkerNodeRigid(nodeNumber=rail['nRigidBody']))],
                                     constrainedAxes=[1]*6, visualization=VObjectJointGeneric(show=False)))
    mEnd = mbs.AddMarker(MarkerSuperElementRigid(bodyNumber=oRail, meshNodeNumbers=ends[1],
                                                 weightingFactors=fem.GetNodeWeightsFromSurfaceAreas(ends[1])))
    endPoint = np.mean(fem.GetNodePositionsAsArray()[ends[1]], axis=0) + [0, y, 0]
    mbs.AddObject(ObjectJointGeneric(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground, localHT=exu.HT(translation=list(endPoint)))), mEnd],
                                     constrainedAxes=[1]*6, visualization=VObjectJointGeneric(show=False)))
    rails.append((oRail, mbs.AddMarker(MarkerSuperElementCurve(bodyNumber=oRail, director=[0, 1, 0], **samples))))
    #the supports, drawn
    for x in [startTop[0], -startTop[0]]:
        mbs.CreateGround(graphicsDataList=[graphics.Brick(centerPoint=[1.06*x, y, 0.5*(startTop[2] - 0.05)],
                                                          size=[0.12, 0.12, startTop[2] + 0.05], color=graphics.color.grey)])

#the carriage: its frame at the center of mass, x along the tangent of the rails, z along their normal; the wheels on
#the top of the rails
s0 = topRadius*(startAngle + 0.5*arcAngle)
pointOnTop = np.array([topRadius*cMath.sin(startAngle), 0, R - topRadius*cMath.cos(startAngle)])
A0 = RotationMatrixY(-startAngle) #x along the tangent at the start angle
centerOfMass = pointOnTop + A0 @ np.array([0, -eccentricity, centerHeight])
wheels = [np.array([0, (k - 0.5)*railDistance + eccentricity, -centerHeight]) for k in range(2)]
#the load, a block of 0.2 m at the center of mass, gives the inertia; the platform and the wheels are drawn only
inertia = InertiaCuboid(density=carriageMass/0.2**3, sideLengths=[0.2, 0.2, 0.2])
platformZ = -centerHeight + 0.045
carriage = mbs.CreateRigidBody(inertia=inertia, referencePosition=list(centerOfMass), referenceRotationMatrix=A0, gravity=g,
                               graphicsDataList=[graphics.Brick(size=[0.2, 0.2, 0.2], color=graphics.color.orange),
                                                 graphics.Brick(centerPoint=[0, eccentricity, platformZ],
                                                                size=[0.3, railDistance + 0.1, 0.03], color=graphics.color.darkgrey)]
                                                + [graphics.Cylinder(pAxis=list(w + [-0.12 + 0.24*i, -0.04, 0.025]), vAxis=[0, 0.08, 0],
                                                                     radius=0.025, color=graphics.color.grey, nTiles=16)
                                                   for w in wheels for i in range(2)])
for (k, (oRail, mCurve)) in enumerate(rails):
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=2, initialCoordinates=[-1, s0]))
    mWheel = mbs.AddMarker(MarkerBodyRigid(bodyNumber=carriage, localHT=exu.HT(translation=list(wheels[k]))))
    mbs.AddObject(ObjectJointCurve(markerNumbers=[mWheel, mCurve], nodeNumber=nData,
                                   constrainRotations=[0, 1, 0] if k == 0 else [0, 0, 0], #the pitch: the normal of the curve is the director, along y
                                   visualization=VObjectJointCurve(show=False)))

#the deflection of the rails at the middle, the energy of the carriage
middle = [int(np.argmin(np.linalg.norm(fem.GetNodePositionsAsArray() - [0, 0, height], axis=1)))]
sMiddle = [mbs.AddSensor(SensorSuperElement(bodyNumber=oRail, meshNodeNumber=middle[0], storeInternal=True,
                                            outputVariableType=exu.OutputVariableType.DisplacementLocal)) for (oRail, _) in rails]
def Energy():
    v = mbs.GetObjectOutputBody(carriage, exu.OutputVariableType.Velocity)
    z = mbs.GetObjectOutputBody(carriage, exu.OutputVariableType.Position)[2]
    return 0.5*carriageMass*np.dot(v, v) + carriageMass*9.81*z
mbs.Assemble()
energy0 = Energy()

settings = exu.SimulationSettings()
settings.timeIntegration.endTime = endTime
settings.timeIntegration.numberOfSteps = 2500
settings.timeIntegration.verboseMode = 1
settings.timeIntegration.generalizedAlpha.spectralRadius = 0.8
settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
settings.solution.file.writePeriod = endTime/100
settings.solution.sensors.writePeriod = endTime/500
mbs.SolveDynamic(settings)

for (k, s) in enumerate(sMiddle):
    data = mbs.GetSensorStoredData(s)
    exu.Print('rail %d: the largest deflection at the middle %.1f mm' % (k, -1000*np.min(data[:, 3])))
exu.Print('the energy of the carriage %.3f J at the start, %.3f J at the end' % (energy0, Energy()))

SC.visualizationSettings.contour.outputVariable = exu.OutputVariableType.DisplacementLocal
SC.visualizationSettings.contour.outputVariableComponent = 2
SC.visualizationSettings.nodes.show = False
SC.visualizationSettings.markers.show = False
SC.visualizationSettings.connectors.show = False
SC.visualizationSettings.loads.show = False
SC.visualizationSettings.openGL.light0.shadow = 0.3
SC.visualizationSettings.openGL.multiSampling = 4
mbs.SolutionViewer()
