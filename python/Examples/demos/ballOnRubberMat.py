#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  A steel ball rolls across a soft rubber mat and presses a moving dent into it; the damping of the rubber
#           slows it down (rolling resistance). The mat is a geometrically nonlinear solid of Tet10 elements
#           (FEMmodel.CreateBlockMesh, exudyn.FEM.nonlinear.CreateSolidFEM, an ObjectSolidFEM) of a
#           Neo-Hooke material with Rayleigh damping (MaterialSolidNeoHooke, LawDampingRayleigh), its bottom fixed. The
#           contact is distributed over the contact area: ObjectContactSurfaceSurface with the Gauss points of the top
#           faces of the mat (MarkerSuperElementSurface) against the ball, a sphere patch of exudyn.surfaces on
#           MarkerRigidSurface, with friction. The mat dents under the ball more sharply than the ball is curved, which
#           a single closest point (ObjectContactSphereSurface) cannot follow on so soft a surface. The contour shows
#           the normal stress sigma_zz in the mat.
#           Printed after the run: the velocity of the ball and its circumferential velocity omega r at the end, equal
#           when it rolls without slip, and the dent under the ball against the Hertz estimate of an elastic half space.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-03
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import exudyn.surfaces as surfaces
from exudyn.FEM import FEMmodel
from exudyn.FEM.nonlinear import CreateSolidFEM
from exudyn import cMath
import numpy as np

SC = exu.SystemContainer()
mbs = SC.AddSystem()
g = 9.81

#the mat: 0.8 x 0.3 x 0.05 m of soft rubber, its bottom fixed
size = [0.8, 0.3, 0.05]
divisions = [16, 4, 2]
E, nu, rho = 1e6, 0.45, 1100
fem = FEMmodel()
fem.CreateBlockMesh(size=size, divisions=divisions, elementType='Tet10')
material = mbs.AddMaterial(MaterialSolidNeoHooke(density=rho, youngsModulus=E, poissonsRatio=nu, damping=LawDampingRayleigh(beta=2e-3)))
[oMat, matNodes] = CreateSolidFEM(mbs, fem, material, color=(0.25, 0.25, 0.3, 1.0))
mGroundCoordinate = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
for i in fem.GetNodesInPlane([0, 0, 0], [0, 0, 1]):
    for k in range(3):
        mbs.AddObject(CoordinateConstraint(markerNumbers=[mGroundCoordinate, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=matNodes[i], coordinate=k))],
                                           visualization=VCoordinateConstraint(show=False)))
mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0.5*size[0], 0.5*size[1], -0.001], size=1.6, nTiles=8)])

#the ball: steel, radius 5 cm, rolling from the left end of the mat; the poles of its sphere patch on the axis of rolling
rS, v0 = 0.05, 0.5
inertia = InertiaSphere(mass=7850*4/3*np.pi*rS**3, radius=rS)
p0 = [0.1, 0.5*size[1], size[2] + rS]
oBall = mbs.CreateRigidBody(inertia=inertia, referencePosition=p0, initialVelocity=[v0, 0, 0], initialAngularVelocity=[0, v0/rS, 0],
                            gravity=[0, 0, -g], graphicsDataList=[graphics.Sphere(radius=rS, color=[0.75, 0.75, 0.8, 1], nTiles=24),
                                                                  graphics.Sphere(point=[0, 0, 0.8*rS], radius=0.3*rS, color=graphics.color.red, nTiles=8)])
mBallSurface = mbs.AddMarker(MarkerRigidSurface(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=oBall)),
                                                patches=surfaces.SurfaceMatrix([surfaces.SpherePatch([0, 0, 0], rS, rotationMatrix=RotationMatrixX(0.5*np.pi))]),
                                                visualization=VMarkerRigidSurface(show=False)))

#the contact: nP x nP Gauss points on each top face of the mat against the ball; the friction proportional to the slip
#up to 0.2 m/s, as the stick of the many points with a narrower zone reduces the steps and takes three times as long
faces = fem.GetSurfaceTriangles6()
points = fem.GetNodePositionsAsArray()
top = [i for i, face in enumerate(faces) if all(abs(points[face[k]][2] - size[2]) < 1e-8 for k in range(3))]
mMat = mbs.AddMarker(MarkerSuperElementSurface(bodyNumber=oMat, faces=faces, visualization=VMarkerSuperElementSurface(show=False)))
nP = 3
nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=6*nP**2*len(top), initialCoordinates=[-1, 0.5, 0.5, 1, 0, 0]*(nP**2*len(top))))
oContact = mbs.AddObject(ObjectContactSurfaceSurface(markerNumbers=[mMat, mBallSurface], nodeNumber=nData, patches0=top, pointsPerPatch=nP,
                                                     contactStiffness=2e9, contactDamping=5e5, dynamicFriction=0.6, frictionProportionalZone=0.2))

sBall = mbs.AddSensor(SensorBody(bodyNumber=oBall, outputVariableType=exu.OutputVariableType.Position, storeInternal=True))
sBallVelocity = mbs.AddSensor(SensorBody(bodyNumber=oBall, outputVariableType=exu.OutputVariableType.Velocity, storeInternal=True))
sBallOmega = mbs.AddSensor(SensorBody(bodyNumber=oBall, outputVariableType=exu.OutputVariableType.AngularVelocity, storeInternal=True))
mbs.Assemble()

tEnd, h = 1.2, 2e-3
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.endTime = tEnd
simulationSettings.timeIntegration.numberOfSteps = int(tEnd/h)
simulationSettings.timeIntegration.verboseMode = 1
simulationSettings.timeIntegration.newton.useModifiedNewton = True
simulationSettings.timeIntegration.generalizedAlpha.spectralRadius = 0.7
simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
simulationSettings.solution.file.write = False
simulationSettings.solution.storeInternal = True #for the SolutionViewer
simulationSettings.solution.file.writePeriod = 0.01
simulationSettings.solution.sensors.writePeriod = 0.01

v = SC.visualizationSettings
v.nodes.show = False
v.markers.show = False
v.loads.show = False
v.connectors.show = False
v.contour.outputVariable = exu.OutputVariableType.StressLocal
v.contour.outputVariableComponent = 2 #the normal stress sigma_zz
v.contour.automaticRange = False
v.contour.minValue = -2e4
v.contour.maxValue = 1e3
v.openGL.light0.position = [1, -2, 4, 0]
v.openGL.light0.shadow = 0.3
v.openGL.light0.lightRadius = 0.05
v.openGL.lightModelAmbient = [0.5, 0.5, 0.5, 1]
v.openGL.advanced.initialModelRotation = RotationMatrixZ(-0.35) @ RotationMatrixX(0.5*np.pi - 0.5)

SC.renderer.Start()         #the render window shows the simulation while it runs
SC.renderer.DoIdleTasks()   #press SPACE to start
mbs.SolveDynamic(simulationSettings)
SC.renderer.DoIdleTasks()   #press Q to continue to the SolutionViewer
SC.renderer.Stop()

#the rolling at the end, and the dent under the ball in the last 20 % of the run against the Hertz estimate
position = mbs.GetSensorStoredData(sBall)
velocity = mbs.GetSensorStoredData(sBallVelocity)
omega = mbs.GetSensorStoredData(sBallOmega)
dent = size[2] + rS - position[int(0.8*len(position)):, 3]
Estar = E/(1 - nu**2)
hertz = (9*(inertia.Mass()*g)**2/(16*rS*Estar**2))**(1/3)
exu.Print('the ball at the end: x = %.3f m, v_x = %.3f m/s, omega_y r = %.3f m/s' % (position[-1, 1], velocity[-1, 1], omega[-1, 2]*rS))
exu.Print('the dent while rolling: %.2f mm, the Hertz estimate of an elastic half space %.2f mm' % (1000*np.mean(dent), 1000*hertz))

mbs.SolutionViewer()
