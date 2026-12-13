#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  An elasto-plastic cantilever hit by a ball: an aluminium bar of TET10 elements (ObjectSolidFEM with
#           LawPlasticityJ2), clamped at x = 0, carries at its free end a steel sphere, attached to the end face by
#           MarkerSuperElementRigid (the RBE3 average of the face nodes) and a rigid ObjectJointGeneric. A second
#           steel ball flies sideways against that sphere (ObjectContactSphereSphere); the bar yields near the
#           clamping and stays bent after the ball has bounced off. The SolutionViewer shows the equivalent plastic
#           strain as contour colors (StrainPlasticLocal); the console prints the bending of the tip at its largest
#           and at the end, and the velocity of the ball after the impact.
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
from exudyn.FEM import FEMmodel
from exudyn.FEM.nonlinear import CreateSolidFEM
import numpy as np

#the bar: length along x, square cross section; the tip sphere, the ball and its speed along y
(length, side) = (0.4, 0.02)
divisions = [20, 2, 2]
(tipRadius, ballRadius) = (0.025, 0.03)
ballSpeed = 10.
steel = 7850.
endTime = 0.15

SC = exu.SystemContainer()
mbs = SC.AddSystem()
ground = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0.3, 0.1, -0.06], size=0.8),
                                            graphics.Brick(centerPoint=[-0.02, 0, -0.02], size=[0.04, 0.06, 0.08],
                                                           color=graphics.color.grey)]) #the clamping

#the bar of aluminium, plastic beyond 100 MPa with linear hardening; CreateSolidFEM adds a data node per element for
#the plastic history
aluminium = mbs.AddMaterial(MaterialSolidBasic(density=2700, youngsModulus=7e10, poissonsRatio=0.33,
                                               plasticity=LawPlasticityJ2(yieldStress=1e8, hardeningModulus=5e8)))
fem = FEMmodel()
fem.CreateBlockMesh(size=[length, side, side], divisions=divisions, elementType='Tet10', transformation=exu.HT(translation=[0, -0.5*side, -0.5*side]))
[oBar, meshNodes] = CreateSolidFEM(mbs, fem, aluminium, color=[0.7, 0.7, 0.75, 1.])
mbs.AddLoad(LoadMassProportional(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=oBar)), loadVector=[0, 0, -9.81]))
mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
for k in fem.GetNodesInPlane([0, 0, 0], [1, 0, 0]):
    for c in range(3):
        mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=meshNodes[k], coordinate=c))],
                                           visualization=VCoordinateConstraint(show=False)))

#the tip sphere on the end face: RBE3 marker of the face nodes, joined rigidly to the sphere
endFace = fem.GetNodesInPlane([length, 0, 0], [1, 0, 0])
mEnd = mbs.AddMarker(MarkerSuperElementRigid(bodyNumber=oBar, meshNodeNumbers=endFace,
                                             weightingFactors=fem.GetNodeWeightsFromSurfaceAreas(endFace)))
tipPosition = [length + tipRadius, 0, 0]
tipSphere = mbs.CreateRigidBody(inertia=InertiaSphere(steel*4/3*np.pi*tipRadius**3, tipRadius), referencePosition=tipPosition,
                                gravity=[0, 0, -9.81],
                                graphicsDataList=[graphics.Sphere(radius=tipRadius, color=graphics.color.steelblue, nTiles=24)])
mbs.AddObject(ObjectJointGeneric(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=tipSphere, localHT=exu.HT(translation=[-tipRadius, 0, 0]))), mEnd],
                                 constrainedAxes=[1]*6, visualization=VObjectJointGeneric(show=False)))

#the ball, flying along -y against the tip sphere, slightly before it touches
ballStart = [length + tipRadius, tipRadius + ballRadius + 0.02, 0]
ball = mbs.CreateRigidBody(inertia=InertiaSphere(steel*4/3*np.pi*ballRadius**3, ballRadius), referencePosition=ballStart,
                           initialVelocity=[0, -ballSpeed, 0],
                           graphicsDataList=[graphics.Sphere(radius=ballRadius, color=graphics.color.red, nTiles=24)])
nContact = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=4, initialCoordinates=[0]*4))
mbs.AddObject(ObjectContactSphereSphere(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=tipSphere)),
                                                       mbs.AddMarker(MarkerBodyRigid(bodyNumber=ball))],
                                        nodeNumber=nContact, spheresRadii=[tipRadius, ballRadius],
                                        contactStiffness=2e7, contactDamping=2e3))

sTip = mbs.AddSensor(SensorBody(bodyNumber=tipSphere, outputVariableType=exu.OutputVariableType.Position, storeInternal=True))
sBall = mbs.AddSensor(SensorBody(bodyNumber=ball, outputVariableType=exu.OutputVariableType.Velocity, storeInternal=True))
mbs.Assemble()

settings = exu.SimulationSettings()
settings.timeIntegration.endTime = endTime
settings.timeIntegration.numberOfSteps = 1500
settings.timeIntegration.verboseMode = 1
settings.timeIntegration.generalizedAlpha.spectralRadius = 0.7 #damps the high frequencies of the mesh after the impact
settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
settings.parallel.numberOfThreads = 4
settings.solution.file.writePeriod = endTime/100
settings.solution.sensors.writePeriod = endTime/500
mbs.SolveDynamic(settings)

tip = mbs.GetSensorStoredData(sTip)
ballVelocity = mbs.GetSensorStoredData(sBall)
exu.Print('the tip moved sideways by at most %.1f mm, %.1f mm at the end; the ball leaves with %.2f m/s along y'
          % (-1000*np.min(tip[:, 2]), -1000*tip[-1, 2], ballVelocity[-1, 2]))

SC.visualizationSettings.contour.outputVariable = exu.OutputVariableType.StrainPlasticLocal
SC.visualizationSettings.contour.outputVariableComponent = -1 #the equivalent plastic strain
SC.visualizationSettings.contour.automaticRange = False
SC.visualizationSettings.contour.minValue = 0
SC.visualizationSettings.contour.maxValue = 0.02
SC.visualizationSettings.nodes.show = False
SC.visualizationSettings.connectors.show = False
SC.visualizationSettings.markers.show = False
SC.visualizationSettings.loads.show = False
SC.visualizationSettings.openGL.light0.shadow = 0.3
SC.visualizationSettings.openGL.multiSampling = 4
mbs.SolutionViewer()
