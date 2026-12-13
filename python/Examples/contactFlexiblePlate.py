#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  A soft square plate of 4 x 4 ObjectANCFThinPlate elements, clamped at its edges, with a heavy ball and a
#           rope on it: the ball (ObjectContactSphereSurface) circles in the dent it makes, across the edges of the
#           elements, and a rope, a beam of ObjectBeamGeometricallyExact (MarkerBeamCurve) with its ends held above the
#           plate, lies on it as a line contact (ObjectContactCurveSurface) and bows towards the dent, as it rolls on the
#           sloped plate. Both contacts act on the plate, a two-sided MarkerShellSurface; the contour shows the
#           deflection of the plate.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-02
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
from exudyn.beams import GenerateBeamElementsAlongLine
from exudyn.shells import ShellMesh
from exudyn import cMath
import numpy as np

SC = exu.SystemContainer()
mbs = SC.AddSystem()
g = 9.81

#the plate of side 1 in the plane z = 0, soft as a rubber mat, clamped at all edge nodes
(L, h, E) = (1., 0.02, 1e7)
oGround = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0.5*L, 0.5*L, -0.3], size=2.)])
plate = ShellMesh(vertices=[[0, 0, 0], [L, 0, 0], [L, L, 0], [0, L, 0]], numberOfElementsX=4, numberOfElementsY=4,
                  youngsModulus=E, poissonsRatio=0.3, density=1000, thickness=h, stiffnessProportionalDamping=2e-3)
plate.CreateANCFThinPlateElements(mbs)
for node in plate.boundaryNodeNumbers['all']:
    position = mbs.GetNodeOutput(node, exu.OutputVariableType.Position, exu.ConfigurationType.Reference)
    mbs.AddObject(ObjectJointGeneric(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround, localHT=exu.HT(translation=position))),
                                                    mbs.AddMarker(MarkerNodeRigid(nodeNumber=node))]))
#the surface of the plate, two-sided: both faces, at half the thickness from the midsurface
mPlate = mbs.AddMarker(MarkerShellSurface(bodyNumbers=plate.elementNumbers)) #two-sided, the faces at half the thickness

#a ball of 10 kg on the plate, pushed sideways, so that it circles about the middle of the plate in its dent
(rS, mS) = (0.08, 10.)
ball = mbs.CreateMassPoint(referencePosition=[0.7, 0.5, 0.5*h + rS], initialVelocity=[0, 0.35, 0], mass=mS, gravity=[0, 0, -g],
                           graphicsDataList=[graphics.Sphere(radius=rS, color=graphics.color.red, nTiles=24)])
nDataBall = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=6, initialCoordinates=[-1, 0.5, 0.5, -1e-10, 0, 0])) #patch found at Assemble, in contact
mbs.AddObject(ObjectContactSphereSurface(markerNumbers=[mbs.AddMarker(MarkerBodyPosition(bodyNumber=ball)), mPlate], nodeNumber=nDataBall,
                                         sphereRadius=rS, contactStiffness=1e7, contactDamping=1e4))

#a rope of 0.8 m, a beam of 16 elements, 5 mm above the plate, with friction; its ends held by springs at their places
(rT, rhoA, lengthRope, nElements, EI) = (0.012, 2., 0.8, 16, 0.05)
section = exu.BeamSection()
section.stiffnessMatrix = np.diag([2e4, 8e3, 8e3, EI, EI, EI]) #EA, GA_y, GA_z, GJ, EI_y, EI_z
section.dampingMatrix = 1e-2*section.stiffnessMatrix
section.massPerLength = rhoA
section.inertia = rhoA*rT**2/4*np.diag([2, 1, 1])
sectionGeometry = exu.BeamSectionGeometry() #the circle of the rope for the drawing
sectionGeometry.polygonalPoints = exu.Vector2DList([[rT*cMath.cos(phi), rT*cMath.sin(phi)] for phi in np.linspace(0, 2*np.pi, 12, endpoint=False)])
template = ObjectBeamGeometricallyExact(sectionData=section, visualization=VObjectBeamGeometricallyExact(sectionGeometry=sectionGeometry))
z0 = 0.5*h + rT + 0.005
beam = GenerateBeamElementsAlongLine(mbs, [0.1, 0.14, z0], [0.1 + lengthRope, 0.14, z0], nElements, beamTemplate=template, gravity=[0, 0, -g])
mRope = mbs.AddMarker(MarkerBeamCurve(bodyNumbers=beam['elements']))
mGroundPoint = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oGround))
for node in [beam['nodes'][0], beam['nodes'][-1]]:
    position = mbs.GetNodeOutput(node, exu.OutputVariableType.Position, exu.ConfigurationType.Reference)
    mbs.AddObject(CartesianSpringDamper(markerNumbers=[mGroundPoint, mbs.AddMarker(MarkerNodePosition(nodeNumber=node))], offset=list(position),
                                        stiffness=[1e5]*3, damping=[1e2]*3))
nPoints = 4*nElements #4 Gauss points per segment of the curve, 6 data coordinates each
nDataRope = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=6*nPoints, initialCoordinates=[-1, 0.5, 0.5, 1, 0, 0]*nPoints))
oRope = mbs.AddObject(ObjectContactCurveSurface(markerNumbers=[mRope, mPlate], nodeNumber=nDataRope, curveRadius=rT,
                                                contactStiffness=1e6, contactDamping=1e3, dynamicFriction=0.3, frictionProportionalZone=5e-2))
mbs.Assemble()

tEnd = 2
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.endTime = tEnd
simulationSettings.timeIntegration.numberOfSteps = int(tEnd/2e-3)
simulationSettings.timeIntegration.verboseMode = 1
simulationSettings.timeIntegration.discontinuous.iterationTolerance = 1e-3
simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
simulationSettings.solution.file.writePeriod = 0.01

SC.visualizationSettings.nodes.show = False
SC.visualizationSettings.markers.show = False
SC.visualizationSettings.connectors.show = False #the clamping joints and the springs at the ends of the rope
SC.visualizationSettings.loads.show = False #the gravity of the beam elements
SC.visualizationSettings.openGL.light0.shadow = 0.3
SC.visualizationSettings.contact.show.forces = True
SC.visualizationSettings.contact.forcesFactor = 0.002
SC.visualizationSettings.contour.outputVariable = exu.OutputVariableType.Displacement
SC.visualizationSettings.contour.outputVariableComponent = 2 #the deflection of the plate (and the drop of ball and rope)
SC.visualizationSettings.openGL.advanced.initialModelRotation = (RotationMatrixX(-1.0)@RotationMatrixZ(-0.5)).T.tolist()

SC.renderer.Start()         #the render window shows the simulation while it runs
SC.renderer.DoIdleTasks()   #press SPACE to start
mbs.SolveDynamic(simulationSettings)
SC.renderer.DoIdleTasks()   #press Q to continue to the SolutionViewer
SC.renderer.Stop()

exu.Print('the ball at', mbs.GetObjectOutputBody(ball, exu.OutputVariableType.Position),
          ', the force of the rope', mbs.GetObjectOutput(oRope, exu.OutputVariableType.Force), ', its weight', rhoA*lengthRope*g)
mbs.SolutionViewer()
