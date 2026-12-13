#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Flexible sticks falling onto two rods and onto each other: three beams of 3-node ObjectANCFBeam elements,
#           dropped from different heights and at different angles across two fixed rods, with MarkerBeamCurve along
#           each beam and ObjectContactCurveCurve between each beam and each rod and between each two beams, point
#           contacts where they cross, with friction and the impact model of Gonthier et al.; the beams bend under
#           the impacts, bounce, and two of them slip off a rod onto the floor - ObjectContactCurveTriangle, a line
#           contact along each beam - where they lie between the floor and the other rod.
#           Printed: the heights of the middles of the beams at the end and the events of exudyn.diagnostics.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-23
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import exudyn.curves as curves
from exudyn import cMath
import numpy as np

SC = exu.SystemContainer()
mbs = SC.AddSystem()
g = 9.81
radius = 0.02 #of the beams and rods

#the two fixed rods along x, 0.5 apart, at the height 0.3
ground = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 0, 0], size=3)])
mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground))
rods = []
for y in [-0.25, 0.25]:
    start, end = np.array([-1, y, 0.3]), np.array([1, y, 0.3])
    rods.append(mbs.AddMarker(MarkerRigidCurve(markerNumber=mGround, segments=curves.CurveMatrix([curves.LineSegment(start, end, normal=[0, 0, 1])]),
                                               visualization=VMarkerRigidCurve(show=False))))
    mbs.CreateGround(graphicsDataList=[graphics.Cylinder(pAxis=start, vAxis=end - start, radius=radius, color=graphics.color.grey, nTiles=16)] +
                     [graphics.Cylinder(pAxis=[x, y, 0], vAxis=[0, 0, 0.3], radius=0.03, color=graphics.color.steelblue, nTiles=12) for x in [-0.9, 0.9]])

#the beams: length 1, 4 elements with 3 nodes, a soft section of polyamide-like stiffness
L, nElements = 1., 4
section = exu.BeamSection()
section.stiffnessMatrix = np.diag([2e5, 8e4, 8e4, 15, 20, 20]) #EA, GA_y, GA_z, GJ, EI_y, EI_z
section.dampingMatrix = 1e-3*section.stiffnessMatrix
rhoA = 1.5
section.massPerLength = rhoA
section.inertia = rhoA*radius**2/4*np.diag([2, 1, 1])
sectionGeometry = exu.BeamSectionGeometry() #a polygon of 12 points about the axis, for the drawing
circle = exu.Vector2DList()
for phi in np.linspace(0, 2*np.pi, 12, endpoint=False):
    circle.Append([radius*np.cos(phi), radius*np.sin(phi)])
sectionGeometry.polygonalPoints = circle
colors = [graphics.color.red, graphics.color.orange, graphics.color.dodgerblue]
#center, angle about z (pi/2: across the rods), tilt about the local y axis, of each beam
drops = [([0.1, 0, 0.42], 0.5*np.pi, 0.), ([0, 0.05, 0.55], 0.5*np.pi + 0.5, 0.05), ([-0.05, -0.05, 0.7], 0.5*np.pi - 0.4, -0.08)]
beams = []
for (b, (center, angle, tilt)) in enumerate(drops):
    A = RotationMatrixZ(angle) @ RotationMatrixY(tilt)
    nodes = [mbs.AddNode(NodePointSlope23(referenceCoordinates=list(np.array(center) + (L*i/(2*nElements) - 0.5*L)*A[:, 0]) + list(A[:, 1]) + list(A[:, 2])))
             for i in range(2*nElements + 1)]
    elements = [mbs.AddObject(ObjectANCFBeam(nodeNumbers=nodes[2*k:2*k + 3], length=L/nElements, sectionData=section,
                                             visualization=VObjectANCFBeam(sectionGeometry=sectionGeometry, color=colors[b])))
                for k in range(nElements)]
    for element in elements:
        mbs.AddLoad(LoadMassProportional(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=element)), loadVector=[0, 0, -g]))
    beams.append((elements, nodes, mbs.AddMarker(MarkerBeamCurve(bodyNumbers=elements, visualization=VMarkerBeamCurve(show=False)))))

#a contact for each beam with each rod and with each other beam, the closest points started in the middles
law = dict(curveRadius0=radius, curveRadius1=radius, contactStiffness=2e5, contactDamping=20, dynamicFriction=0.3,
           frictionProportionalZone=0.01, restitutionCoefficient=0.6, impactModel=exu.ContactImpactModel.GonthierCarvalhoMartins)
def Contact(m0, m1, s1):
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=7, initialCoordinates=[-1, 0.5*L, -1, s1, 0, 0, 0]))
    return mbs.AddObject(ObjectContactCurveCurve(markerNumbers=[m0, m1], nodeNumber=nData, **law))
contacts = []
for (b, (elements, nodes, mBeam)) in enumerate(beams):
    for mRod in rods:
        contacts.append(Contact(mBeam, mRod, 1.))
    for (elements1, nodes1, mBeam1) in beams[b + 1:]:
        contacts.append(Contact(mBeam, mBeam1, 0.5*L))
#the floor at z = 0, a quad of the ground, for each beam: a line contact along the beam
floor = exu.Vector3DList([[-1.5, -1.5, 0.], [1.5, -1.5, 0.], [1.5, 1.5, 0.], [-1.5, 1.5, 0.]])
for (elements, nodes, mBeam) in beams:
    nSegments = 2*nElements #a segment between two neighbouring nodes of the curve
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=12*nSegments, initialCoordinates=[1]*(12*nSegments)))
    contacts.append(mbs.AddObject(ObjectContactCurveTriangle(markerNumbers=[mBeam, mGround], nodeNumber=nData, curveRadius=radius, trianglePoints=floor,
                                                             contactStiffness=2e5, contactDamping=200, dynamicFriction=0.3,
                                                             frictionProportionalZone=0.01, visualization=VObjectContactCurveTriangle(show=False))))
mbs.Assemble()

tEnd = 3 #the beams lie on the rods and on each other; two of them slip off a rod and lean between the floor and the other rod
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.endTime = tEnd
simulationSettings.timeIntegration.numberOfSteps = int(tEnd/1e-3)
simulationSettings.timeIntegration.generalizedAlpha.spectralRadius = 0.8
simulationSettings.timeIntegration.verboseMode = 1
simulationSettings.timeIntegration.newton.relativeTolerance = 1e-6 #lying contacts keep a round-off residual near 1e-8, which made the steps tiny
simulationSettings.timeIntegration.discontinuous.iterationTolerance = 1e-2
simulationSettings.timeIntegration.discontinuous.useRecommendedStepSize = False #the contacts would reduce the step to the instant of each impact
simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
simulationSettings.solution.file.writePeriod = 0.005

SC.visualizationSettings.openGL.light0.shadow = 0.3
SC.visualizationSettings.openGL.advanced.initialModelRotation = RotationMatrixZ(0.6) @ RotationMatrixX(0.5*np.pi - 0.5)
SC.visualizationSettings.nodes.show = False
SC.visualizationSettings.loads.show = False
SC.visualizationSettings.bodies.beams.axialTiling = 32
SC.visualizationSettings.view0.window.renderWindowSize = [1600, 1000]

exu.diagnostics.Reset()
SC.renderer.Start()
SC.renderer.DoIdleTasks()
mbs.SolveDynamic(simulationSettings)
SC.renderer.Stop()

heights = [mbs.GetNodeOutput(nodes[nElements], exu.OutputVariableType.Position)[2] for (elements, nodes, mBeam) in beams]
exu.Print('the heights of the middles of the beams at the end', heights)
exu.Print('diagnostics:', exu.diagnostics.Summary(asText=True) if exu.diagnostics.HasEvents() else 'no events')
mbs.SolutionViewer()
