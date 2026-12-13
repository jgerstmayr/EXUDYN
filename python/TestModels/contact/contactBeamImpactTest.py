#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Flexible beams hitting each other and a rigid rod through ObjectContactCurveCurve on MarkerBeamCurve:
#           (a) a free beam of 3-node ObjectANCFBeam elements hits a fixed rod crosswise at its middle, without
#               gravity and damping: after the impact the energy of the beam, kinetic and elastic, is that before it
#               within the error of the time integration, and the beam flies back;
#           (b) two free beams, one of ObjectANCFBeam and one of ObjectBeamGeometricallyExact elements, crossing
#               at 60 degrees, collide: the momentum of the two is kept exactly, the energy within the error of the
#               time integration; the impact is felt along the whole beams, which vibrate after it;
#           (c) the impact of (a) with half the step size: the same rebound within 2 %.
#           The result is the number of passed checks plus the rebound velocity of (a).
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

testIsActive = exu.sys.get('testIsActive', False)

checks = []

def Settings(endTime, steps):
    settings = exu.SimulationSettings()
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.endTime = endTime
    settings.timeIntegration.numberOfSteps = steps
    settings.timeIntegration.generalizedAlpha.spectralRadius = 1. #the trapezoidal rule: no numerical damping
    settings.solution.file.write = False
    settings.solution.storeInternal = not testIsActive #for the SolutionViewer
    settings.solution.file.writePeriod = endTime/200
    settings.solution.sensors.writePeriod = endTime/200
    return settings

rhoA, L, nElements, radius = 2., 1., 4, 0.02
def Section():
    section = exu.BeamSection()
    section.stiffnessMatrix = np.diag([1e6, 4e5, 4e5, 50, 100, 100]) #EA, GA_y, GA_z, GJ, EI_y, EI_z
    section.massPerLength = rhoA
    section.inertia = rhoA*radius**2/4*np.diag([2, 1, 1])
    return section

def Beam(mbs, kind, center, rotation, velocity):
    """a free straight beam of length L along the local x of rotation, about center, moving with velocity; kind 'ANCF'
    (3-node elements) or 'GE' (geometrically exact, EP nodes); returns its elements, nodes and the curve marker"""
    A = np.array(rotation)
    nodesPerElement = 3 if kind == 'ANCF' else 2
    nNodes = nElements*(nodesPerElement - 1) + 1
    sectionGeometry = exu.BeamSectionGeometry()
    sectionGeometry.crossSectionType = exu.CrossSectionType.Circular
    sectionGeometry.crossSectionRadiusY = radius
    sectionGeometry.crossSectionRadiusZ = radius
    nodes = []
    for i in range(nNodes):
        p = np.array(center) + (L*i/(nNodes - 1) - 0.5*L)*A[:, 0]
        if kind == 'ANCF':
            nodes.append(mbs.AddNode(NodePointSlope23(referenceCoordinates=list(p) + list(A[:, 1]) + list(A[:, 2]),
                                                      initialVelocities=list(velocity) + [0]*6)))
        else:
            nodes.append(mbs.AddNode(NodeRigidBodyEP(referenceCoordinates=list(p) + list(RotationMatrix2EulerParameters(A)),
                                                     initialVelocities=list(velocity) + [0]*4)))
    elements = []
    for k in range(nElements):
        nodeNumbers = nodes[k*(nodesPerElement - 1):k*(nodesPerElement - 1) + nodesPerElement]
        if kind == 'ANCF':
            elements.append(mbs.AddObject(ObjectANCFBeam(nodeNumbers=nodeNumbers, length=L/nElements, sectionData=Section(),
                                                         visualization=VObjectANCFBeam(sectionGeometry=sectionGeometry, color=graphics.color.orange))))
        else:
            elements.append(mbs.AddObject(ObjectBeamGeometricallyExact(nodeNumbers=nodeNumbers, length=L/nElements, sectionData=Section(),
                                                                       visualization=VObjectBeamGeometricallyExact(sectionGeometry=sectionGeometry, color=graphics.color.dodgerblue))))
    return elements, nodes, mbs.AddMarker(MarkerBeamCurve(bodyNumbers=elements, visualization=VMarkerBeamCurve(show=False)))

def Contact(mbs, m0, m1, s0, s1, **kwargs):
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=7, initialCoordinates=[-1, s0, -1, s1, 0, 0, 0]))
    return mbs.AddObject(ObjectContactCurveCurve(markerNumbers=[m0, m1], nodeNumber=nData, curveRadius0=radius, curveRadius1=radius,
                                                 contactStiffness=1e6, **kwargs))

def Energy(mbs, elements):
    return sum(mbs.GetObjectOutputBody(e, exu.OutputVariableType.KineticEnergy, localPosition=[0, 0, 0]) +
               mbs.GetObjectOutputBody(e, exu.OutputVariableType.PotentialEnergy, localPosition=[0, 0, 0]) for e in elements)

def Momentum(mbs, nodes, kind):
    """the momentum of a beam: the nodal velocities weighted by the integrals of rho A times the shape functions"""
    if kind == 'ANCF':
        weights = []
        for k in range(nElements):
            for (i, w) in enumerate([1/6, 2/3, 1/6]):
                if k == 0 or i > 0: weights.append(0.)
                weights[k*2 + i] += w*rhoA*L/nElements
    else:
        weights = [0.]*(nElements + 1)
        for k in range(nElements):
            weights[k] += 0.5*rhoA*L/nElements
            weights[k + 1] += 0.5*rhoA*L/nElements
    return sum(w*mbs.GetNodeOutput(n, exu.OutputVariableType.Velocity) for (w, n) in zip(weights, nodes))

#(a), (c) a beam at 0.02 above a fixed rod, both horizontal and crossing at 90 degrees, moving down with v0
v0 = 1.
viewers = []
rebounds = []
for (case, steps) in [('a', 600), ('c', 1200)]: #the rebound converges to first order in the step size: 0.700, 0.692, 0.690 with the steps 1e-4, 5e-5, 2.5e-5
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    ground = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 0, -0.3], size=2),
                                                graphics.Cylinder(pAxis=[0, -0.6, 0], vAxis=[0, 1.2, 0], radius=radius, color=graphics.color.grey, nTiles=16)])
    mRod = mbs.AddMarker(MarkerRigidCurve(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground)),
                                          segments=curves.CurveMatrix([curves.LineSegment([0, -0.6, 0], [0, 0.6, 0], normal=[0, 0, 1])])))
    elements, nodes, mBeam = Beam(mbs, 'ANCF', [0, 0, 2*radius + 0.02], np.eye(3), [0, 0, -v0])
    Contact(mbs, mBeam, mRod, 0.5*L, 0.6)
    mbs.Assemble()
    energy0 = Energy(mbs, elements)
    mbs.SolveDynamic(Settings(0.06, steps))
    energy1 = Energy(mbs, elements)
    vRebound = Momentum(mbs, nodes, 'ANCF')[2]/(rhoA*L)
    rebounds.append(vRebound)
    exu.Print('(' + case + ')', steps, 'steps: energy before', energy0, ', after', energy1, ', mean velocity after', vRebound)
    checks += [abs(energy1/energy0 - 1) < 0.02, vRebound > 0.5*v0]
    if case == 'a':
        vA = vRebound
        viewers.append((SC, mbs))
checks += [abs(rebounds[1]/rebounds[0] - 1) < 0.02]

#(b) two free beams crossing at 60 degrees, 0.02 apart, moving towards each other
SC = exu.SystemContainer()
mbs = SC.AddSystem()
mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 0, -0.5], size=2)])
elements0, nodes0, mBeam0 = Beam(mbs, 'ANCF', [0, 0.1, 0.1], np.eye(3), [0, 0, -0.6])
elements1, nodes1, mBeam1 = Beam(mbs, 'GE', [0.05, 0, 0.1 - 2*radius - 0.02], RotationMatrixZ(np.pi/3), [0, 0, 0.5])
contact = Contact(mbs, mBeam0, mBeam1, 0.5*L, 0.5*L)
mbs.Assemble()
momentum0 = Momentum(mbs, nodes0, 'ANCF') + Momentum(mbs, nodes1, 'GE')
energy0 = Energy(mbs, elements0 + elements1)
sForce = mbs.AddSensor(SensorObject(objectNumber=contact, storeInternal=True, outputVariableType=exu.OutputVariableType.Force))
mbs.Assemble()
mbs.SolveDynamic(Settings(0.06, 600)) #the energy within 0.1 %, the step as in (a)
momentum1 = Momentum(mbs, nodes0, 'ANCF') + Momentum(mbs, nodes1, 'GE')
energy1 = Energy(mbs, elements0 + elements1)
largestForce = np.max(np.linalg.norm(mbs.GetSensorStoredData(sForce)[:, 1:4], axis=1))
exu.Print('(b) two beams: momentum before', momentum0, ', after', momentum1, '; energy before', energy0, ', after', energy1,
          '; largest contact force', largestForce)
checks += [cMath.norm(momentum1 - momentum0) < 1e-8, abs(energy1/energy0 - 1) < 0.02, largestForce > 1.]
viewers.append((SC, mbs))

if not testIsActive:
    for (SCv, mbsv) in viewers:
        SCv.visualizationSettings.openGL.light0.shadow = 0.3
        SCv.visualizationSettings.nodes.show = False
        SCv.visualizationSettings.bodies.beams.axialTiling = 32
        mbsv.SolutionViewer()

exu.Print('checks', checks)
u = float(sum(checks) + round(vA, 6))
exu.Print('solution of contactBeamImpactTest=', u)
exu.sys['testResult'] = u
