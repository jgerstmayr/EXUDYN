#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  ObjectANCFBeam with 2 and 3 nodes, its stress-free state from the reference configuration and from
#           reference strains and curvatures:
#           (a) a quarter circle as reference configuration of the nodes: with strainIsRelativeToReference = 1 it
#               stays without loads and without energy, with 0 (the straight beam is stress-free) it has the bending
#               energy EI L kappa^2/2;
#           (b) a straight cantilever with a reference curvature kappa_z, as a bimetal strip heated or a piezo layer:
#               it bends to the circle of radius 1/kappa_z, without energy;
#           (c) a reference axial strain and a reference twist: the tip moves by eps_0 L and turns by kappa_x L.
#           The result is the number of passed checks plus the tip deflection of (b) with 3-node elements.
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
from exudyn import cMath
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

checks = []

def Section():
    section = exu.BeamSection()
    section.stiffnessMatrix = np.diag([1e5, 4e4, 4e4, 50, 100, 100]) #EA, GA_y, GA_z, GJ, EI_y, EI_z
    section.massPerLength = 1.
    section.inertia = np.diag([2, 1, 1])*1e-4
    return section

def Beam(mbs, points, frames, length, nodesPerElement, **kwargs):
    """a chain of ObjectANCFBeam elements through the points with the cross section frames [x, y, z], clamped at the
    first node; kwargs are passed to the elements"""
    nodes = [mbs.AddNode(NodePointSlope23(referenceCoordinates=list(p) + list(np.array(A)[:, 1]) + list(np.array(A)[:, 2])))
             for (p, A) in zip(points, frames)]
    sectionGeometry = exu.BeamSectionGeometry()
    square = exu.Vector2DList()
    for p in [[-0.02, -0.02], [0.02, -0.02], [0.02, 0.02], [-0.02, 0.02]]:
        square.Append(p)
    sectionGeometry.polygonalPoints = square
    elements = [mbs.AddObject(ObjectANCFBeam(nodeNumbers=nodes[k*(nodesPerElement - 1):k*(nodesPerElement - 1) + nodesPerElement],
                                             length=length, sectionData=Section(), **kwargs,
                                             visualization=VObjectANCFBeam(sectionGeometry=sectionGeometry)))
                for k in range((len(nodes) - 1)//(nodesPerElement - 1))]
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for i in range(9):
        mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[0], coordinate=i))]))
    return nodes, elements

def SolveStatic(mbs, loadSteps=1):
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.staticSolver.verboseMode = 0
    settings.staticSolver.newton.relativeTolerance = 1e-10
    settings.staticSolver.numberOfLoadSteps = loadSteps
    settings.solution.file.write = False
    settings.solution.storeInternal = not testIsActive #for the SolutionViewer
    mbs.SolveStatic(settings)

def Straight(nodesPerElement, nElements, L=1.):
    nNodes = nElements*(nodesPerElement - 1) + 1
    return [[L*i/(nNodes - 1), 0, 0] for i in range(nNodes)], [np.eye(3)]*nNodes, L/nElements

#(a) a quarter circle of radius R as reference configuration
R = 0.8
for nodesPerElement in [2, 3]:
    nElements = 8//(nodesPerElement - 1)
    nNodes = 9
    phis = np.linspace(0, 0.5*np.pi, nNodes)
    points = [[R*cMath.sin(phi), R*(1 - cMath.cos(phi)), 0] for phi in phis]
    frames = [RotationMatrixZ(phi) for phi in phis]
    results = []
    for f in [1., 0.]:
        SC = exu.SystemContainer()
        mbs = SC.AddSystem()
        nodes, elements = Beam(mbs, points, frames, 0.5*np.pi*R/nElements, nodesPerElement, strainIsRelativeToReference=f)
        mbs.Assemble()
        energy = sum(mbs.GetObjectOutputBody(e, exu.OutputVariableType.PotentialEnergy, localPosition=[0, 0, 0]) for e in elements)
        if f == 1.: SolveStatic(mbs)
        tip = mbs.GetNodeOutput(nodes[-1], exu.OutputVariableType.Displacement)
        results.append((cMath.norm(tip), energy))
    energyBending = 0.5*100*(0.5*np.pi*R)/R**2 #EI L kappa^2/2
    exu.Print('(a)', nodesPerElement, 'nodes: stress-free arc, tip displacement', results[0][0], ', energy', results[0][1],
              '; the straight beam stress-free: energy of the arc', results[1][1], ', EI L kappa^2/2 =', energyBending)
    checks += [results[0][0] < 1e-12, abs(results[0][1]) < 1e-12, abs(results[1][1]/energyBending - 1) < 0.02]

#(b) a straight cantilever with the reference curvature kappa_z: the circle of radius 1/kappa_z in the x-y plane
kappa = 1.2
L = 1.
for nodesPerElement in [2, 3]:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    points, frames, h = Straight(nodesPerElement, 16//(nodesPerElement - 1), L)
    nodes, elements = Beam(mbs, points, frames, h, nodesPerElement, referenceTwistCurvature=[0, 0, kappa])
    SolveStatic(mbs, loadSteps=10)
    tip = mbs.GetNodeOutput(nodes[-1], exu.OutputVariableType.Position)
    exact = np.array([cMath.sin(kappa*L)/kappa, (1 - cMath.cos(kappa*L))/kappa, 0])
    radiusError = max(abs(cMath.norm(mbs.GetNodeOutput(n, exu.OutputVariableType.Position) - np.array([0, 1/kappa, 0])) - 1/kappa) for n in nodes)
    energy = sum(mbs.GetObjectOutputBody(e, exu.OutputVariableType.PotentialEnergy, localPosition=[0, 0, 0]) for e in elements)
    exu.Print('(b)', nodesPerElement, 'nodes: tip', tip, ', the circle', exact, ', nodes off the circle', radiusError, ', energy', energy)
    checks += [cMath.norm(tip - exact) < (2e-3 if nodesPerElement == 2 else 1e-5), radiusError < 1e-3, abs(energy) < 1e-10]
    if nodesPerElement == 3: tipB, SCb, mbsB = tip[1], SC, mbs

#(c) a reference axial strain and a reference twist
eps0, kappaX = 0.002, 0.3
for nodesPerElement in [2, 3]:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    points, frames, h = Straight(nodesPerElement, 4//(nodesPerElement - 1), L)
    nodes, elements = Beam(mbs, points, frames, h, nodesPerElement, referenceAxialShearStrain=[eps0, 0, 0], referenceTwistCurvature=[kappaX, 0, 0])
    SolveStatic(mbs, loadSteps=5)
    elongation = mbs.GetNodeOutput(nodes[-1], exu.OutputVariableType.Displacement)[0]
    twist = mbs.GetObjectOutputBody(elements[-1], exu.OutputVariableType.Rotation, localPosition=[0.5*h, 0, 0])[0]
    exu.Print('(c)', nodesPerElement, 'nodes: elongation', elongation, ', exact', eps0*L, '; twist', twist, ', exact', kappaX*L)
    checks += [abs(elongation/(eps0*L) - 1) < 1e-3, abs(twist/(kappaX*L) - 1) < 1e-3]

if not testIsActive: #the bimetal strip of (b), bent without loads
    SCb.visualizationSettings.nodes.show = False
    mbsB.SolutionViewer()

exu.Print('checks', checks)
u = float(sum(checks) + round(tipB, 6))
exu.Print('solution of ANCFBeamReferenceStrainsTest=', u)
exu.sys['testResult'] = u
