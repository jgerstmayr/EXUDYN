#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The ODE2 Jacobian of ObjectANCFBeam against a numerical Jacobian: one element with 2 and with 3
#           nodes in a bent, twisted and stretched configuration, with and without damping, with reference
#           strains and curvatures and with the stress-free reference of the nodes; the derivatives by the
#           coordinates and by the velocities. Then a cantilever of 3-node elements under a large tip force,
#           solved statically with this Jacobian. The result is the tip position plus the number of Jacobian
#           comparisons that pass.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-25
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
from exudyn.systemUtilities import NumericalJacobian
import numpy as np
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform

testIsActive = exu.sys.get('testIsActive', False)

def Section(damping):
    section = exu.BeamSection()
    section.stiffnessMatrix = np.diag([2e3, 8e2, 9e2, 3., 5., 7.])
    section.dampingMatrix = damping*np.diag([20., 5., 6., 0.3, 0.4, 0.5])
    section.massPerLength = 1.
    section.inertia = np.diag([2, 1, 1])*1e-4
    return section

#one element, its coordinates and velocities perturbed by fixed values
passed = 0
for numberOfNodes in [2, 3]:
    for (damping, strainIsRelativeToReference) in [(0, 0), (1, 0), (1, 1), (0, 0.5)]:
        SC = exu.SystemContainer()
        mbs = SC.AddSystem()
        L = 1.2
        nodes = []
        for i in range(numberOfNodes):
            x = L*i/(numberOfNodes - 1)
            nodes.append(mbs.AddNode(NodePointSlope23(referenceCoordinates=[x, 0.05*x**2, 0.02*x, 0, 1, 0.1*x, 0, -0.05*x, 1])))
        oBeam = mbs.AddObject(ObjectANCFBeam(nodeNumbers=nodes, length=L, sectionData=Section(damping), crossSectionDamping=[0.01*damping]*3,
                                             referenceAxialShearStrain=[0.01, 0.002, -0.003], referenceTwistCurvature=[0.1, -0.2, 0.3],
                                             strainIsRelativeToReference=strainIsRelativeToReference, crossSectionPenaltyFactor=[1, 1.2, 0.8]))
        mbs.Assemble()
        n = len(mbs.systemData.GetODE2Coordinates())
        mbs.systemData.SetODE2Coordinates([0.05*cMath.sin(i + 1.) for i in range(n)])
        mbs.systemData.SetODE2Coordinates_t([cMath.cos(2.*i) for i in range(n)])
        ltg = mbs.systemData.GetObjectLTGODE2(oBeam)
        for velocity in [False, True]:
            jacobian = mbs.ComputeItem(oBeam, exu.ComputeItemType.JacobianODE2_t if velocity else exu.ComputeItemType.JacobianODE2)
            numerical = NumericalJacobian(mbs, lambda: mbs.ComputeItem(oBeam, exu.ComputeItemType.ODE2LHS), ltg,
                                          velocityLevel=velocity, epsilon=1e-6)
            difference = np.max(abs(jacobian - numerical))/max(1., np.max(abs(numerical)))
            exu.Print(numberOfNodes, 'nodes, damping', damping, ', strainIsRelativeToReference', strainIsRelativeToReference,
                      'velocities' if velocity else 'coordinates', ': relative difference analytic - numerical Jacobian', difference)
            passed += difference < 1e-7

#a cantilever of 3-node elements, a large tip force, static
SC = exu.SystemContainer()
mbs = SC.AddSystem()
L = 1; nElements = 4; lElement = L/nElements
nodes = [mbs.AddNode(NodePointSlope23(referenceCoordinates=[i*lElement/2, 0, 0, 0, 1, 0, 0, 0, 1])) for i in range(2*nElements + 1)]
for i in range(nElements):
    mbs.AddObject(ObjectANCFBeam(nodeNumbers=nodes[2*i:2*i + 3], length=lElement, sectionData=Section(0),
                                 visualization=VObjectANCFBeam(sectionGeometry=exu.BeamSectionGeometry())))
mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
for i in range(9):
    mbs.AddObject(ObjectConnectorCoordinate(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[0], coordinate=i))]))
mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=nodes[-1])), loadVector=[0, -10., 3.]))
mbs.Assemble()
s = exu.SimulationSettings()
s.solution.file.write = False
s.solution.storeInternal = not testIsActive #for the SolutionViewer
s.linearSolver.solverType = exu.LinearSolverType.EigenSparse
s.staticSolver.numberOfLoadSteps = 5
s.staticSolver.newton.relativeTolerance = 1e-10
solver = exu.MainSolverStatic()
solver.SolveSystem(mbs, s)
pTip = mbs.GetNodeOutput(nodes[-1], exu.OutputVariableType.Position)
exu.Print('cantilever: tip', pTip.round(8), ', Newton steps', solver.it.newtonStepsCount)

if not testIsActive:
    SC.renderer.Start()
    mbs.SolutionViewer()
    SC.renderer.Stop()

testResult = passed + sum(pTip)
exu.Print('solution of ANCFBeamJacobianTest=', testResult)
exu.sys['testResult'] = testResult
