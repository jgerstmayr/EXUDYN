#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Slit annular plate under a lifting line force, benchmark of Sze, Liu, Lo (2004), Section 3.3: a flat
#           annular plate of ObjectANCFThinPlate elements, created with ShellMesh and a polar surface map (radius
#           along x, angle along y of the mesh), has a radial slit at angle 0; one side of the slit is clamped, the
#           other side carries the line force P in z (ApplyEdgeLoad, consistent line load). The plate bends and
#           twists strongly; geometrically nonlinear static solution with the reduced integration.
#           Reference (Sze et al. 2004, Table 4, 10 x 80 S4R, P = 0.8): W_A = 13.891 at the inner and
#           W_B = 17.528 at the outer radius of the loaded side.
#           As test (testIsActive): 2 x 8 elements; as example: 6 x 30 elements (mesh of Sze et al.) with graphics and the SolutionViewer of the load steps.
#           The result is the sum of the deflections (W_A + W_B)/(outer radius).
#
# Author:   Michael Pieber (Design / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-10-06
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import numpy as np
import exudyn as exu
from exudyn.shells import ShellMesh, AddClampToGround, ApplyEdgeLoad

testIsActive = exu.sys.get('testIsActive', False)   #True when run by the test suite: small model, no graphics

#benchmark parameters (Sze et al. 2004, Section 3.3)
innerRadius = 6.
outerRadius = 10.
thickness = 0.03
youngsModulus = 21e6
density = 1.                            #static problem, the mass is not used
lineForce = 0.8                         #P, force per length along the slit
referenceDeflectionA = 13.891           #W_A at the inner radius (Sze et al. 2004, Table 4)
referenceDeflectionB = 17.528           #W_B at the outer radius

numberOfElementsRadial = 2 if testIsActive else 6
numberOfElementsAzimuthal = 8 if testIsActive else 30


def AnnularMap(x, y):
    """Polar map of the parameter rectangle onto the annulus; accepts exu.symbolic.Real for the slopes.
    @param x: radial parameter in [0, outerRadius - innerRadius]
    @param y: angle in [0, 2 pi]
    @return: [X, Y, Z] on the annulus in the plane z = 0"""
    radius = innerRadius + x
    return [radius * exu.symbolic.cos(y), radius * exu.symbolic.sin(y), 0. * x]


systemContainer = exu.SystemContainer()
mbs = systemContainer.AddSystem()

ringWidth = outerRadius - innerRadius
plateMesh = ShellMesh(vertices=[[0, 0, 0], [ringWidth, 0, 0], [ringWidth, 2 * np.pi, 0], [0, 2 * np.pi, 0]],
                      numberOfElementsX=numberOfElementsRadial, numberOfElementsY=numberOfElementsAzimuthal,
                      youngsModulus=youngsModulus, poissonsRatio=0., density=density, thickness=thickness,
                      surfaceMap=AnnularMap)
plateMesh.CreateANCFThinPlateElements(mbs, useReducedOrderIntegration=1)

#side of the slit at angle 0 clamped (all 9 coordinates), side at angle 2 pi loaded
for nodeNumber in plateMesh.boundaryNodeNumbers['bottom']:
    AddClampToGround(mbs, nodeNumber)
ApplyEdgeLoad(mbs, plateMesh, 'top', loadVector=[0, 0, lineForce * ringWidth], distributed=True)
nodeA = plateMesh.boundaryNodeNumbers['top'][0]     #loaded side at the inner radius
nodeB = plateMesh.boundaryNodeNumbers['top'][-1]    #loaded side at the outer radius
mbs.Assemble()

simulationSettings = exu.SimulationSettings()
simulationSettings.staticSolver.numberOfLoadSteps = 20
simulationSettings.staticSolver.newton.relativeTolerance = 1e-10   #converged to round-off: the result does not depend on the load steps
simulationSettings.staticSolver.newton.absoluteTolerance = 1e-10
simulationSettings.staticSolver.verboseMode = 0 if testIsActive else 1
simulationSettings.solution.file.write = False
simulationSettings.solution.storeInternal = not testIsActive #for the SolutionViewer
simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse

if not testIsActive:
    systemContainer.visualizationSettings.nodes.show = False
    systemContainer.visualizationSettings.loads.show = False
    systemContainer.visualizationSettings.bodies.shells.thicknessFactor = 5     #the plate is very thin
    systemContainer.visualizationSettings.contour.outputVariable = exu.OutputVariableType.StressLocal
    systemContainer.visualizationSettings.contour.outputVariableComponent = -1
    systemContainer.renderer.Start()
    systemContainer.renderer.DoIdleTasks()

mbs.SolveStatic(simulationSettings)

if not testIsActive:
    systemContainer.renderer.DoIdleTasks()
    systemContainer.renderer.Stop()

deflectionA = mbs.GetNodeOutput(nodeA, exu.OutputVariableType.Displacement)[2]
deflectionB = mbs.GetNodeOutput(nodeB, exu.OutputVariableType.Displacement)[2]
exu.Print(f'{numberOfElementsRadial} x {numberOfElementsAzimuthal} elements: W_A = {deflectionA:.4f} '
          f'(Sze et al.: {referenceDeflectionA}), W_B = {deflectionB:.4f} (Sze et al.: {referenceDeflectionB})')

testResult = (deflectionA + deflectionB) / outerRadius
exu.Print('solution of ANCFThinPlateSlitAnnularPlateTest=', testResult)
exu.sys['testResult'] = testResult

if not testIsActive:
    mbs.SolutionViewer()
