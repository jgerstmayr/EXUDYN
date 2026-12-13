#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Hemispherical shell with an 18 degree hole at the apex under two pairs of opposite radial forces,
#           benchmark of Sze, Liu, Lo (2004), Section 2.2: a quarter of the shell of ObjectANCFThinPlate
#           elements, created with ShellMesh and SurfaceMap.HemisphericalShell, with symmetry conditions on the
#           coordinates of the nodes at the two meridians; at point A (x = R) the force P/2 pulls outwards, at
#           point B (y = R) the force P/2 pushes inwards. Geometrically nonlinear static solution with the
#           reduced integration. Reference (Sze et al. 2004, Table 5, P = 400): V_A = 4.067, -U_B = 8.178.
#           A second, linear case of MacNeal and Harder (1985), forces of 2 scaled by 1/100: the radial
#           displacement 0.094 (converged 0.0924).
#           As test (testIsActive): the nonlinear case on 4 x 4 elements, the result is the sum of the radial
#           displacements (V_A - U_B)/R at A and B; the error of 3 x 3 elements must be larger (2 x 2 elements do
#           not reach the load), and the linear case on 12 x 12 elements within 1 percent of the references; a
#           failed check adds 1000 to the result.
#           As example: a convergence study of both cases on 4 x 4 to 20 x 20 elements, a table and a plot of
#           the relative errors over the number of elements, and the nonlinear solution on 20 x 20 elements with
#           graphics and the SolutionViewer. The linear case converges to 0.0935, 1 percent above 0.0924.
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
from exudyn.utilities import MarkerNodePosition, LoadForceVector
from exudyn.shells import ShellMesh, SurfaceMap, AddNodeConstraints

testIsActive = exu.sys.get('testIsActive', False)   #True when run by the test suite: small model, no graphics

#benchmark parameters (Sze et al. 2004, Section 2.2)
radius = 10.
thickness = 0.04
holeAngle = np.pi / 10.                 #18 degrees, polar angle of the hole at the apex
youngsModulus = 6.825e7
poissonRatio = 0.3
density = 1.                            #static problem, the mass is not used
forcePair = 400.                        #P; the quarter model carries P/2 at A and at B
referenceDisplacementA = 4.067          #V_A, outwards at A (Sze et al. 2004, Table 5)
referenceDisplacementB = 8.178          #-U_B, inwards at B

#the linear case (#3565), MacNeal and Harder (1985): the same quarter with t = 0.04, two pairs of radial forces of 2,
#scaled by 1/100 for the linear response; the radial displacement under the loads is 0.094 in MacNeal and Harder,
#0.0924 in later converged solutions
linearForce = 2.
linearLoadFactor = 0.01
linearReference = 0.0924

#symmetry conditions, coordinates [x, y, z, sx_x, sx_y, sx_z, sy_x, sy_y, sy_z] of the nodes; x of the mesh runs along
#the parallels (azimuth 0 to 90 degrees), y along the meridians (from the hole to the equator)
symmetryXZPlane = [1, 3, 5, 7]          #meridian at azimuth 0 (left edge): y = 0, slope x normal to the plane
symmetryYZPlane = [0, 4, 5, 6]          #meridian at azimuth 90 degrees (right edge): x = 0, slope x normal to the plane


def RunModel(numberOfElements, showGraphics=False):
    """Nonlinear case: the quarter of the shell under P/2 at A and B.
    @param numberOfElements: number of elements along each side of the quarter
    @param showGraphics: True: renderer during the solution, and the solution in memory for the SolutionViewer
    @return: (V_A, -U_B, mbs), the radial displacements at A (outwards) and B (inwards) and the solved system"""
    systemContainer = exu.SystemContainer()
    mbs = systemContainer.AddSystem()

    #parameter rectangle: x = azimuth in [0, pi/2], y in [0, 1] from the hole to the equator
    quarterMap = SurfaceMap.HemisphericalShell(Lx=np.pi / 2, Ly=1., R=radius, alpha=holeAngle, thetaRange=np.pi / 2)
    plateMesh = ShellMesh(vertices=[[0, 0, 0], [np.pi / 2, 0, 0], [np.pi / 2, 1., 0], [0, 1., 0]],
                          numberOfElementsX=numberOfElements, numberOfElementsY=numberOfElements,
                          youngsModulus=youngsModulus, poissonsRatio=poissonRatio, density=density, thickness=thickness,
                          surfaceMap=quarterMap)
    plateMesh.CreateANCFThinPlateElements(mbs, useReducedOrderIntegration=1)

    for nodeNumber in plateMesh.boundaryNodeNumbers['left']:
        AddNodeConstraints(mbs, nodeNumber, dofs=symmetryXZPlane)
    for nodeNumber in plateMesh.boundaryNodeNumbers['right']:
        AddNodeConstraints(mbs, nodeNumber, dofs=symmetryYZPlane)

    nodeA = plateMesh.boundaryNodeNumbers['top'][0]     #equator at azimuth 0: (R, 0, 0)
    nodeB = plateMesh.boundaryNodeNumbers['top'][-1]    #equator at azimuth 90 degrees: (0, R, 0)
    AddNodeConstraints(mbs, nodeA, dofs=[2])            #suppresses the rigid translation in z
    mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=nodeA)),
                                loadVector=[0.5 * forcePair, 0, 0]))
    mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=nodeB)),
                                loadVector=[0, -0.5 * forcePair, 0]))
    mbs.Assemble()

    simulationSettings = exu.SimulationSettings()
    simulationSettings.staticSolver.numberOfLoadSteps = 10
    simulationSettings.staticSolver.loadStepGeometric = True        #small first steps for the strongly nonlinear start
    simulationSettings.staticSolver.loadStepGeometricRange = 100
    simulationSettings.staticSolver.adaptiveStep = False
    simulationSettings.staticSolver.newton.maxIterations = 80
    simulationSettings.staticSolver.newton.relativeTolerance = 1e-9    #converged (Newton stagnates near 2e-10 on this curved mesh)
    simulationSettings.staticSolver.newton.absoluteTolerance = 1e-10
    simulationSettings.staticSolver.verboseMode = 1 if showGraphics else 0
    simulationSettings.solution.file.write = False
    simulationSettings.solution.storeInternal = showGraphics #for the SolutionViewer
    simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse

    if showGraphics:
        systemContainer.visualizationSettings.nodes.show = False
        systemContainer.visualizationSettings.loads.defaultSize = 1.5
        systemContainer.visualizationSettings.contour.outputVariable = exu.OutputVariableType.Displacement
        systemContainer.visualizationSettings.contour.outputVariableComponent = -1
        systemContainer.renderer.Start()
        systemContainer.renderer.DoIdleTasks()

    mbs.SolveStatic(simulationSettings)

    if showGraphics:
        systemContainer.renderer.DoIdleTasks()
        systemContainer.renderer.Stop()

    displacementA = mbs.GetNodeOutput(nodeA, exu.OutputVariableType.Position)[0] - radius     #V_A, outwards
    displacementB = radius - mbs.GetNodeOutput(nodeB, exu.OutputVariableType.Position)[1]     #-U_B, inwards
    return displacementA, displacementB, mbs


def RunLinearCase(numberOfElements):
    """Linear case of MacNeal and Harder: the quarter of the shell under the scaled radial forces.
    @param numberOfElements: number of elements along each side of the quarter
    @return: (inward, outward), the radial displacements under the loads divided by the load factor"""
    mbsLinear = exu.SystemContainer().AddSystem()
    linearMesh = ShellMesh(vertices=[[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0]],
                           numberOfElementsX=numberOfElements, numberOfElementsY=numberOfElements,
                           youngsModulus=youngsModulus, poissonsRatio=poissonRatio, density=1000, thickness=thickness,
                           surfaceMap=SurfaceMap.HemisphericalShell(1., 1., radius, holeAngle, thetaRange=np.pi / 2))
    linearMesh.CreateANCFThinPlateElements(mbsLinear)
    for nodeNumber in linearMesh.boundaryNodeNumbers['left']:
        AddNodeConstraints(mbsLinear, nodeNumber, symmetryXZPlane)
    for nodeNumber in linearMesh.boundaryNodeNumbers['right']:
        AddNodeConstraints(mbsLinear, nodeNumber, symmetryYZPlane)
    (linearNodeA, linearNodeB) = (linearMesh.boundaryNodeNumbers['top'][0], linearMesh.boundaryNodeNumbers['top'][-1])
    AddNodeConstraints(mbsLinear, linearNodeA, [2])
    radialA = np.array(mbsLinear.GetNodeParameter(linearNodeA, 'referenceCoordinates')[0:3]) / radius
    radialB = np.array(mbsLinear.GetNodeParameter(linearNodeB, 'referenceCoordinates')[0:3]) / radius
    #half of each force acts on the quarter, inward at A and outward at B
    mbsLinear.AddLoad(LoadForceVector(markerNumber=mbsLinear.AddMarker(MarkerNodePosition(nodeNumber=linearNodeA)),
                                      loadVector=list(-0.5 * linearForce * linearLoadFactor * radialA)))
    mbsLinear.AddLoad(LoadForceVector(markerNumber=mbsLinear.AddMarker(MarkerNodePosition(nodeNumber=linearNodeB)),
                                      loadVector=list(0.5 * linearForce * linearLoadFactor * radialB)))
    mbsLinear.Assemble()
    linearSettings = exu.SimulationSettings()
    linearSettings.staticSolver.verboseMode = 0
    linearSettings.staticSolver.newton.relativeTolerance = 1e-6 #the residual of the small load reaches the rounding of the stiffness
    linearSettings.solution.file.write = False
    linearSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    mbsLinear.SolveStatic(linearSettings)
    linearA = -np.array(mbsLinear.GetNodeOutput(linearNodeA, exu.OutputVariableType.Displacement)) @ radialA / linearLoadFactor
    linearB = np.array(mbsLinear.GetNodeOutput(linearNodeB, exu.OutputVariableType.Displacement)) @ radialB / linearLoadFactor
    return linearA, linearB


def RelativeError(displacementA, displacementB):
    """Error of the nonlinear case against Sze et al.: the larger relative error of V_A and -U_B."""
    return max(abs(displacementA / referenceDisplacementA - 1), abs(displacementB / referenceDisplacementB - 1))


failedChecks = 0
def Check(condition, text):
    global failedChecks
    if not condition:
        failedChecks += 1
        exu.Print('ANCFThinPlateHemisphericalShellTest: FAILED:', text)


if testIsActive:
    numberOfElements = 4
    displacementA, displacementB, mbs = RunModel(numberOfElements)
    exu.Print(f'{numberOfElements} x {numberOfElements} elements: V_A = {displacementA:.5f} (Sze et al.: {referenceDisplacementA}), '
              f'-U_B = {displacementB:.5f} (Sze et al.: {referenceDisplacementB})')
    testResult = (displacementA + displacementB) / radius

    #the coarser mesh is farther from the reference
    coarseA, coarseB, unusedMbs = RunModel(3)   #2 x 2 elements do not reach the load
    exu.Print(f'3 x 3 elements: V_A = {coarseA:.5f}, -U_B = {coarseB:.5f}; relative error {RelativeError(coarseA, coarseB):.4f}, '
              f'{numberOfElements} x {numberOfElements}: {RelativeError(displacementA, displacementB):.4f}')
    Check(RelativeError(coarseA, coarseB) > RelativeError(displacementA, displacementB),
          'nonlinear case: the error of 3 x 3 elements is larger than that of 4 x 4 elements')

    linearElements = 12             #0.0929 with 12 x 12 elements
    linearA, linearB = RunLinearCase(linearElements)
    exu.Print(f'linear case, {linearElements} x {linearElements} elements: radial displacement inward {linearA:.6f}, '
              f'outward {linearB:.6f}; MacNeal and Harder 0.094, converged 0.0924')
    Check(abs(linearA - linearB) < 5e-4 * linearA, 'linear case: the inward and outward displacements agree')
    Check(0.0924 * 0.99 < linearA < 0.094 * 1.01, 'linear case: within 1 percent of the references')
    testResult += 1000 * failedChecks

else:
    #convergence study; the finest mesh with graphics
    meshes = [4, 8, 12, 16, 20]
    table = []                      #rows: number of elements, V_A, -U_B, error, linear inward, error linear
    for numberOfElements in meshes:
        displacementA, displacementB, mbs = RunModel(numberOfElements, showGraphics=(numberOfElements == meshes[-1]))
        linearA, linearB = RunLinearCase(numberOfElements)
        table += [[numberOfElements**2, displacementA, displacementB, RelativeError(displacementA, displacementB),
                   linearA, abs(linearA / linearReference - 1)]]

    exu.Print(f'\nconvergence; nonlinear: Sze et al. V_A = {referenceDisplacementA}, -U_B = {referenceDisplacementB}; '
              f'linear: {linearReference}')
    exu.Print('  mesh     V_A     -U_B   rel. error  |  linear   rel. error')
    for numberOfElements, row in zip(meshes, table):
        exu.Print(f'{numberOfElements:2d} x {numberOfElements:<2d} {row[1]:7.4f}  {row[2]:7.4f}  {row[3]:9.2e}   |  '
                  f'{row[4]:.5f}  {row[5]:9.2e}')
    testResult = (displacementA + displacementB) / radius

    errors = np.array(table)[:, [0, 3, 5]]  #number of elements, error nonlinear, error linear
    mbs.PlotSensor(sensorNumbers=[errors] * 2, components=[0, 1], componentsX=[-1, -1],
                   labels=['nonlinear, Sze et al. 2004', 'linear, MacNeal and Harder 1985'],
                   xLabel='number of elements of the quarter', yLabel='relative error',
                   markerStyles=['o', 's'], logScaleX=True, logScaleY=True, closeAll=True)
    mbs.SolutionViewer()

exu.Print('solution of ANCFThinPlateHemisphericalShellTest=', testResult)
exu.sys['testResult'] = testResult
