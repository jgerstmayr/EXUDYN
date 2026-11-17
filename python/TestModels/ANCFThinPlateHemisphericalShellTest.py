#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Hemispherical shell with an 18 degree hole at the apex under two pairs of opposite radial forces,
#           benchmark of Sze, Liu, Lo (2004), Section 2.2: a quarter of the shell of ObjectANCFThinPlate
#           elements, created with ShellMesh and SurfaceMap.HemisphericalShell, with symmetry conditions on the
#           coordinates of the nodes at the two meridians; at point A (x = R) the force P/2 pulls outwards, at
#           point B (y = R) the force P/2 pushes inwards. Geometrically nonlinear static solution with the
#           reduced integration. Reference (Sze et al. 2004, Table 5, P = 400): V_A = 4.067, -U_B = 8.178.
#           As test (testIsActive): 4 x 4 elements; as example: 20 x 20 elements with graphics.
#           The result is the sum of the radial displacements (V_A - U_B)/R at A and B.
#           A second, linear case of MacNeal and Harder (1985), forces of 2 scaled by 1/100, 12 x 12 elements: the
#           radial displacement 0.094 (converged 0.0924); a failed check adds 1000 to the result.
#
# Author:   Michael Pieber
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

numberOfElements = 4 if testIsActive else 20

#symmetry conditions, coordinates [x, y, z, sx_x, sx_y, sx_z, sy_x, sy_y, sy_z] of the nodes; x of the mesh runs along
#the parallels (azimuth 0 to 90 degrees), y along the meridians (from the hole to the equator)
symmetryXZPlane = [1, 3, 5, 7]          #meridian at azimuth 0 (left edge): y = 0, slope x normal to the plane
symmetryYZPlane = [0, 4, 5, 6]          #meridian at azimuth 90 degrees (right edge): x = 0, slope x normal to the plane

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
simulationSettings.staticSolver.verboseMode = 0 if testIsActive else 1
simulationSettings.solution.file.write = False
simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse

if not testIsActive:
    systemContainer.visualizationSettings.nodes.show = False
    systemContainer.visualizationSettings.loads.defaultSize = 1.5
    systemContainer.visualizationSettings.contour.outputVariable = exu.OutputVariableType.Displacement
    systemContainer.visualizationSettings.contour.outputVariableComponent = -1
    systemContainer.renderer.Start()
    systemContainer.renderer.DoIdleTasks()

mbs.SolveStatic(simulationSettings)

if not testIsActive:
    systemContainer.renderer.DoIdleTasks()
    systemContainer.renderer.Stop()

displacementA = mbs.GetNodeOutput(nodeA, exu.OutputVariableType.Position)[0] - radius     #V_A, outwards
displacementB = radius - mbs.GetNodeOutput(nodeB, exu.OutputVariableType.Position)[1]     #-U_B, inwards
exu.Print(f'{numberOfElements} x {numberOfElements} elements: V_A = {displacementA:.5f} (Sze et al.: {referenceDisplacementA}), '
          f'-U_B = {displacementB:.5f} (Sze et al.: {referenceDisplacementB})')

testResult = (displacementA + displacementB) / radius

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the linear case (#3565), MacNeal and Harder (1985): the same quarter with t = 0.04, two pairs of radial forces of 2,
#scaled by 1/100 for the linear response; the radial displacement under the loads is 0.094 in MacNeal and Harder,
#0.0924 in later converged solutions, 0.0929 with 12 x 12 elements; a failed check adds 1000 to the result
failedChecks = 0
def Check(condition, text):
    global failedChecks
    if not condition:
        failedChecks += 1
        exu.Print('ANCFThinPlateHemisphericalShellTest: FAILED:', text)

linearForce = 2.
linearLoadFactor = 0.01
linearElements = 12
mbsLinear = exu.SystemContainer().AddSystem()
linearMesh = ShellMesh(vertices=[[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0]],
                       numberOfElementsX=linearElements, numberOfElementsY=linearElements,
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
exu.Print(f'linear case, {linearElements} x {linearElements} elements: radial displacement inward {linearA:.6f}, '
          f'outward {linearB:.6f}; MacNeal and Harder 0.094, converged 0.0924')
Check(abs(linearA - linearB) < 5e-4 * linearA, 'linear case: the inward and outward displacements agree')
Check(0.0924 * 0.99 < linearA < 0.094 * 1.01, 'linear case: within 1 percent of the references')
testResult += 1000 * failedChecks

exu.Print('solution of ANCFThinPlateHemisphericalShellTest=', testResult)
exu.sys['testResult'] = testResult
