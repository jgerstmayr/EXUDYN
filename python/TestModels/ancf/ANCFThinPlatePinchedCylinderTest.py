#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Pinched cylinder with rigid diaphragms at both ends under two opposite radial forces P, benchmark of
#           Sze, Liu, Lo (2004), Section 2.5: one eighth of the cylinder of ObjectANCFThinPlate elements, created with
#           ShellMesh and SurfaceMap.ConeFrustum (equal radii), with the diaphragm and symmetry conditions on the
#           coordinates of the nodes. The load point A (mid-span, top) is moved radially inwards (displacement
#           control, as the response softens strongly); P = 4 x the reaction at A. Geometrically nonlinear static
#           solution with the reduced integration, one Newton solve per displacement increment from the previous one.
#           Reference (Sze et al. 2004, Table 7, P = Pmax = 12000): -W_A = 83.102, U_B = 34.272.
#           As test (testIsActive): 4 x 4 elements up to -W_A = 20; as example: 16 x 16 elements up to
#           -W_A = 83.102 with graphics. The result is P/Pmax + U_B/R at the last increment.
#
# Author:   Michael Pieber (Design / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-16
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import numpy as np
import exudyn as exu
from exudyn.utilities import NodePointGround, MarkerNodeCoordinate, CoordinateConstraint
from exudyn.shells import ShellMesh, SurfaceMap, AddNodeConstraints

testIsActive = exu.sys.get('testIsActive', False)   #True when run by the test suite: small model, no graphics

#benchmark parameters (Sze et al. 2004, Section 2.5)
youngsModulus = 3.0e4
poissonRatio = 0.3
radius = 100.
length = 200.
thickness = 1.
density = 1.                            #static problem, the mass is not used
maximumForce = 12000.                   #Pmax of the normalization P/Pmax
referenceDisplacementA = 83.102         #-W_A, inwards at A, at P = Pmax (Sze et al. 2004, Table 7)
referenceDisplacementB = 34.272         #U_B, outwards at B, at P = Pmax

numberOfElements = 4 if testIsActive else 16
finalDisplacementA = 20. if testIsActive else referenceDisplacementA   #-W_A of the last increment
numberOfIncrements = 10 if testIsActive else 100

#conditions on the coordinates [x, y, z, sx_x, sx_y, sx_z, sy_x, sy_y, sy_z] of the nodes; x of the mesh runs along the
#axis (from the diaphragm to mid-span), y along the circumference (from the side point B to the top point A)
diaphragm = [1, 2]                      #x = 0: rigid diaphragm, u_y = u_z = 0, u_x free
symmetryMidSpan = [0, 4, 5, 6]          #x = L/2: symmetry plane normal to the axis
symmetryXYPlane = [2, 5, 6, 7]          #circumference at B (z = 0)
symmetryXZPlane = [1, 4, 6, 8]          #circumference at A (y = 0)

systemContainer = exu.SystemContainer()
mbs = systemContainer.AddSystem()

#parameter rectangle: x along the axis in [0, L/2], y = arc length in [0, pi R/2] of a quarter circumference
halfLength, quarterArc = 0.5 * length, 0.5 * np.pi * radius
cylinderMap = SurfaceMap.ConeFrustum(Lx=halfLength, Ly=quarterArc, r0=radius, r1=radius, phiDeg=90., thetaCenterDeg=0.,
                                     centered=False, yMode='arclength')
plateMesh = ShellMesh(vertices=[[0, 0, 0], [halfLength, 0, 0], [halfLength, quarterArc, 0], [0, quarterArc, 0]],
                      numberOfElementsX=numberOfElements, numberOfElementsY=numberOfElements,
                      youngsModulus=youngsModulus, poissonsRatio=poissonRatio, density=density, thickness=thickness,
                      surfaceMap=cylinderMap)
plateMesh.CreateANCFThinPlateElements(mbs, useReducedOrderIntegration=1)

#each coordinate once, also at the corners where two edges meet
constrainedCoordinates = {}
for edge, dofs in [('left', diaphragm), ('right', symmetryMidSpan), ('bottom', symmetryXYPlane), ('top', symmetryXZPlane)]:
    for nodeNumber in plateMesh.boundaryNodeNumbers[edge]:
        constrainedCoordinates.setdefault(nodeNumber, set()).update(dofs)
for nodeNumber, dofs in constrainedCoordinates.items():
    AddNodeConstraints(mbs, nodeNumber, dofs=sorted(dofs))

nodeA = plateMesh.boundaryNodeNumbers['right'][-1]   #mid-span, top: (L/2, 0, R)
nodeB = plateMesh.boundaryNodeNumbers['right'][0]    #mid-span, side: (L/2, R, 0)

#displacement control: the z coordinate (displacement) of A is prescribed by the offset of a coordinate constraint
groundMarker = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
loadConstraint = mbs.AddObject(CoordinateConstraint(markerNumbers=[groundMarker,
                                                                   mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodeA, coordinate=2))]))
mbs.Assemble()

simulationSettings = exu.SimulationSettings()
simulationSettings.staticSolver.numberOfLoadSteps = 1    #one Newton solve per displacement increment
simulationSettings.staticSolver.adaptiveStep = False
simulationSettings.staticSolver.newton.maxIterations = 50
simulationSettings.staticSolver.newton.relativeTolerance = 1e-10
simulationSettings.staticSolver.newton.absoluteTolerance = 1e-10
simulationSettings.staticSolver.verboseMode = 0
simulationSettings.solution.file.write = False
simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse

if not testIsActive:
    systemContainer.visualizationSettings.nodes.show = False
    systemContainer.visualizationSettings.contour.outputVariable = exu.OutputVariableType.Displacement
    systemContainer.visualizationSettings.contour.outputVariableComponent = -1
    systemContainer.renderer.Start()
    systemContainer.renderer.DoIdleTasks()

for increment in range(1, numberOfIncrements + 1):
    #each increment starts from the solution of the previous one (SolveStatic starts from the initial configuration)
    mbs.systemData.SetODE2Coordinates(mbs.systemData.GetODE2Coordinates(exu.ConfigurationType.Current),
                                      exu.ConfigurationType.Initial)
    mbs.SetObjectParameter(loadConstraint, 'offset', -finalDisplacementA * increment / numberOfIncrements)
    mbs.SolveStatic(simulationSettings)

if not testIsActive:
    systemContainer.renderer.DoIdleTasks()
    systemContainer.renderer.Stop()

displacementA = radius - mbs.GetNodeOutput(nodeA, exu.OutputVariableType.Position)[2]    #-W_A, inwards
displacementB = mbs.GetNodeOutput(nodeB, exu.OutputVariableType.Position)[1] - radius    #U_B, outwards
force = 4. * abs(float(np.atleast_1d(mbs.GetObjectOutput(loadConstraint, exu.OutputVariableType.Force))[0]))
exu.Print(f'{numberOfElements} x {numberOfElements} elements: -W_A = {displacementA:.4f}, P/Pmax = {force / maximumForce:.5f}, '
          f'U_B = {displacementB:.4f} (Sze et al. at P/Pmax = 1: -W_A = {referenceDisplacementA}, U_B = {referenceDisplacementB})')

testResult = force / maximumForce + displacementB / radius
exu.Print('solution of ANCFThinPlatePinchedCylinderTest=', testResult)
exu.sys['testResult'] = testResult
