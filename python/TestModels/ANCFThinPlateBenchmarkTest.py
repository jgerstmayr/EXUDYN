#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Two benchmarks of ObjectANCFThinPlate (#2229, #2230). (1) A plate strip of 1 m x 0.1 m, clamped at one end
#           and loaded by an end moment M = D b pi/(2 L), rolls into a quarter cylinder of radius R = 2 L/pi: the end
#           reaches (R, R) in the static solution with large rotations, as ObjectANCFCable2D with the bending stiffness
#           D b does (Poisson's ratio 0, so that the strip bends as a beam). (2) The pinched hemisphere with an 18
#           degree hole of MacNeal and Harder (1985): R = 10, t = 0.04, E = 6.825e7, nu = 0.3, two pairs of opposite
#           radial forces of 2 at the equator, inward and outward; a quarter with symmetry conditions on the
#           positions and slopes. The radial displacement under the loads is 0.094 in MacNeal and Harder, 0.0924 in
#           later converged solutions; the 12 x 12 mesh of the quarter gives 0.0929, 0.0935 with 24 x 24. The
#           forces are scaled by 1/100 to give the linear response of the benchmark.
#           Run alone, it shows the hemisphere in the SolutionViewer.
#
# Author:   Johannes Gerstmayr
# Date:     2026-11-14
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
from exudyn.shells import ShellMesh, SurfaceMap, AddNodeConstraints
from exudyn.beams import GenerateBeamElementsAlongLine
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform
import numpy as np
testIsActive = exu.sys.get('testIsActive', False) #run alone: the solution file and the SolutionViewer

errors = 0 #the number of failed checks

def Check(condition, text):
    global errors
    if not condition:
        errors += 1
        exu.Print('ANCFThinPlateBenchmarkTest: FAILED:', text)

def StaticSettings(numberOfLoadSteps):
    simulationSettings = exu.SimulationSettings()
    simulationSettings.staticSolver.numberOfLoadSteps = numberOfLoadSteps
    simulationSettings.staticSolver.verboseMode = 0
    simulationSettings.solution.file.write = False
    simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    return simulationSettings

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) a plate strip rolled into a quarter cylinder
(L, b, t, E) = (1., 0.1, 0.01, 2.1e9)
nElements = 8
D = E*t**3/12 #nu = 0
R = 2*L/np.pi
M = D*b/R

SC = exu.SystemContainer()
mbs = SC.AddSystem()
strip = ShellMesh(vertices=[[0,0,0],[L,0,0],[L,b,0],[0,b,0]], numberOfElementsX=nElements, numberOfElementsY=1,
                  youngsModulus=E, poissonsRatio=0., density=1000, thickness=t)
strip.CreateANCFThinPlateElements(mbs)
oGround = mbs.CreateGround()
for node in strip.boundaryNodeNumbers['left']: #clamped
    mbs.CreateGenericJoint(itemNumbers=[oGround, mbs.AddMarker(MarkerNodeRigid(nodeNumber=node))])
endNodes = strip.boundaryNodeNumbers['right']
for node in endNodes: #the moment about -y bends the strip upwards, half at each corner node
    mbs.AddLoad(Torque(markerNumber=mbs.AddMarker(MarkerNodeRigid(nodeNumber=node)), loadVector=[0,-M/len(endNodes),0]))
mbs.Assemble()
mbs.SolveStatic(StaticSettings(10))
pPlate = np.mean([mbs.GetNodeOutput(node, exu.OutputVariableType.Position) for node in endNodes], axis=0)

SC2 = exu.SystemContainer()
mbs2 = SC2.AddSystem()
cable = ObjectANCFCable2D(physicsMassPerLength=1, physicsBendingStiffness=D*b, physicsAxialStiffness=E*t*b)
beamInfo = GenerateBeamElementsAlongLine(mbs2, positionStart=[0,0,0], positionEnd=[L,0,0], numberOfElements=nElements,
                                         beamTemplate=cable, groundConstraintsStart=[1,1,1,1])
mbs2.AddLoad(Torque(markerNumber=mbs2.AddMarker(MarkerNodeRigid(nodeNumber=beamInfo['nodes'][-1])), loadVector=[0,0,M]))
mbs2.Assemble()
mbs2.SolveStatic(StaticSettings(10))
pCable = np.array(mbs2.GetNodeOutput(beamInfo['nodes'][-1], exu.OutputVariableType.Position))

exu.Print('(1) end of the plate (x, z):', pPlate[0], pPlate[2], 'cable (x, y):', pCable[0], pCable[1], 'analytic:', R)
Check(abs(pPlate[0] - R) < 2e-5*R and abs(pPlate[2] - R) < 2e-5*R, 'plate against the quarter cylinder')
Check(abs(pPlate[0] - pCable[0]) < 2e-5 and abs(pPlate[2] - pCable[1]) < 2e-5, 'plate against ObjectANCFCable2D')
Check(abs(pPlate[1] - 0.5*b) < 1e-10, 'the strip keeps its width')
u = pPlate[0] + pPlate[2]

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) the pinched hemisphere, a quarter
(R, t, E, nu, F) = (10., 0.04, 6.825e7, 0.3, 2.)
loadFactor = 0.01 #the linear response
n = 12
SC3 = exu.SystemContainer()
mbs3 = SC3.AddSystem()
shell = ShellMesh(vertices=[[0,0,0],[1,0,0],[1,1,0],[0,1,0]], numberOfElementsX=n, numberOfElementsY=n,
                  youngsModulus=E, poissonsRatio=nu, density=1000, thickness=t,
                  surfaceMap=SurfaceMap.HemisphericalShell(1., 1., R, 18/180*np.pi, thetaRange=np.pi/2))
shell.CreateANCFThinPlateElements(mbs3)
boundary = shell.boundaryNodeNumbers
#the coordinates of a node: 0-2 position, 3-5 slope along the circumference, 6-8 slope along the meridian
for node in boundary['left']: #the plane y = 0: the position y, the slope along the circumference normal to it
    AddNodeConstraints(mbs3, node, [1, 3, 5, 7])
for node in boundary['right']: #the plane x = 0
    AddNodeConstraints(mbs3, node, [0, 4, 5, 6])
(nA, nB) = (boundary['top'][0], boundary['top'][-1]) #the equator at x = R and at y = R
AddNodeConstraints(mbs3, nA, [2]) #the translation along z
radialA = np.array(mbs3.GetNodeParameter(nA, 'referenceCoordinates')[0:3])/R
radialB = np.array(mbs3.GetNodeParameter(nB, 'referenceCoordinates')[0:3])/R
#half of each force acts on the quarter: the load points lie on its symmetry planes
mbs3.AddLoad(Force(markerNumber=mbs3.AddMarker(MarkerNodePosition(nodeNumber=nA)), loadVector=list(-0.5*F*loadFactor*radialA)))
mbs3.AddLoad(Force(markerNumber=mbs3.AddMarker(MarkerNodePosition(nodeNumber=nB)), loadVector=list(0.5*F*loadFactor*radialB)))
mbs3.Assemble()
simulationSettings = StaticSettings(1)
simulationSettings.staticSolver.newton.relativeTolerance = 1e-6 #the residual of the small load reaches the rounding of the stiffness
simulationSettings.solution.file.write = not testIsActive
mbs3.SolveStatic(simulationSettings)
uA = -np.array(mbs3.GetNodeOutput(nA, exu.OutputVariableType.Displacement)) @ radialA / loadFactor
uB = np.array(mbs3.GetNodeOutput(nB, exu.OutputVariableType.Displacement)) @ radialB / loadFactor
exu.Print('(2) radial displacement inward %.6f, outward %.6f; MacNeal and Harder 0.094, converged 0.0924' % (uA, uB))
Check(abs(uA - uB) < 5e-4*uA, 'the inward and outward displacements agree') #up to the geometric nonlinearity of the scaled forces
Check(0.0924*0.99 < uA < 0.094*1.01, 'the hemisphere within 1 percent of the references')
u += uA + uB

exu.Print('ANCFThinPlateBenchmarkTest: failed checks:', errors)
u += errors
exu.Print('solution of ANCFThinPlateBenchmarkTest=', u)
exu.sys['testResult'] = u

if not testIsActive:
    SC3.visualizationSettings.contour.outputVariable = exu.OutputVariableType.Displacement
    SC3.visualizationSettings.contour.outputVariableComponent = -1
    mbs3.SolutionViewer()
