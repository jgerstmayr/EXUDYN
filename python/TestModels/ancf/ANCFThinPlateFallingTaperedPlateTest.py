#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Square plate with linearly varying thickness that falls under gravity, pinned at one corner (spherical
#           joint): the plate of ObjectANCFThinPlate elements, created with ShellMesh, has the thickness 30 mm at
#           x = 0 and 15 mm at x = L, given at the nodes (thicknessAtNodes, bilinear in each element); gravity acts
#           on the mass of each element (LoadMassProportional). The very soft plate swings down and deforms
#           strongly; dynamic solution with the generalized-alpha method and the reduced integration. It checks the
#           mass matrix, the gravity load and the stiffness for variable thickness in a large motion.
#           As test (testIsActive): 4 x 4 elements, 0.2 s in 50 steps; as example: 12 x 12 elements, 0.6 s in 500 steps
#           with graphics.
#           The result is the sum of the coordinates of the displacement of the free corner (L, L) at the end,
#           divided by L.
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
from exudyn.utilities import MarkerBodyMass, LoadMassProportional
from exudyn.shells import ShellMesh, AddSphericalJointToGround

testIsActive = exu.sys.get('testIsActive', False)   #True when run by the test suite: small model, no graphics

#parameters of the plate
plateLength = 0.5                       #L, square plate L x L
youngsModulus = 1e6
poissonRatio = 0.3
density = 5540.
thicknessAtJoint = 0.030                #thickness at x = 0
thicknessAtFreeEdge = 0.015             #thickness at x = L
gravity = [0, 0, -9.81]

numberOfElements = 4 if testIsActive else 12
endTime = 0.2 if testIsActive else 0.6
stepSize = 4e-3 if testIsActive else 1.2e-3


def Thickness(x):
    """Thickness of the plate, linear in x.
    @param x: global x coordinate in [0, plateLength]
    @return: thickness at x"""
    return thicknessAtJoint + (thicknessAtFreeEdge - thicknessAtJoint) * x / plateLength


systemContainer = exu.SystemContainer()
mbs = systemContainer.AddSystem()

#thickness at the nodes, in the order of the nodes of ShellMesh (x runs fastest)
thicknessAtNodes = [Thickness(ix * plateLength / numberOfElements)
                    for iy in range(numberOfElements + 1) for ix in range(numberOfElements + 1)]
plateMesh = ShellMesh(vertices=[[0, 0, 0], [plateLength, 0, 0], [plateLength, plateLength, 0], [0, plateLength, 0]],
                      numberOfElementsX=numberOfElements, numberOfElementsY=numberOfElements,
                      youngsModulus=youngsModulus, poissonsRatio=poissonRatio, density=density,
                      thicknessAtNodes=thicknessAtNodes)
plateMesh.CreateANCFThinPlateElements(mbs, useReducedOrderIntegration=1)
for elementNumber in plateMesh.elementNumbers:
    mbs.AddLoad(LoadMassProportional(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=elementNumber)),
                                     loadVector=gravity))

jointNode = plateMesh.vertexNodeNumbers[0]          #corner (0, 0)
freeCornerNode = plateMesh.vertexNodeNumbers[2]     #corner (L, L)
AddSphericalJointToGround(mbs, jointNode)
mbs.Assemble()

simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.endTime = endTime
simulationSettings.timeIntegration.numberOfSteps = int(round(endTime / stepSize))
simulationSettings.timeIntegration.newton.useModifiedNewton = False
simulationSettings.timeIntegration.verboseMode = 0 if testIsActive else 1
simulationSettings.solution.file.write = False
simulationSettings.solution.storeInternal = not testIsActive #for the SolutionViewer
simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse

if not testIsActive:
    systemContainer.visualizationSettings.nodes.show = False
    systemContainer.visualizationSettings.loads.show = False
    systemContainer.visualizationSettings.contour.outputVariable = exu.OutputVariableType.StressLocal
    systemContainer.visualizationSettings.contour.outputVariableComponent = -1
    systemContainer.renderer.Start()
    systemContainer.renderer.DoIdleTasks()

mbs.SolveDynamic(simulationSettings)

if not testIsActive:
    systemContainer.renderer.DoIdleTasks()
    systemContainer.renderer.Stop()
    mbs.SolutionViewer()

cornerDisplacement = mbs.GetNodeOutput(freeCornerNode, exu.OutputVariableType.Displacement)
exu.Print(f'{numberOfElements} x {numberOfElements} elements, t = {endTime} s: displacement of the free corner '
          f'{np.round(cornerDisplacement, 6)}')

testResult = np.sum(cornerDisplacement) / plateLength
exu.Print('solution of ANCFThinPlateFallingTaperedPlateTest=', testResult)
exu.sys['testResult'] = testResult
