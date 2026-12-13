#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Large deflection of a cantilever under an end shear force, benchmark of Sze, Liu, Lo (2004),
#           Section 3.1: a beam-like strip of ObjectANCFThinPlate (nx x 1 elements, Poisson ratio 0) is
#           compared with ObjectANCFCable2D with the same number of elements, each with the full and the
#           reduced integration. The strip is clamped at its nodes, the non-conforming transverse slope modes
#           are suppressed (AddSlopeConformityConstraints) and the tip force is applied as consistent line
#           load (ApplyEdgeLoad, distributed=True); then the plate reproduces the cable. The plate normal is
#           +y, so plate and cable bend in the same plane. Reference: exact elastica for P L^2/EI = 4,
#           -U/L = 0.328941, W/L = 0.669964.
#           A second load case: a strip under an end moment rolls into a quarter cylinder, checked against the
#           analytic radius and ObjectANCFCable2D.
#           As test (testIsActive): 4 elements, the result is the sum of the normalized tip displacements
#           (-U + W)/L of the four models; the error of 2 elements must be larger for each model, and the end
#           moment case must pass its checks; a failed check adds 1000 to the result.
#           As example: a convergence study on 2 to 24 elements, a table and a plot of the relative error over the
#           number of elements, and the solution on 16 elements (mesh of Sze et al.) with graphics and the
#           SolutionViewer. From 16 elements on, the error stays at 3e-5, the axial strain P/(EA) of the strip,
#           which the inextensible elastica does not have.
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
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform
from exudyn.utilities import Cable2D, MarkerNodePosition, LoadForceVector
from exudyn.beams import GenerateBeamElementsAlongLine
from exudyn.shells import ShellMesh, AddClampToGround, AddSlopeConformityConstraints, ApplyEdgeLoad

testIsActive = exu.sys.get('testIsActive', False)   #True when run by the test suite: small model, no graphics

#benchmark parameters (Sze et al. 2004, Section 3.1)
length = 10.
width = 1.
thickness = 0.1
youngsModulus = 1.2e6
density = 1.                                                    #static problem, the mass is not used
bendingStiffness = youngsModulus * width * thickness**3 / 12.   #EI = 100
tipForce = 4. * bendingStiffness / length**2                    #P L^2/EI = 4
exactTipDisplacementU = 0.328941 * length                       #-U of the exact elastica
exactTipDisplacementW = 0.669964 * length                       #W of the exact elastica

numberOfLoadSteps = 4
plateOffsetZ = 1.5                                              #distance in z between the strips (graphics only)

#clamp of a strip with normal +y and width along -z, order [x, y, z, sx_x, sx_y, sx_z, sy_x, sy_y, sy_z]:
#positions and the bending slopes fixed, the stretching slopes sx_x and sy_z free; z is fixed at one node only
clampFirstNode = [1, 1, 1, 0, 1, 1, 1, 1, 0]
clampOtherNodes = [1, 1, 0, 0, 1, 1, 1, 1, 0]


def CreatePlateStrip(mbs, numberOfElements, integrationMode, positionZ):
    """Create the clamped, beam-like strip of ANCF thin plate elements with the tip force.
    @param mbs: main system
    @param numberOfElements: number of elements along the strip
    @param integrationMode: useReducedOrderIntegration of the plate elements (0 or 1)
    @param positionZ: z coordinate of the edge of the strip at y = 0
    @return: list of the tip node numbers"""
    plateMesh = ShellMesh(vertices=[[0, 0, positionZ], [length, 0, positionZ],
                                    [length, 0, positionZ - width], [0, 0, positionZ - width]],
                          numberOfElementsX=numberOfElements, numberOfElementsY=1,
                          youngsModulus=youngsModulus, poissonsRatio=0., density=density, thickness=thickness)
    plateMesh.CreateANCFThinPlateElements(mbs, useReducedOrderIntegration=integrationMode)
    for index, nodeNumber in enumerate(plateMesh.boundaryNodeNumbers['left']):
        AddClampToGround(mbs, nodeNumber, fixedConstraints=clampFirstNode if index == 0 else clampOtherNodes)
    AddSlopeConformityConstraints(mbs, plateMesh, direction='x')
    ApplyEdgeLoad(mbs, plateMesh, 'right', loadVector=[0, -tipForce, 0], distributed=True)
    return plateMesh.boundaryNodeNumbers['right']


def CreateCable(mbs, numberOfElements, integrationMode):
    """Create the clamped ANCF cable along x with the tip force.
    @param mbs: main system
    @param numberOfElements: number of elements along the cable
    @param integrationMode: useReducedOrderIntegration of the cable elements (0 or 2)
    @return: list with the tip node number"""
    cableTemplate = Cable2D(massPerLength=density * width * thickness, bendingStiffness=bendingStiffness,
                            axialStiffness=youngsModulus * width * thickness,
                            useReducedOrderIntegration=integrationMode)
    cable = GenerateBeamElementsAlongLine(mbs, positionStart=[0, 0, 0], positionEnd=[length, 0, 0],
                                          numberOfElements=numberOfElements, beamTemplate=cableTemplate,
                                          groundConstraintsStart=[True, True, False, True])
    tipNode = cable['nodes'][-1]
    mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=tipNode)),
                                loadVector=[0, -tipForce, 0]))
    return [tipNode]


def TipDisplacements(mbs, tipNodes):
    """Mean tip displacement of the given nodes as (-U, W), positive for the bent cantilever.
    @param mbs: main system (solved)
    @param tipNodes: list of node numbers at the tip
    @return: (-U, W), the shortening along x and the deflection in -y"""
    displacement = np.mean([mbs.GetNodeOutput(nodeNumber, exu.OutputVariableType.Displacement)
                            for nodeNumber in tipNodes], axis=0)
    return -displacement[0], -displacement[1]


def RunModel(numberOfElements, showGraphics=False):
    """The four models in one system, they are independent of each other, under the tip force.
    @param numberOfElements: number of elements of each strip and cable
    @param showGraphics: True: renderer during the solution, and the solution in memory for the SolutionViewer
    @return: (tipDisplacements, mbs): dictionary of (-U, W) per model and the solved system"""
    systemContainer = exu.SystemContainer()
    mbs = systemContainer.AddSystem()

    models = {'ANCFThinPlate, full integration': CreatePlateStrip(mbs, numberOfElements, 0, -plateOffsetZ),
              'ANCFThinPlate, reduced integration': CreatePlateStrip(mbs, numberOfElements, 1, -2 * plateOffsetZ - width),
              'ANCFCable2D, full integration': CreateCable(mbs, numberOfElements, 0),
              'ANCFCable2D, reduced integration': CreateCable(mbs, numberOfElements, 2)}
    mbs.Assemble()

    simulationSettings = exu.SimulationSettings()
    simulationSettings.staticSolver.numberOfLoadSteps = numberOfLoadSteps
    simulationSettings.staticSolver.newton.relativeTolerance = 1e-12   #converged to round-off: the result does not depend on the load steps
    simulationSettings.staticSolver.newton.absoluteTolerance = 1e-12
    simulationSettings.staticSolver.verboseMode = 1 if showGraphics else 0
    simulationSettings.solution.file.write = False
    simulationSettings.solution.storeInternal = showGraphics #for the SolutionViewer
    simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse

    if showGraphics:
        systemContainer.visualizationSettings.nodes.show = False
        systemContainer.visualizationSettings.loads.show = False
        systemContainer.visualizationSettings.bodies.beams.axialTiling = 32
        systemContainer.visualizationSettings.contour.outputVariable = exu.OutputVariableType.CurvatureLocal
        systemContainer.visualizationSettings.contour.outputVariableComponent = 0
        systemContainer.renderer.Start()
        systemContainer.renderer.DoIdleTasks()

    mbs.SolveStatic(simulationSettings)

    if showGraphics:
        systemContainer.renderer.DoIdleTasks()
        systemContainer.renderer.Stop()

    return {label: TipDisplacements(mbs, tipNodes) for label, tipNodes in models.items()}, mbs


def RelativeError(tipDisplacements):
    """Error against the exact elastica: the larger relative error of -U and W."""
    return max(abs(tipDisplacements[0] / exactTipDisplacementU - 1), abs(tipDisplacements[1] / exactTipDisplacementW - 1))


def PrintResults(numberOfElements, tipDisplacements):
    """Print the tip displacements of the four models against the elastica, and the plate against the cable."""
    exu.Print(f'{numberOfElements} elements:')
    for label, (tipDisplacementU, tipDisplacementW) in tipDisplacements.items():
        exu.Print(f'  {label:36s}: -U = {tipDisplacementU:.6f}, W = {tipDisplacementW:.6f}; elastica: relative deviation '
                  f'{tipDisplacementU / exactTipDisplacementU - 1:+.2e}, {tipDisplacementW / exactTipDisplacementW - 1:+.2e}')
    #the plate strip reproduces the cable with the same integration (full: 0 and 0, reduced: 1 and 2)
    labels = list(tipDisplacements.keys())
    for plateLabel, cableLabel in [(labels[0], labels[2]), (labels[1], labels[3])]:
        deviation = np.array(tipDisplacements[plateLabel]) - np.array(tipDisplacements[cableLabel])
        exu.Print(f'  {plateLabel} vs {cableLabel}: tip deviation {cMath.norm(deviation):.3e}')


failedChecks = 0
def Check(condition, text):
    global failedChecks
    if not condition:
        failedChecks += 1
        exu.Print('ANCFThinPlateCantileverTest: FAILED:', text)


if testIsActive:
    numberOfElements = 4
    tipDisplacements, mbs = RunModel(numberOfElements)
    PrintResults(numberOfElements, tipDisplacements)
    testResult = 0.
    for tipDisplacementU, tipDisplacementW in tipDisplacements.values():
        testResult += (tipDisplacementU + tipDisplacementW) / length

    #the coarser mesh is farther from the elastica, for each of the four models
    coarseDisplacements, unusedMbs = RunModel(2)
    for label in tipDisplacements:
        exu.Print(f'{label:36s}: relative error 2 elements {RelativeError(coarseDisplacements[label]):.3e}, '
                  f'{numberOfElements} elements {RelativeError(tipDisplacements[label]):.3e}')
        Check(RelativeError(coarseDisplacements[label]) > RelativeError(tipDisplacements[label]),
              label + ': the error of 2 elements is larger than that of 4 elements')
else:
    #convergence study; the mesh of Sze et al. (16 elements) with graphics
    meshes = [2, 4, 8, 16, 24]   #from 32 elements on, the Newton iteration with 4 load steps does not converge
    errors = []                     #rows: number of elements, relative error of the four models
    for numberOfElements in meshes:
        tipDisplacements, meshMbs = RunModel(numberOfElements, showGraphics=(numberOfElements == 16))
        if numberOfElements == 16:
            mbs = meshMbs
            testResult = 0.
            for tipDisplacementU, tipDisplacementW in tipDisplacements.values():
                testResult += (tipDisplacementU + tipDisplacementW) / length
        PrintResults(numberOfElements, tipDisplacements)
        errors += [[numberOfElements] + [RelativeError(values) for values in tipDisplacements.values()]]

    labels = list(tipDisplacements.keys())
    exu.Print(f'\nconvergence against the exact elastica, -U/L = {exactTipDisplacementU / length}, '
              f'W/L = {exactTipDisplacementW / length}: larger relative error of -U and W')
    exu.Print('elements  ' + '  '.join(f'{label:>34s}' for label in labels))
    for row in errors:
        exu.Print(f'{row[0]:8d}  ' + '  '.join(f'{value:34.3e}' for value in row[1:]))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#a second load case (#3565): a strip of 1 m x 0.1 m under an end moment M = D b pi/(2 L) rolls into a quarter cylinder
#of radius R = 2 L/pi, its end reaches (R, R), as ObjectANCFCable2D with the bending stiffness D b; checked against the
#analytic radius and the cable, a failed check adds 1000 to the result
from exudyn.utilities import MarkerNodeRigid, Torque, ObjectANCFCable2D
(momentLength, momentWidth, momentThickness, momentE) = (1., 0.1, 0.01, 2.1e9)
momentElements = 8
plateStiffnessD = momentE * momentThickness**3 / 12     #Poisson's ratio 0
cylinderRadius = 2 * momentLength / np.pi
endMoment = plateStiffnessD * momentWidth / cylinderRadius

def MomentSettings():
    settings = exu.SimulationSettings()
    settings.staticSolver.numberOfLoadSteps = 5
    settings.staticSolver.verboseMode = 0
    settings.solution.file.write = False
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    return settings

mbsMoment = exu.SystemContainer().AddSystem()
strip = ShellMesh(vertices=[[0, 0, 0], [momentLength, 0, 0], [momentLength, momentWidth, 0], [0, momentWidth, 0]],
                  numberOfElementsX=momentElements, numberOfElementsY=1,
                  youngsModulus=momentE, poissonsRatio=0., density=1000, thickness=momentThickness)
strip.CreateANCFThinPlateElements(mbsMoment)
oGroundMoment = mbsMoment.CreateGround()
for nodeNumber in strip.boundaryNodeNumbers['left']:    #clamped
    mbsMoment.CreateGenericJoint(itemNumbers=[oGroundMoment, mbsMoment.AddMarker(MarkerNodeRigid(nodeNumber=nodeNumber))])
endNodes = strip.boundaryNodeNumbers['right']
for nodeNumber in endNodes:     #the moment about -y bends the strip upwards, half at each corner node
    mbsMoment.AddLoad(Torque(markerNumber=mbsMoment.AddMarker(MarkerNodeRigid(nodeNumber=nodeNumber)),
                             loadVector=[0, -endMoment / len(endNodes), 0]))
mbsMoment.Assemble()
mbsMoment.SolveStatic(MomentSettings())
endPlate = np.mean([mbsMoment.GetNodeOutput(nodeNumber, exu.OutputVariableType.Position) for nodeNumber in endNodes], axis=0)

mbsCable = exu.SystemContainer().AddSystem()
cableInfo = GenerateBeamElementsAlongLine(mbsCable, positionStart=[0, 0, 0], positionEnd=[momentLength, 0, 0],
                                          numberOfElements=momentElements,
                                          beamTemplate=ObjectANCFCable2D(massPerLength=1, bendingStiffness=plateStiffnessD * momentWidth,
                                                                         axialStiffness=momentE * momentThickness * momentWidth),
                                          groundConstraintsStart=[1, 1, 1, 1])
mbsCable.AddLoad(Torque(markerNumber=mbsCable.AddMarker(MarkerNodeRigid(nodeNumber=cableInfo['nodes'][-1])),
                        loadVector=[0, 0, endMoment]))
mbsCable.Assemble()
mbsCable.SolveStatic(MomentSettings())
endCable = np.array(mbsCable.GetNodeOutput(cableInfo['nodes'][-1], exu.OutputVariableType.Position))

exu.Print(f'end moment: end of the plate (x, z) = ({endPlate[0]:.6f}, {endPlate[2]:.6f}), cable (x, y) = '
          f'({endCable[0]:.6f}, {endCable[1]:.6f}), quarter cylinder R = {cylinderRadius:.6f}')
Check(abs(endPlate[0] - cylinderRadius) < 2e-5 * cylinderRadius and abs(endPlate[2] - cylinderRadius) < 2e-5 * cylinderRadius,
      'end moment: the plate against the quarter cylinder')
Check(abs(endPlate[0] - endCable[0]) < 2e-5 and abs(endPlate[2] - endCable[1]) < 2e-5, 'end moment: the plate against ObjectANCFCable2D')
Check(abs(endPlate[1] - 0.5 * momentWidth) < 1e-10, 'end moment: the strip keeps its width')
testResult += 1000 * failedChecks

exu.Print('solution of ANCFThinPlateCantileverTest=', testResult)
exu.sys['testResult'] = testResult

if not testIsActive:
    mbs.PlotSensor(sensorNumbers=[np.array(errors)] * 4, components=[0, 1, 2, 3], componentsX=[-1] * 4, labels=labels,
                   xLabel='number of elements', yLabel='relative error of the tip displacement',
                   markerStyles=['o', 's', 'x', '+'], logScaleX=True, logScaleY=True, closeAll=True)
    mbs.SolutionViewer()        #the tip force on 16 elements
