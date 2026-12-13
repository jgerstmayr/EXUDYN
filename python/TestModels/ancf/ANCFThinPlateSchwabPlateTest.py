#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Test cases of Schwab, Gerstmayr, Meijaard (DETC2007-34754) for the flat square plate of
#           ObjectANCFThinPlate elements: L = 1 m, h = 0.02 m, E = 2e10 Pa, nu = 0.3, rho = 7800 kg/m^3, full Gauss
#           integration (the setting of the paper values). Static cantilever under a distributed transverse force
#           (paper Table 2) and a distributed bending moment (Table 1), w/w_exact (Euler-Bernoulli); dimensionless
#           eigenfrequencies Omega = omega/omega0, omega0 = pi^2 sqrt(D/(rho h L^4)), of the free plate (FFFF,
#           Table 6), the simply supported plate (SSSS, Table 7) and the clamped plate (CCCC, Table 8).
#           As test (testIsActive): the static cases and the first three eigenfrequencies of CCCC and SSSS on a
#           4 x 4 mesh; the error of the first eigenfrequency of SSSS on 2 x 2 elements must be larger than on
#           4 x 4 elements, a failed check adds 1000 to the result.
#           As example: ten eigenfrequencies of the three plates on 2 x 2 to 20 x 20 elements; those of the free
#           plate compared with the paper on 2 x 2 to 16 x 16 elements (Table 4), all three on the 16 x 16 mesh of
#           the paper with the paper values rounded to the digits the paper gives; a table and a plot of the
#           relative error of the first eigenfrequency against the analytic value (exact for SSSS, Rayleigh-Ritz
#           for FFFF and CCCC) over the number of elements, and the eigenmodes of CCCC on 16 x 16 elements with
#           AnimateModes. The first eigenfrequency of CCCC is closer on 2 x 2 than on 4 x 4 elements.
#
# Author:   Michael Pieber (Design / Prompting; test cases extracted from pytest.py of Johannes Gerstmayr)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-16
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import numpy as np
import exudyn as exu
from exudyn.utilities import MarkerNodeRigid, LoadForceVector, LoadTorqueVector
from exudyn.shells import ShellMesh

testIsActive = exu.sys.get('testIsActive', False)   #True when run by the test suite: small model, no graphics

#plate of the paper
length = 1.
thickness = 0.02
youngsModulus = 2e10
poissonRatio = 0.3
density = 7800.
plateStiffness = youngsModulus * thickness**3 / (12 * (1 - poissonRatio**2))   #D
omega0 = np.pi**2 / length**2 * np.sqrt(plateStiffness / (density * thickness))

#dimensionless eigenfrequencies of the paper (column ANCFtp, 16 x 16 mesh, 2601 DOF)
paperEigenfrequencies = {
    #Table 6, six digits (Table 4 gives the same values with four digits, truncated)
    'freeFree': [1.365120, 1.986060, 2.460272, 3.526086, 3.526086, 6.196423, 6.196423, 6.444354, 7.023856, 7.811720],
    'simplySupported': [1.995853, 4.983621, 4.983621, 7.935062, 9.964255, 9.964255, 12.856629, 12.856629,
                        16.940498, 16.940498],     #Table 7
    'clamped': [3.631785, 7.397881, 7.397881, 10.833617, 13.262707, 13.331566, 16.467135, 16.467135, 21.235469,
                21.235469],                         #Table 8
}
numberOfRigidBodyModes = 6                          #free plate

#dimensionless eigenfrequencies of the free plate of the paper for the meshes 2 x 2 to 16 x 16 (Table 4, column ANCFtp,
#four digits, rounded or truncated)
paperFreeFreeMeshes = {
    2: [1.3809, 1.9819, 2.4436, 3.4167, 3.4167, 6.4302, 7.0588, 7.0588, 7.6616, 8.9273],
    4: [1.3700, 1.9922, 2.4741, 3.5158, 3.5158, 6.2594, 6.2594, 6.3489, 7.0543, 7.6272],
    8: [1.3664, 1.9876, 2.4636, 3.5251, 3.5251, 6.2138, 6.2138, 6.4188, 7.0372, 7.7839],
    16: [1.3651, 1.9861, 2.4602, 3.5261, 3.5261, 6.1964, 6.1964, 6.4444, 7.0239, 7.8117],
}
#first dimensionless eigenfrequency of the plate: Rayleigh-Ritz values of the paper for FFFF and CCCC (Tables 6 and 8),
#the exact value n^2 + m^2 = 2 for SSSS
analyticFirstEigenfrequency = {'freeFree': 1.364614, 'simplySupported': 2., 'clamped': 3.646062}


def CreatePlate(mbs, numberOfElements):
    """Create the square plate of ANCF thin plate elements with full Gauss integration.
    @param mbs: main system
    @param numberOfElements: number of elements along each side
    @return: the ShellMesh of the plate"""
    plateMesh = ShellMesh(vertices=[[0, 0, 0], [length, 0, 0], [length, length, 0], [0, length, 0]],
                          numberOfElementsX=numberOfElements, numberOfElementsY=numberOfElements,
                          youngsModulus=youngsModulus, poissonsRatio=poissonRatio, density=density, thickness=thickness)
    plateMesh.CreateANCFThinPlateElements(mbs, useReducedOrderIntegration=0)
    return plateMesh


def StaticCantilever(numberOfElements, applyForce):
    """Static cantilever: the bottom edge clamped, the top edge loaded with the total force 1 N in -z or the total
    moment 1 Nm about x, distributed on its nodes by the trapezoidal rule.
    @param numberOfElements: number of elements along each side
    @param applyForce: True: transverse force (paper Table 2); False: bending moment (paper Table 1)
    @return: tip deflection divided by the Euler-Bernoulli solution"""
    systemContainer = exu.SystemContainer()
    mbs = systemContainer.AddSystem()
    plateMesh = CreatePlate(mbs, numberOfElements)
    ground = mbs.CreateGround()
    for nodeNumber in plateMesh.boundaryNodeNumbers['bottom']:
        mbs.CreateGenericJoint(itemNumbers=[ground, mbs.AddMarker(MarkerNodeRigid(nodeNumber=nodeNumber))])
    topEdge = plateMesh.boundaryNodeNumbers['top']
    for nodeNumber in topEdge:
        weight = (0.5 if nodeNumber in (topEdge[0], topEdge[-1]) else 1.) / numberOfElements
        marker = mbs.AddMarker(MarkerNodeRigid(nodeNumber=nodeNumber))
        if applyForce:
            mbs.AddLoad(LoadForceVector(markerNumber=marker, loadVector=[0, 0, -weight]))
        else:
            mbs.AddLoad(LoadTorqueVector(markerNumber=marker, loadVector=[weight, 0, 0]))
    mbs.Assemble()
    simulationSettings = exu.SimulationSettings()
    simulationSettings.staticSolver.numberOfLoadSteps = 1      #linear problem (load 1 N, deflection ~1e-5 m)
    simulationSettings.staticSolver.newton.relativeTolerance = 1e-6
    simulationSettings.staticSolver.newton.absoluteTolerance = 1e-6
    simulationSettings.staticSolver.verboseMode = 0
    simulationSettings.solution.file.write = False
    simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    mbs.SolveStatic(simulationSettings)
    tipDeflection = abs(mbs.GetNodeOutput(topEdge[0], exu.OutputVariableType.Displacement)[2])
    exactDeflection = length**3 / (3 * plateStiffness) if applyForce else length**2 / (2 * plateStiffness)
    return tipDeflection / exactDeflection


def Eigenfrequencies(numberOfElements, boundaryCondition, numberOfFrequencies, returnModel=False):
    """Dimensionless eigenfrequencies Omega = omega/omega0 of the plate.
    @param numberOfElements: number of elements along each side
    @param boundaryCondition: 'freeFree', 'simplySupported' (SphericalJoint at the boundary nodes) or 'clamped'
        (GenericJoint at the boundary nodes)
    @param numberOfFrequencies: number of eigenfrequencies; the rigid body modes of the free plate are left out
    @param returnModel: True: also return the system container, the system and the eigenvectors in the columns
    @return: numpy array of the first numberOfFrequencies dimensionless eigenfrequencies; with returnModel, the tuple
        (frequencies, systemContainer, mbs, eigenvectors)"""
    systemContainer = exu.SystemContainer()
    mbs = systemContainer.AddSystem()
    plateMesh = CreatePlate(mbs, numberOfElements)
    ground = mbs.CreateGround()
    for nodeNumber in plateMesh.boundaryNodeNumbers['all'] if boundaryCondition != 'freeFree' else []:
        marker = mbs.AddMarker(MarkerNodeRigid(nodeNumber=nodeNumber))
        if boundaryCondition == 'simplySupported':
            mbs.CreateSphericalJoint(itemNumbers=[ground, marker])
        else:
            mbs.CreateGenericJoint(itemNumbers=[ground, marker])
    mbs.Assemble()
    isFreeFree = boundaryCondition == 'freeFree'
    skippedModes = numberOfRigidBodyModes if isFreeFree else 0
    eigenvalues, eigenvectors = mbs.ComputeODE2Eigenvalues(useSparseSolver=isFreeFree,
                                                           numberOfEigenvalues=numberOfFrequencies + skippedModes)
    frequencies = np.sqrt(np.array(eigenvalues))[skippedModes:skippedModes + numberOfFrequencies] / omega0
    if returnModel:
        return frequencies, systemContainer, mbs, np.array(eigenvectors)[:, skippedModes:skippedModes + numberOfFrequencies]
    return frequencies


def Decimals(value):
    """Number of decimals of a value as the paper prints it.
    @param value: value of the paper, e.g. 1.365120
    @return: number of digits after the decimal point"""
    text = repr(value)
    return len(text.split('.')[1]) if '.' in text else 0


staticResults = [StaticCantilever(4, applyForce) for applyForce in (True, False)]
exu.Print(f'static cantilever, 4 x 4 elements: force w/w_exact = {staticResults[0]:.6f}, '
          f'moment w/w_exact = {staticResults[1]:.6f} (paper: 1.0)')

def FirstFrequencyError(frequency, boundaryCondition):
    """Relative error of the first dimensionless eigenfrequency against the analytic value."""
    return abs(frequency / analyticFirstEigenfrequency[boundaryCondition] - 1)


failedChecks = 0
def Check(condition, text):
    global failedChecks
    if not condition:
        failedChecks += 1
        exu.Print('ANCFThinPlateSchwabPlateTest: FAILED:', text)


if testIsActive:
    frequencies = [Eigenfrequencies(4, boundaryCondition, 3) for boundaryCondition in ('clamped', 'simplySupported')]
    exu.Print('4 x 4 elements, first eigenfrequencies CCCC', np.round(frequencies[0], 6), 'SSSS', np.round(frequencies[1], 6))
    testResult = sum(staticResults) + sum(np.sum(values) for values in frequencies) / 100.

    #the coarser mesh is farther from the exact first eigenfrequency of SSSS
    coarseFrequency = Eigenfrequencies(2, 'simplySupported', 1)[0]
    exu.Print(f'SSSS, first eigenfrequency: relative error 2 x 2 {FirstFrequencyError(coarseFrequency, "simplySupported"):.3e}, '
              f'4 x 4 {FirstFrequencyError(frequencies[1][0], "simplySupported"):.3e}')
    Check(FirstFrequencyError(coarseFrequency, 'simplySupported') > FirstFrequencyError(frequencies[1][0], 'simplySupported'),
          'SSSS: the error of 2 x 2 elements is larger than that of 4 x 4 elements')
    testResult += 1000 * failedChecks
else:
    #convergence study: ten eigenfrequencies of each plate on each mesh
    meshes = [2, 4, 8, 16, 20]
    frequencies = {}
    for numberOfElements in meshes:
        for boundaryCondition in paperEigenfrequencies:
            values, systemContainer, mbs, eigenvectors = Eigenfrequencies(numberOfElements, boundaryCondition, 10,
                                                                          returnModel=True)
            frequencies[(numberOfElements, boundaryCondition)] = values
            if numberOfElements == 16 and boundaryCondition == 'clamped':
                modeModel = (systemContainer, mbs, eigenvectors)

    #the free plate on the meshes of the paper, Table 4
    for numberOfElements, references in paperFreeFreeMeshes.items():
        deviation = np.max(np.abs(frequencies[(numberOfElements, 'freeFree')] - np.array(references)))
        exu.Print(f'freeFree, {numberOfElements} x {numberOfElements} elements: computed '
                  + ' '.join(f'{value:.4f}' for value in frequencies[(numberOfElements, 'freeFree')])
                  + f'\n    largest deviation from the paper (Table 4) {deviation:.1e}'
                  + (', equal in the four digits of the paper' if deviation < 1e-4 else ''))

    #the mesh 16 x 16 of the paper, Tables 6 to 8
    testResult = sum(staticResults)
    for boundaryCondition, references in paperEigenfrequencies.items():
        exu.Print(f'\n{boundaryCondition}, 16 x 16 elements:   computed   rounded as paper   paper   difference')
        for computed, reference in zip(frequencies[(16, boundaryCondition)], references):
            rounded = round(float(computed), Decimals(reference))
            difference = 'equal' if rounded == reference else f'{100. * (computed - reference) / reference:+.5f} %'
            exu.Print(f'  {computed:12.7f}  {rounded:12.{Decimals(reference)}f}  {reference:12.{Decimals(reference)}f}   {difference}')
        testResult += np.sum(frequencies[(16, boundaryCondition)]) / 100.

    #convergence of the first eigenfrequency
    exu.Print('\nfirst eigenfrequency against the analytic values ' + str(analyticFirstEigenfrequency))
    exu.Print(' mesh      FFFF   rel. error      SSSS   rel. error      CCCC   rel. error')
    errors = []                     #rows: number of elements, relative error of FFFF, SSSS, CCCC
    for numberOfElements in meshes:
        row = [numberOfElements**2]
        text = f'{numberOfElements:2d} x {numberOfElements:<2d}'
        for boundaryCondition in paperEigenfrequencies:
            frequency = frequencies[(numberOfElements, boundaryCondition)][0]
            row += [FirstFrequencyError(frequency, boundaryCondition)]
            text += f'  {frequency:8.6f}  {row[-1]:9.2e}'
        errors += [row]
        exu.Print(text)

    from exudyn.interactive import AnimateModes
    (systemContainer, mbs, eigenvectors) = modeModel
    mbs.PlotSensor(sensorNumbers=[np.array(errors)] * 3, components=[0, 1, 2], componentsX=[-1] * 3,
                   labels=['FFFF', 'SSSS', 'CCCC'], xLabel='number of elements',
                   yLabel='relative error of the first eigenfrequency', markerStyles=['o', 's', 'x'],
                   logScaleX=True, logScaleY=True, closeAll=True)

    #the eigenmodes of the clamped plate, 16 x 16 elements, the first shown at the start; the largest coordinate of
    #each mode scaled to the length
    systemContainer.visualizationSettings.nodes.show = False
    systemContainer.visualizationSettings.contour.outputVariable = exu.OutputVariableType.Displacement
    systemContainer.visualizationSettings.contour.outputVariableComponent = 2
    modes = eigenvectors * length / np.max(np.abs(eigenvectors), axis=0)
    AnimateModes(systemContainer, mbs, nodeNumber=None, systemEigenVectors=modes,
                 runOnStart=True, title='ANCF thin plate, CCCC, 16 x 16 elements')

exu.Print('solution of ANCFThinPlateSchwabPlateTest=', testResult)
exu.sys['testResult'] = testResult
