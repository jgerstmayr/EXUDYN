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
#           4 x 4 mesh; as example: the eigenfrequencies on the 16 x 16 mesh of the paper, compared with the paper
#           values rounded to the digits the paper gives.
#
# Author:   Michael Pieber (test cases extracted from pytest.py of Johannes Gerstmayr)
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


def Eigenfrequencies(numberOfElements, boundaryCondition, numberOfFrequencies):
    """Dimensionless eigenfrequencies Omega = omega/omega0 of the plate.
    @param numberOfElements: number of elements along each side
    @param boundaryCondition: 'freeFree', 'simplySupported' (SphericalJoint at the boundary nodes) or 'clamped'
        (GenericJoint at the boundary nodes)
    @param numberOfFrequencies: number of eigenfrequencies; the rigid body modes of the free plate are left out
    @return: numpy array of the first numberOfFrequencies dimensionless eigenfrequencies"""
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
    eigenvalues, unusedEigenvectors = mbs.ComputeODE2Eigenvalues(useSparseSolver=isFreeFree,
                                                                 numberOfEigenvalues=numberOfFrequencies + skippedModes)
    return np.sqrt(np.array(eigenvalues))[skippedModes:skippedModes + numberOfFrequencies] / omega0


def Decimals(value):
    """Number of decimals of a value as the paper prints it.
    @param value: value of the paper, e.g. 1.365120
    @return: number of digits after the decimal point"""
    text = repr(value)
    return len(text.split('.')[1]) if '.' in text else 0


staticResults = [StaticCantilever(4, applyForce) for applyForce in (True, False)]
exu.Print(f'static cantilever, 4 x 4 elements: force w/w_exact = {staticResults[0]:.6f}, '
          f'moment w/w_exact = {staticResults[1]:.6f} (paper: 1.0)')

if testIsActive:
    frequencies = [Eigenfrequencies(4, boundaryCondition, 3) for boundaryCondition in ('clamped', 'simplySupported')]
    exu.Print('4 x 4 elements, first eigenfrequencies CCCC', np.round(frequencies[0], 6), 'SSSS', np.round(frequencies[1], 6))
    testResult = sum(staticResults) + sum(np.sum(values) for values in frequencies) / 100.
else:
    testResult = sum(staticResults)
    for boundaryCondition, references in paperEigenfrequencies.items():
        frequencies = Eigenfrequencies(16, boundaryCondition, len(references))
        exu.Print(f'\n{boundaryCondition}, 16 x 16 elements:   computed   rounded as paper   paper   difference')
        for computed, reference in zip(frequencies, references):
            rounded = round(float(computed), Decimals(reference))
            difference = 'equal' if rounded == reference else f'{100. * (computed - reference) / reference:+.5f} %'
            exu.Print(f'  {computed:12.7f}  {rounded:12.{Decimals(reference)}f}  {reference:12.{Decimals(reference)}f}   {difference}')
        testResult += np.sum(frequencies) / 100.

exu.Print('solution of ANCFThinPlateSchwabPlateTest=', testResult)
exu.sys['testResult'] = testResult
