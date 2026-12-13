#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The analytic Jacobian of ObjectANCFThinPlate against a numerical Jacobian: 2 x 1 elements of a warped
#           plate with a thickness function, in a deformed and moving state, with the full and the reduced
#           integration, without damping, with Kelvin-Voigt damping of the membrane and the bending (also with
#           its own bending coefficient) and with mass-proportional damping. The derivative by the coordinates and
#           the one by the velocities are compared. The result is the number of comparisons that pass.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-03
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.shells import ShellMesh, SurfaceMap

import numpy as np
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform

testIsActive = exu.sys.get('testIsActive', False)


def Jacobian(integration, damping, numerical, velocity):
    """the ODE2 Jacobian of the plate in a deformed and moving state: by the coordinates, or by the velocities"""
    SC = exu.SystemContainer(); mbs = SC.AddSystem()
    plate = ShellMesh(vertices=[[0, 0, 0], [1, 0, 0], [1, 0.6, 0], [0, 0.6, 0]], numberOfElementsX=2, numberOfElementsY=1,
                      youngsModulus=1e7, poissonsRatio=0.3, density=1000, thickness=0.02,
                      thicknessFunction=lambda x, y: 0.02 + 0.004*x + 0.002*y*y,
                      surfaceMap=SurfaceMap.OutOfPlaneWarp(1, 0.6, amp=0.15),
                      stiffnessProportionalDamping=0.01 if damping != 'none' else 0,
                      massProportionalDamping=0.5 if damping == 'mass' else 0)
    plate.CreateANCFThinPlateElements(mbs, useReducedOrderIntegration=integration)
    if damping == 'bending':
        for element in plate.elementNumbers:
            mbs.SetObjectParameter(element, 'bendingStiffnessProportionalDamping', 0.003)
    mbs.Assemble()

    s = exu.SimulationSettings()
    s.solution.file.write = False
    s.timeIntegration.newton.numericalDifferentiation.doSystemWideDifferentiation = numerical
    s.timeIntegration.newton.numericalDifferentiation.relativeEpsilon = 1e-7
    s.linearSolver.solverType = exu.LinearSolverType.EXUdense
    solver = exu.MainSolverImplicitSecondOrder()
    solver.InitializeSolver(mbs, s)
    n = mbs.systemData.ODE2Size()
    i = np.arange(n)
    mbs.systemData.SetODE2Coordinates(0.05*cMath.sin(1.3*i), exu.ConfigurationType.Current)
    mbs.systemData.SetODE2Coordinates_t(cMath.cos(0.7*i), exu.ConfigurationType.Current)
    solver.ComputeJacobianODE2RHS(mbs, scalarFactor_ODE2=0 if velocity else 1, scalarFactor_ODE2_t=1 if velocity else 0,
                                  scalarFactor_ODE1=0)
    return np.array(solver.GetSystemJacobian())[:n, :n]


passed = 0
for integration in [0, 1]:
    for damping in ['none', 'KelvinVoigt', 'bending', 'mass']:
        for velocity in ([False, True] if damping != 'none' else [False]):
            JAnalytic = Jacobian(integration, damping, False, velocity)
            JNumerical = Jacobian(integration, damping, True, velocity)
            difference = cMath.norm(JAnalytic-JNumerical)/cMath.norm(JNumerical)
            exu.Print('integration', integration, ', damping', damping, ', velocities' if velocity else ', coordinates',
                      ': relative difference analytic - numerical Jacobian', difference)
            passed += difference < 1e-6

testResult = passed
exu.Print('solution of ANCFThinPlateJacobianTest=', testResult)
exu.sys['testResult'] = testResult
