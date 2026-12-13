#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The residual on several threads (#3494): with parallel.numberOfThreads > 1, the objects, the loads, the
#           reaction forces of the constraints and the algebraic equations of a residual run in one parallel region.
#           Chains of 30 bricks under gravity, each solved with 1 and with 4 threads, which agree:
#           on revolute joints with Euler parameters (algebraic equations of joints and nodes) by GeneralizedAlpha,
#           on rigid body spring-dampers with Euler parameters by the static solver, and on rigid body spring-dampers
#           with rotation vectors by RK44. Without load balancing, the threads sum in the same order in every run.
#           The result is the sum of the vertical positions of the last brick. Run alone, it shows the chain on joints
#           in the SolutionViewer.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-13
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import numpy as np
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform
testIsActive = exu.sys.get('testIsActive', False) #run alone: the SolutionViewer

errors = 0 #the number of failed checks

def Check(condition, text):
    global errors
    if not condition:
        errors += 1
        exu.Print('parallelResidualTest: FAILED:', text)

def Solve(case, numberOfThreads, show=False):
    """a chain of 30 bricks of 0.4 m from the ground under gravity; case 'joints': revolute joints, Euler parameters,
    GeneralizedAlpha; 'static': rigid body spring-dampers, Euler parameters, static solver; 'explicit': rigid body
    spring-dampers, rotation vectors, RK44; returns all coordinates at the end"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    (L, w) = (0.4, 0.04)
    inertia = InertiaCuboid(density=1000, sideLengths=[L, w, w])
    stiffness = np.diag([1e5, 1e5, 1e5] + ([1e4]*3 if case == 'static' else [1e2]*3)) #static: a small deflection
    nodeType = exu.NodeType.RotationRotationVector if case == 'explicit' else exu.NodeType.RotationEulerParameters
    previous = mbs.CreateGround()
    for i in range(30):
        body = mbs.CreateRigidBody(inertia=inertia, referencePosition=[L*(i + 0.5), 0, 0], gravity=[0, -9.81, 0], nodeType=nodeType,
                                   graphicsDataList=[graphics.Brick(size=[L, w, w], color=graphics.colorList[i % 10])])
        if case == 'joints':
            mbs.CreateRevoluteJoint(itemNumbers=[previous, body], position=[L*i, 0, 0], axis=[0, 0, 1])
        else:
            mbs.CreateRigidBodySpringDamper(itemNumbers=[previous, body], localPosition0=[L*i, 0, 0] if i == 0 else [0.5*L, 0, 0],
                                            localPosition1=[-0.5*L, 0, 0], stiffness=stiffness, damping=0.01*stiffness)
        previous = body
    mbs.Assemble()

    simulationSettings = exu.SimulationSettings()
    simulationSettings.timeIntegration.numberOfSteps = 500 if case == 'explicit' else 50 #RK44: the torsion of the thin bricks is stiff
    simulationSettings.timeIntegration.endTime = 0.05
    simulationSettings.timeIntegration.verboseMode = 0
    simulationSettings.staticSolver.verboseMode = 0
    simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    simulationSettings.parallel.numberOfThreads = numberOfThreads
    simulationSettings.parallel.useLoadBalancing = False #the same order of summation in every run; with load balancing,
                                                         #the order changes and with it the iterations of Newton
    simulationSettings.solution.file.write = False
    simulationSettings.solution.storeInternal = show #for the SolutionViewer
    if case == 'joints':
        mbs.SolveDynamic(simulationSettings)
    elif case == 'static':
        mbs.SolveStatic(simulationSettings)
    else:
        mbs.SolveDynamic(simulationSettings, solverType=exu.DynamicSolverType.RK44)
    if show:
        mbs.SolutionViewer()
    coordinates = np.array(list(mbs.systemData.GetODE2Coordinates()) + list(mbs.systemData.GetAECoordinates()))
    return (coordinates, mbs.GetNodeOutput(mbs.systemData.NumberOfNodes() - 1, exu.OutputVariableType.Position)[1])

u = 0
for case in ['joints', 'static', 'explicit']:
    (reference, tipY) = Solve(case, 1)
    exu.Print('parallelResidualTest:', case, 'vertical position of the last brick:', tipY)
    u += tipY
    difference = cMath.norm(Solve(case, 4)[0] - reference)
    exu.Print('parallelResidualTest:', case, 'difference of 4 threads to 1 thread:', difference)
    Check(difference < 1e-12 * (1 + cMath.norm(reference)), case + ': 4 threads agree with 1 thread')

if not testIsActive:
    Solve('joints', 4, show=True)

u = float(u) + errors
exu.Print('parallelResidualTest: failed checks:', errors)
exu.Print('solution of parallelResidualTest=', u)
exu.sys['testResult'] = u
