#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  LinearSolverType.PardisoMKL (#3431) and the workers that sleep during a factorization (#3428). A chain of
#           mass points on springs (an ODE system) and a chain of rigid bodies on revolute joints (index 3) are solved
#           with EigenSparse as the reference. Where MKL is installed (exu.special.solver.PardisoInfo()), both are
#           solved with PardisoMKL and compared with the reference, and each setting of simulationSettings.linearSolver
#           that PARDISO reads is checked through what it changes in the statistics of the linear solver (#3633):
#           residualCheckPeriod (the checks), residualTolerance = 0 (the fallback to SparseLU, which gives the
#           reference), refinementSteps, pardiso.maximumFallbacks (one fallback per matrix up to it, then one for the rest
#           of the simulation, #3538), pardiso.fallback = False (an error instead), pardiso.parameters (an ordering
#           changes the nonzeros of the factors; an invalid index raises), the iterative refinement of PARDISO only after
#           perturbed pivots (#4003), numberOfThreads (the reference on 2 threads),
#           and a change of residualTolerance during the simulation, in a PreStepUserFunction. Without MKL, selecting
#           PardisoMKL raises a ValueError that says how to install it. In any case, the revolute chain is solved on 4
#           threads with the workers sleeping during each factorization (simulationSettings.parallel.
#           suspendWorkersDuringFactorization), which gives the reference. The test result is the same with and without
#           MKL. Run alone, it shows the revolute chain in the SolutionViewer.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-11
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import numpy as np
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform
testIsActive = exu.sys.get('testIsActive', False) #run alone: the renderer and the SolutionViewer

errors = 0 #the number of failed checks

def Check(condition, text):
    global errors
    if not condition:
        errors += 1
        exu.Print('pardisoSolverTest: FAILED:', text)

def Model(kind, n=10):
    """a chain of n mass points on springs ('springs') or of n rigid bodies on revolute joints ('revolute')"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    oGround = mbs.CreateGround()
    L = 0.5
    previous = oGround
    for i in range(n):
        if kind == 'springs':
            body = mbs.CreateMassPoint(referencePosition=[L*(i+1), 0, 0], mass=1, gravity=[0, -9.81, 0],
                                       graphicsDataList=[graphics.Sphere(radius=0.05, color=graphics.color.red)])
            mbs.CreateSpringDamper(itemNumbers=[previous, body], stiffness=1e4, damping=10)
        else:
            body = mbs.CreateRigidBody(referencePosition=[L*(i+0.5), 0, 0], inertia=InertiaCuboid(1000, [L, 0.05, 0.05]),
                                       gravity=[0, -9.81, 0],
                                       graphicsDataList=[graphics.Brick(size=[L, 0.05, 0.05], color=graphics.color.steelblue)])
            mbs.CreateRevoluteJoint(itemNumbers=[previous, body], position=[L*i, 0, 0], axis=[0, 0, 1],
                                    axisRadius=0.02, axisLength=0.08)
        previous = body
    sensor = mbs.AddSensor(SensorBody(bodyNumber=previous, storeInternal=True, outputVariableType=exu.OutputVariableType.Position))
    mbs.Assemble()
    return SC, mbs, sensor

def Solve(kind, solverType, numberOfThreads=1, show=False, Settings=None, preStep=None):
    """the position of the last body after 0.5 s, full Newton; Settings(simulationSettings) changes the settings,
    preStep(mbs, t, simulationSettings) is called before each step"""
    SC, mbs, sensor = Model(kind)
    simulationSettings = exu.SimulationSettings()
    simulationSettings.timeIntegration.numberOfSteps = 500
    simulationSettings.timeIntegration.endTime = 0.5
    simulationSettings.timeIntegration.newton.useModifiedNewton = False
    simulationSettings.timeIntegration.verboseMode = 0
    simulationSettings.linearSolver.solverType = solverType
    simulationSettings.parallel.numberOfThreads = numberOfThreads
    simulationSettings.solution.file.write = False
    simulationSettings.solution.storeInternal = show #for the SolutionViewer
    simulationSettings.solution.sensors.writePeriod = 0.5
    if Settings is not None:
        Settings(simulationSettings)
    if preStep is not None:
        mbs.SetPreStepUserFunction(lambda mbs, t: preStep(mbs, t, simulationSettings))
    mbs.SolveDynamic(simulationSettings)
    global linearSolverInfo
    linearSolverInfo = mbs.sys['dynamicSolver'].GetLinearSolverInfo() #the counters of the linear solver (#3542)
    if show:
        mbs.SolutionViewer()
    return np.array(mbs.GetSensorValues(sensor))

reference = {kind: Solve(kind, exu.LinearSolverType.EigenSparse) for kind in ['springs', 'revolute']}
Check(linearSolverInfo['factorizations'] > 0 and linearSolverInfo['sparseLUFactorizations'] == linearSolverInfo['factorizations']
      and linearSolverInfo['pardisoFactorizations'] == 0 and linearSolverInfo['solves'] >= linearSolverInfo['factorizations'],
      'GetLinearSolverInfo of EigenSparse')
exu.Print('pardisoSolverTest: reference positions', reference)

def Near(position, kind='revolute'):
    return cMath.norm(position - reference[kind]) < 1e-10

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#PARDISO where MKL is installed, the refusal otherwise
info = exu.special.solver.PardisoInfo()
exu.Print('pardisoSolverTest: PardisoInfo', info)
PARDISO = exu.LinearSolverType.PardisoMKL
if info['available']:
    for kind in ['springs', 'revolute']:
        position = Solve(kind, PARDISO)
        Check(Near(position, kind), kind + ': PardisoMKL against EigenSparse')
    factorizations = linearSolverInfo['pardisoFactorizations']
    Check(factorizations > 0 and linearSolverInfo['pardisoChecks'] == factorizations and linearSolverInfo['pardisoMatrixFallbacks'] == 0,
          'residualCheckPeriod = 1: every factorization checked')
    nonzerosDefault = linearSolverInfo['pardisoNonzerosInFactors']

    #residualCheckPeriod: 0 never, 2 every other factorization since the analysis
    Solve('revolute', PARDISO, Settings=lambda s: setattr(s.linearSolver, 'residualCheckPeriod', 0))
    Check(linearSolverInfo['pardisoChecks'] == 0, 'residualCheckPeriod = 0: no check')
    Solve('revolute', PARDISO, Settings=lambda s: setattr(s.linearSolver, 'residualCheckPeriod', 2))
    Check(0 < linearSolverInfo['pardisoChecks'] < factorizations, 'residualCheckPeriod = 2: fewer checks')

    #numberOfThreads of PARDISO: the same result
    Check(Near(Solve('revolute', PARDISO, Settings=lambda s: setattr(s.linearSolver, 'numberOfThreads', 2))),
          'numberOfThreads = 2 gives the reference')

    #residualTolerance = 0: every check fails, the fallback to SparseLU
    def Tolerance0(s, maximumFallbacks=None, refinementSteps=None):
        s.linearSolver.residualTolerance = 0.
        if maximumFallbacks is not None:
            s.linearSolver.pardiso.maximumFallbacks = maximumFallbacks
        if refinementSteps is not None:
            s.linearSolver.refinementSteps = refinementSteps
    position = Solve('revolute', PARDISO, Settings=Tolerance0)
    Check(linearSolverInfo['pardisoMatrixFallbacks'] > 0, 'the fallback is counted')
    Check(Near(position), 'the fallback gives the reference')
    for (maximumFallbacks, refinementSteps) in [(0, None), (3, None), (3, 1)]: #single matrices fall back, then the simulation stays with SparseLU (#3538)
        position = Solve('revolute', PARDISO, Settings=lambda s: Tolerance0(s, maximumFallbacks, refinementSteps))
        steps = 3 if refinementSteps is None else refinementSteps
        Check(linearSolverInfo['pardisoMatrixFallbacks'] == maximumFallbacks + 1 and linearSolverInfo['pardisoFallenBack'] == 1
              and linearSolverInfo['pardisoFactorizations'] == maximumFallbacks + 1
              and linearSolverInfo['pardisoRefinementSteps'] == steps*(maximumFallbacks + 1),
              'pardiso.maximumFallbacks ' + str(maximumFallbacks) + ', refinementSteps ' + str(steps))
        Check(Near(position), 'the single fallbacks give the reference')

    #a change during the simulation acts at once: residualTolerance = 0 from t = 0.25 on
    def PreStep(mbs, t, simulationSettings):
        if t > 0.25:
            simulationSettings.linearSolver.residualTolerance = 0.
        return True
    position = Solve('revolute', PARDISO, preStep=PreStep)
    Check(linearSolverInfo['pardisoMatrixFallbacks'] > 0 and linearSolverInfo['pardisoFactorizations'] > linearSolverInfo['pardisoMatrixFallbacks'],
          'residualTolerance changed during the simulation')
    Check(Near(position), 'the change during the simulation gives the reference')

    #pardiso.fallback = False: an error instead of the fallback
    def NoFallback(s):
        Tolerance0(s)
        s.linearSolver.pardiso.fallback = False
    try:
        Solve('revolute', PARDISO, Settings=NoFallback)
        Check(False, 'pardiso.fallback=False raises')
    except Exception as e:
        Check('pardiso.fallback is False' in str(e), 'the error names linearSolver.pardiso.fallback')

    #pardiso.parameters: iparm[1] = 2, the nested-dissection ordering of METIS, changes the factors; an invalid index raises
    position = Solve('revolute', PARDISO, Settings=lambda s: setattr(s.linearSolver.pardiso, 'parameters', {1: 2}))
    Check(Near(position) and linearSolverInfo['pardisoNonzerosInFactors'] != nonzerosDefault,
          'pardiso.parameters reach PARDISO')

    #the iterative refinement of PARDISO (iparm[7]): two steps in the solves of a factorization with perturbed pivots,
    #none otherwise (#4003); without the scaling and matching, iparm[10] = iparm[12] = 0, the revolute chain gets
    #perturbed pivots, and the default refines as iparm[7] = 2 does, while iparm[7] = 0 leaves larger residuals
    statistics = {}
    for (name, parameters) in [('default', {10: 0, 12: 0}), ('refine', {10: 0, 12: 0, 7: 2}), ('none', {10: 0, 12: 0, 7: 0})]:
        position = Solve('revolute', PARDISO, Settings=lambda s: setattr(s.linearSolver.pardiso, 'parameters', parameters))
        statistics[name] = linearSolverInfo
        Check(cMath.norm(position - reference['revolute']) < (1e-6 if name == 'none' else 1e-10), 'perturbed pivots, ' + name + ': the reference')
    Check(statistics['default']['pardisoPerturbedPivotsMax'] > 0, 'perturbed pivots without the scaling and matching')
    Check(statistics['default']['pardisoRefinementSteps'] == statistics['refine']['pardisoRefinementSteps']
          and statistics['default']['pardisoResidualMax'] < 1e-4, 'perturbed pivots: refined by PARDISO')
    Check(statistics['none']['pardisoResidualMax'] > 10*statistics['default']['pardisoResidualMax'],
          'perturbed pivots: no refinement by PARDISO with iparm[7] = 0')
    try:
        Solve('revolute', PARDISO, Settings=lambda s: setattr(s.linearSolver.pardiso, 'parameters', {64: 1}))
        Check(False, 'an invalid index of pardiso.parameters raises')
    except Exception as e:
        Check('linearSolver.pardiso.parameters' in str(e), 'the error names linearSolver.pardiso.parameters')
else:
    try:
        Solve('springs', PARDISO)
        Check(False, 'PardisoMKL without MKL raises')
    except ValueError as e:
        Check('pip install mkl' in str(e), 'the error says how to install MKL')
    Check(len(info['message']) > 0, 'PardisoInfo gives the reason')

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the workers sleep during each factorization
def SuspendWorkers(s):
    s.parallel.suspendWorkersDuringFactorization = True
    s.parallel.suspendWorkersMinimumSize = 0
position = Solve('revolute', exu.LinearSolverType.EigenSparse, numberOfThreads=4, Settings=SuspendWorkers)
Check(cMath.norm(position - reference['revolute']) < 1e-12, 'sleeping workers give the reference')

if not testIsActive:
    Solve('revolute', exu.LinearSolverType.PardisoMKL if info['available'] else exu.LinearSolverType.EigenSparse, show=True)

u = float(sum(reference['springs']) + sum(reference['revolute'])) + errors
exu.Print('pardisoSolverTest: failed checks:', errors)
exu.Print('solution of pardisoSolverTest=', u)
exu.sys['testResult'] = u
