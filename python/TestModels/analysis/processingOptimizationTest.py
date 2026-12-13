#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The optimization functions of exudyn.processing, Minimize (scipy.optimize.minimize) and
#           GeneticOptimization, on problems with a known optimum: (A) the function (a-1.2)^2 + 4*(b-0.4)^2,
#           without and with a bound that excludes the optimum (by scipy and by clamping), and as a list of residuals for GeneticOptimization,
#           whose value is the norm of the list; (B) the stiffness and the damping of a mass-spring-damper
#           identified from a reference solution computed with the known values. Checked are the found parameters,
#           the returned [optimumParameter, optimumValue, parameterList, valueList], the number of evaluations,
#           computationIndex and functionData passed to the objective, and that randomizerInitialization makes
#           GeneticOptimization reproducible. The result is the number of checks that pass plus the optimum of
#           the genetic optimization in (A), reproducible with the seed, and the final displacement of the
#           reference solution.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-30
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.itemInterface import NodePoint, NodePointGround, MassPoint, MarkerNodeCoordinate, \
                                 CoordinateSpringDamper, LoadCoordinate, SensorNode
from exudyn.processing import Minimize, GeneticOptimization
import numpy as np
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform

testIsActive = exu.sys.get('testIsActive', False)

checks = []

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(A) a function with the minimum 0 at a=1.2, b=0.4
def Objective(p):
    return (p['a']-1.2)**2 + 4*(p['b']-0.4)**2

#(A1) Minimize, Nelder-Mead from the center of the ranges
[pOpt, vOpt, pList, vList] = Minimize(Objective, parameters={'a':(0, 2), 'b':(0, 1)}, showProgress=False)
errors = [abs(pOpt['a']-1.2), abs(pOpt['b']-0.4)]
exu.Print('(A1) Minimize: errors of a, b', errors, ', optimum value', vOpt, ', iterations', len(vList))
checks += [errors[0] < 1e-3, errors[1] < 1e-3, vOpt < 1e-6,
           list(pOpt.keys()) == ['a', 'b'] and list(pList.keys()) == ['a', 'b'],
           len(pList['a']) == len(pList['b']) == len(vList) > 1, #one entry per iteration, the last is the optimum
           abs(vList[-1] - vOpt) < 1e-14 and pList['a'][-1] == pOpt['a']]

#(A2) the range of a excludes the optimum: L-BFGS-B with the ranges as bounds of scipy finds the optimum on the bound
[pOpt, vOpt, pList, vList] = Minimize(Objective, parameters={'a':(0, 1), 'b':(0, 1)}, method='L-BFGS-B',
                                      useScipyBounds=True, showProgress=False)
errors = [abs(pOpt['a']-1.), abs(pOpt['b']-0.4), abs(vOpt-0.04)]
exu.Print('(A2) Minimize with bounds: errors of a, b, optimum value', errors)
checks += [errors[0] < 1e-8, errors[1] < 1e-4, errors[2] < 1e-8]

#(A2b) the same with Nelder-Mead and enforceBounds: the parameters are clamped, also in the returned optimum
[pOpt, vOpt, pList, vList] = Minimize(Objective, parameters={'a':(0, 1), 'b':(0, 1)}, showProgress=False)
errors = [abs(pOpt['a']-1.), abs(pOpt['b']-0.4), abs(vOpt-0.04)]
exu.Print('(A2b) Minimize with enforceBounds: errors of a, b, optimum value', errors)
checks += [errors[0] == 0, errors[1] < 1e-3, errors[2] < 1e-6, max(pList['a']) <= 1, abs(vList[-1] - vOpt) < 1e-14]

#(A2c) without stored function values the progress is shown without the loss
[pOpt, vOpt, pList, vList] = Minimize(Objective, parameters={'a':(0, 2), 'b':(0, 1)}, storeFunctionValues=False,
                                      showProgress=True, options={'maxiter':2})
checks += [vList == [] and len(pList['a']) > 0]

#(A3) GeneticOptimization: the objective returns a list, the optimum value is its norm;
#     computationIndex and functionData reach the objective
populationSize = 20
numberOfGenerations = 20
received = {'computationIndex':set(), 'functionData':[]}
def ObjectiveList(p):
    received['computationIndex'].add(p['computationIndex'])
    received['functionData'] += [p['functionData']['target'] == (1.2, 0.4)]
    (a0, b0) = p['functionData']['target']
    return [p['a']-a0, 2*(p['b']-b0)]

def RunGenetic(): #same seed, same results
    return GeneticOptimization(ObjectiveList, parameters={'a':(0, 2), 'b':(0, 1)},
                               populationSize=populationSize, numberOfGenerations=numberOfGenerations,
                               addComputationIndex=True, parameterFunctionData={'target':(1.2, 0.4)},
                               randomizerInitialization=1, distanceFactor=0, showProgress=False) #one minimum: no distance between the survivors

[pOpt, vOpt, pList, vList] = RunGenetic()
[pOpt2, vOpt2, pList2, vList2] = RunGenetic()
errors = [abs(pOpt['a']-1.2), abs(pOpt['b']-0.4)]
exu.Print('(A3) GeneticOptimization: errors of a, b', errors, ', optimum value', vOpt)
checks += [errors[0] < 5e-3, errors[1] < 5e-3,
           abs(vOpt - cMath.sqrt(Objective(pOpt))) < 1e-14,           #the norm of the returned list
           list(pOpt.keys()) == ['a', 'b'] and list(pList.keys()) == ['a', 'b'],
           len(vList) == len(pList['a']) == populationSize*numberOfGenerations, #the surviving individuals are not computed again
           abs(min(cMath.norm(v) for v in vList) - vOpt) < 1e-15,  #the best of all evaluations
           received['computationIndex'] == set(range(populationSize)) and all(received['functionData']),
           pOpt == pOpt2 and vOpt == vOpt2 and np.array_equal(pList['a'], pList2['a'])]
geneticResult = pOpt['a'] + pOpt['b'] + vOpt   #reproducible with the seed: Python arithmetic and numpy's RandomState

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(B) identify stiffness and damping of a mass-spring-damper from a reference solution
stiffnessRef = 4000.
dampingRef = 8.
def SimulateDisplacement(stiffness, damping):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    nGround = mbs.AddNode(NodePointGround())
    nMass = mbs.AddNode(NodePoint(referenceCoordinates=[0.5, 0, 0], initialCoordinates=[0.01, 0, 0]))
    mbs.AddObject(MassPoint(mass=1.6, nodeNumber=nMass))
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0))
    mMass = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nMass, coordinate=0))
    mbs.AddObject(CoordinateSpringDamper(markerNumbers=[mGround, mMass], stiffness=stiffness, damping=damping))
    mbs.AddLoad(LoadCoordinate(markerNumber=mMass, load=80))
    sDisplacement = mbs.AddSensor(SensorNode(nodeNumber=nMass, storeInternal=True,
                                             outputVariableType=exu.OutputVariableType.Displacement))
    mbs.Assemble()

    simulationSettings = exu.SimulationSettings()
    simulationSettings.solution.file.write = False     #the sensor stores its values internally
    simulationSettings.timeIntegration.numberOfSteps = 100
    simulationSettings.timeIntegration.endTime = 0.5
    simulationSettings.timeIntegration.verboseMode = 0
    mbs.SolveDynamic(simulationSettings)
    return mbs.GetSensorStoredData(sDisplacement)[:, 0:2]

reference = SimulateDisplacement(stiffnessRef, dampingRef)
def ObjectiveModel(p): #root mean square of the difference to the reference
    difference = SimulateDisplacement(p['stiffness'], p['damping'])[:, 1] - reference[:, 1]
    return float(np.sqrt(np.dot(difference, difference)/len(difference)))

modelParameters = {'stiffness':(1000, 10000), 'damping':(1, 20)}
#(B1) Minimize, Nelder-Mead from an initial guess
[pOpt, vOpt, pList, vList] = Minimize(ObjectiveModel, parameters=modelParameters, initialGuess=[3000, 5],
                                      options={'xatol':1e-4, 'fatol':1e-12}, showProgress=False)
errors = [abs(pOpt['stiffness']/stiffnessRef-1), abs(pOpt['damping']/dampingRef-1)]
exu.Print('(B1) Minimize: relative errors of stiffness, damping', errors, ', optimum value', vOpt)
checks += [errors[0] < 1e-4, errors[1] < 1e-3]

#(B2) GeneticOptimization
[pOptG, vOptG, pListG, vListG] = GeneticOptimization(ObjectiveModel, parameters=modelParameters,
                                                     populationSize=populationSize, numberOfGenerations=numberOfGenerations,
                                                     randomizerInitialization=2, distanceFactor=0, showProgress=False)
errors = [abs(pOptG['stiffness']/stiffnessRef-1), abs(pOptG['damping']/dampingRef-1)]
exu.Print('(B2) GeneticOptimization: relative errors of stiffness, damping', errors, ', optimum value', vOptG)
checks += [errors[0] < 1e-3, errors[1] < 1e-2]

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
u = sum(checks) + geneticResult + reference[-1, 1]
exu.Print('checks:', checks)
exu.Print('solution of processingOptimizationTest=', u)
exu.sys['testResult'] = u

if not testIsActive:
    import matplotlib.pyplot as plt
    from exudyn.processing import PlotOptimizationResults2D
    PlotOptimizationResults2D(pListG, vListG, yLogScale=True)
    plt.figure()
    for (label, data) in [('reference', reference),
                          ('Minimize', SimulateDisplacement(pOpt['stiffness'], pOpt['damping'])),
                          ('GeneticOptimization', SimulateDisplacement(pOptG['stiffness'], pOptG['damping']))]:
        plt.plot(data[:, 0], data[:, 1], label=label)
    plt.xlabel('time (s)')
    plt.ylabel('displacement (m)')
    plt.legend()
    plt.show()
