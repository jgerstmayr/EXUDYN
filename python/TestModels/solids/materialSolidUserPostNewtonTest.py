#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The postNewtonUserFunction of the user material law MaterialSolidUser: a switch in the history of each
#           integration point, changed after a converged Newton solve, the step repeated by the discontinuous
#           iteration. A Prandtl element in 3D - an elastic spring in series with a friction slider of the von Mises
#           yield limit, with linear hardening -: the stress function takes the stick or slip state of the point from
#           its history h and computes the elastic (stick) or the radially returned (slip) stress, without a decision of
#           its own; the postNewtonUserFunction switches stick to slip where the trial stress exceeds the yield limit
#           and slip to stick where it unloads. A cantilever of TET4 (ObjectSolidFEM) under a cyclic tip load gives the
#           results of MaterialSolidBasic with LawPlasticityJ2, with a symbolic and with a Python postNewtonUserFunction;
#           switches in both directions happen; a postNewtonUserFunction without history and a result of the wrong
#           size are refused. The result is the number of failed checks plus the last coordinate of the cantilever.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-24
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
from exudyn.advancedUtilities import CreateSymbolicUserFunction
import numpy as np
from exudyn.FEM import FEMmodel
from exudyn.FEM.nonlinear import CreateSolidFEM
esym = exu.symbolic

testIsActive = exu.sys.get('testIsActive', False) #run alone: the SolutionViewer of the cantilever

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('materialSolidUserPostNewtonTest: FAILED: ' + message)
        failed += 1

E, nu, density = 2e5, 0.3, 1000.
lam = E*nu/((1 + nu)*(1 - 2*nu))
mu = E/(2*(1 + nu))
yieldStress, hardening = 300., 2e4
parameters = [lam, mu, yieldStress, hardening]
nHistory = 8 #the plastic strain (6), the equivalent plastic strain alpha, the switch: 0 stick, 1 slip

def Trial(E, h0, parameters, sqrt):
    """the trial stress of the elastic spring, its deviator, the von Mises stress q, the excess f over the yield limit and
    the factor of the radial return"""
    lam, mu, sy, H = parameters[0], parameters[1], parameters[2], parameters[3]
    e = [E[i] - h0[i] for i in range(6)]
    trace = e[0] + e[1] + e[2]
    S = [lam*trace + 2*mu*e[i] if i < 3 else mu*e[i] for i in range(6)]
    pressure = (S[0] + S[1] + S[2])/3
    s = [S[i] - pressure if i < 3 else S[i] for i in range(6)]
    q = sqrt(1.5*(s[0]**2 + s[1]**2 + s[2]**2 + 2*(s[3]**2 + s[4]**2 + s[5]**2)))
    f = q - (sy + H*h0[6])
    deltaGamma = f/(3*mu + H)
    return S, s, f, deltaGamma, 1.5*deltaGamma/(q + 1e-300)

def UFstress(mbs, t, itemNumber, X, E, E_t, h0, h, parameters):
    """stick: the elastic stress; slip: the radial return; the state from h, as the postNewtonUserFunction set it"""
    S, s, f, deltaGamma, factor = Trial(E, h0, parameters, esym.sqrt)
    mu = parameters[1]
    slip = h[7] > 0.5
    stress = [esym.IfThenElse(slip, S[i] - 2*mu*factor*s[i], S[i]) for i in range(6)]
    history = [esym.IfThenElse(slip, h0[i] + factor*s[i]*(1 if i < 3 else 2), h0[i]) for i in range(6)]
    history += [esym.IfThenElse(slip, h0[6] + deltaGamma, h0[6]), h[7]]
    return stress + history

def UFpostNewton(mbs, t, itemNumber, X, E, E_t, h0, h, parameters):
    """slip where the trial stress of the converged solve exceeds the yield limit, else stick; the error 1 where the
    state changes"""
    S, s, f, deltaGamma, factor = Trial(E, h0, parameters, esym.sqrt)
    slip = esym.IfThenElse(f > 1e-10*parameters[2], 1., 0.)
    return [esym.abs(slip - h[7]), -1] + [h[i] for i in range(7)] + [slip]

switches = {'stick to slip': 0, 'slip to stick': 0}
def PostNewtonPython(mbs, t, itemNumber, X, E, E_t, h0, h, parameters):
    """the same in Python, which counts the switches"""
    S, s, f, deltaGamma, factor = Trial(E, h0, parameters, np.sqrt)
    slip = 1. if f > 1e-10*parameters[2] else 0.
    if slip != h[7]:
        switches['stick to slip' if slip == 1. else 'slip to stick'] += 1
    return [abs(slip - h[7]), -1] + list(h[0:7]) + [slip]

SC = exu.SystemContainer()
mbs = SC.AddSystem()
stressSymbolic = CreateSymbolicUserFunction(mbs, UFstress, 'stressUserFunction', itemTypeName='MaterialSolidUser')
postNewtonSymbolic = CreateSymbolicUserFunction(mbs, UFpostNewton, 'postNewtonUserFunction', itemTypeName='MaterialSolidUser')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the cantilever: a block 1 x 0.2 x 0.2 of TET4, clamped at x = 0, a cyclic tip load in z, dynamic
force, h, steps, period = 60., 0.005, 60, 0.2
def Cantilever(material, numberOfThreads=1):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    nMaterial = mbs.AddMaterial(material)
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[1, 0.2, 0.2], divisions=[4, 1, 1], elementType='Tet4')
    [oMesh, nodes] = CreateSolidFEM(mbs, fem, nMaterial, elementsPerTask=8)
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for i in fem.GetNodesInPlane([0, 0, 0], [1, 0, 0]):
        for k in range(3):
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[i], coordinate=k))]))
    tip = fem.GetNodesInPlane([1, 0, 0], [1, 0, 0])
    def LoadCyclic(mbs, t, loadVector):
        return [0, 0, force/len(tip)*exu.cMath.sin(2*np.pi*t/period)]
    for i in tip:
        mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=nodes[i])), loadVector=[0, 0, 0],
                                    loadVectorUserFunction=LoadCyclic))
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.solution.storeInternal = not testIsActive #for the SolutionViewer
    settings.timeIntegration.endTime = steps*h
    settings.timeIntegration.numberOfSteps = steps
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.newton.relativeTolerance = 1e-12
    settings.timeIntegration.discontinuous.iterationTolerance = 0.5 #a switch has the error 1
    settings.timeIntegration.discontinuous.maxIterations = 20
    settings.timeIntegration.discontinuous.ignoreMaxIterations = False
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    settings.parallel.numberOfThreads = numberOfThreads
    mbs.SolveDynamic(settings)
    q = np.array(mbs.systemData.GetODE2Coordinates())
    return q, SC, mbs, oMesh

def Compare(name, q, qReference, tolerance):
    difference = np.max(np.abs(q - qReference))/np.max(np.abs(qReference))
    exu.Print(name + ': relative difference', difference)
    Check(difference < tolerance, name + ': ' + str(difference))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
damping = LawDampingRayleigh(alpha=1.)
qJ2, _, mbsJ2, oJ2 = Cantilever(MaterialSolidBasic(density=density, youngsModulus=E, poissonsRatio=nu, damping=damping,
                                                   plasticity=LawPlasticityJ2(yieldStress=yieldStress, hardeningModulus=hardening)))
prandtl = MaterialSolidUser(density=density, damping=damping, stressUserFunction=stressSymbolic, postNewtonUserFunction=postNewtonSymbolic,
                            userParameters=parameters, numberOfHistoryVariables=nHistory)
qUser, SCview, mbsView, oUser = Cantilever(prandtl)
Compare('Prandtl element, symbolic postNewtonUserFunction', qUser, qJ2, 1e-10)
lastCoordinate = qUser[-1]
qThreads, _, _, _ = Cantilever(prandtl, numberOfThreads=2)
Compare('Prandtl element, the stress in two threads', qThreads, qJ2, 1e-10)
prandtl.postNewtonUserFunction = PostNewtonPython
qPython, _, _, _ = Cantilever(prandtl)
Compare('Prandtl element, Python postNewtonUserFunction', qPython, qJ2, 1e-10)
exu.Print('the switches of the points:', switches)
Check(switches['stick to slip'] > 0 and switches['slip to stick'] > 0, 'switches in both directions: ' + str(switches))
plasticStrain = np.array([mbsJ2.GetObjectOutputSuperElement(oJ2, exu.OutputVariableType.StrainPlasticLocal, i) for i in range(6)])
Check(np.max(np.abs(plasticStrain)) > 1e-4, 'the cantilever yields')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#refused: a postNewtonUserFunction without history, a result of the wrong size
def UFnoHistory(mbs, t, itemNumber, X, E, E_t, h0, h, parameters):
    return UFstress(mbs, t, itemNumber, X, E, E_t, [0]*8, [0]*8, parameters)[0:6]
def UFwrongSize(mbs, t, itemNumber, X, E, E_t, h0, h, parameters):
    return [0, -1] + [h[i] for i in range(8)] + [0]
for (case, stress, postNewton, nH, expected) in [
        ('no history', CreateSymbolicUserFunction(mbs, UFnoHistory, 'stressUserFunction', itemTypeName='MaterialSolidUser'),
         postNewtonSymbolic, 0, 'numberOfHistoryVariables > 0'),
        ('the size of the result', stressSymbolic,
         CreateSymbolicUserFunction(mbs, UFwrongSize, 'postNewtonUserFunction', itemTypeName='MaterialSolidUser'), nHistory, 'returned a vector of size 11')]:
    try:
        SC = exu.SystemContainer()
        mbs = SC.AddSystem()
        nMaterial = mbs.AddMaterial(MaterialSolidUser(density=density, stressUserFunction=stress, postNewtonUserFunction=postNewton,
                                                      userParameters=parameters, numberOfHistoryVariables=nH))
        nodes = [mbs.AddNode(NodePoint(referenceCoordinates=p)) for p in [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]]]
        dataNode = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=nH, initialCoordinates=[0]*nH)) if nH else exu.InvalidIndex()
        mbs.AddObject(ObjectSolidTetrahedron(nodeNumbers=nodes, materialNumber=nMaterial, dataNodeNumber=dataNode))
        mbs.Assemble()
        settings = exu.SimulationSettings()
        settings.timeIntegration.numberOfSteps = 1
        settings.timeIntegration.endTime = 0.01
        settings.timeIntegration.verboseMode = 0
        settings.solution.file.write = False
        mbs.SolveDynamic(settings)
        Check(False, case + ' is refused')
    except Exception as e:
        Check(expected in str(e), 'the error of ' + case + ': ' + str(e)[:300])

if not testIsActive: #the cantilever after the load cycle, the equivalent plastic strain alpha of the Prandtl elements
    SCview.visualizationSettings.contour.outputVariable = exu.OutputVariableType.HistoryLocal
    SCview.visualizationSettings.contour.outputVariableComponent = 6
    mbsView.SolutionViewer()

exu.Print('materialSolidUserPostNewtonTest: failed checks:', failed)
result = failed + round(lastCoordinate, 8)
exu.Print('solution of materialSolidUserPostNewtonTest=', result)
exu.sys['testResult'] = result
