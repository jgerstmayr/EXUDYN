#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The history of the user material law MaterialSolidUser: numberOfHistoryVariables per integration point,
#           h0 of the start of the step and h as stored now, the update h1 returned after the stress, the output
#           HistoryLocal. A cantilever of TET4 (ObjectSolidFEM) under a tip load, dynamic: (1) J2 plasticity with
#           linear hardening, a radial return written as symbolic user law, against MaterialSolidBasic with
#           LawPlasticityJ2, also in two threads, and its history at the mesh nodes against StrainPlasticLocal and, all 7
#           variables of both laws, against the history of the elements;
#           (2) a Maxwell branch by a backward Euler step with the step size t - mbs.systemData.GetTime(StartOfStep),
#           against LawViscoelasticMaxwell; (3) the law without the data node and a result of the wrong size are
#           refused. The result is the number of failed checks plus the last coordinate of the plastic cantilever.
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

testIsActive = exu.sys.get('testIsActive', False) #run alone: the SolutionViewer of the plastic cantilever

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('materialSolidUserHistoryTest: FAILED: ' + message)
        failed += 1

E, nu, density = 2e5, 0.3, 1000.
lam = E*nu/((1 + nu)*(1 - 2*nu))
mu = E/(2*(1 + nu))
yieldStress, hardening = 300., 2e4
G, tau = 4e4, 0.02 #the Maxwell branch

def Hooke(E, lam, mu):
    """S = lambda tr(E) I + 2 mu E of the Voigt strain with engineering shear"""
    trace = E[0] + E[1] + E[2]
    return [lam*trace + 2*mu*E[i] if i < 3 else mu*E[i] for i in range(6)]

def UFplasticityJ2(mbs, t, itemNumber, X, E, E_t, h0, h, parameters):
    """the radial return of J2 plasticity with linear hardening, the history [plastic strain (6), alpha]"""
    lam, mu, sy, H = parameters[0], parameters[1], parameters[2], parameters[3]
    S = Hooke([E[i] - h0[i] for i in range(6)], lam, mu) #the trial stress
    pressure = (S[0] + S[1] + S[2])/3
    s = [S[i] - pressure if i < 3 else S[i] for i in range(6)]
    q = esym.sqrt(1.5*(s[0]**2 + s[1]**2 + s[2]**2 + 2*(s[3]**2 + s[4]**2 + s[5]**2)))
    yieldLimit = sy + H*h0[6]
    f = q - yieldLimit
    deltaGamma = f/(3*mu + H)
    factor = 1.5*deltaGamma/(q + 1e-300) #S = S_trial - 2 mu factor s
    plastic = f > 1e-10*yieldLimit
    stress = [esym.IfThenElse(plastic, S[i] - 2*mu*factor*s[i], S[i]) for i in range(6)]
    history = [esym.IfThenElse(plastic, h0[i] + factor*s[i]*(1 if i < 3 else 2), h0[i]) for i in range(6)]
    history += [esym.IfThenElse(plastic, h0[6] + deltaGamma, h0[6])]
    return stress + history

def UFmaxwell(mbs, t, itemNumber, X, E, E_t, h0, h, parameters):
    """St. Venant-Kirchhoff and a Maxwell branch, the viscous strain of the backward Euler step in the history"""
    lam, mu, G, tau = parameters[0], parameters[1], parameters[2], parameters[3]
    dt = t - mbs.systemData.GetTime(exu.ConfigurationType.StartOfStep)
    c = tau/(tau + dt)
    trace = E[0] + E[1] + E[2]
    deviator = [E[i] - trace/3 if i < 3 else E[i] for i in range(6)]
    a = [c*(deviator[i] - h0[i]) for i in range(6)]
    S = Hooke(E, lam, mu)
    return [S[i] + 2*G*a[i]*(1 if i < 3 else 0.5) for i in range(6)] + [deviator[i] - a[i] for i in range(6)]

SC = exu.SystemContainer()
mbs = SC.AddSystem()
plasticitySymbolic = CreateSymbolicUserFunction(mbs, UFplasticityJ2, 'stressUserFunction', itemTypeName='MaterialSolidUser')
maxwellSymbolic = CreateSymbolicUserFunction(mbs, UFmaxwell, 'stressUserFunction', itemTypeName='MaterialSolidUser')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the cantilever: a block 1 x 0.2 x 0.2 of TET4, clamped at x = 0, a tip load in -z, dynamic
force, h, steps = -40., 0.01, 10
def Cantilever(material, numberOfThreads=1):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    nMaterial = mbs.AddMaterial(material)
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[1, 0.2, 0.2], divisions=[8, 2, 2], elementType='Tet4')
    [oMesh, nodes] = CreateSolidFEM(mbs, fem, nMaterial, elementsPerTask=8)
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for i in fem.GetNodesInPlane([0, 0, 0], [1, 0, 0]):
        for k in range(3):
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[i], coordinate=k))]))
    tip = fem.GetNodesInPlane([1, 0, 0], [1, 0, 0])
    for i in tip:
        mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=nodes[i])), loadVector=[0, 0, force/len(tip)]))
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.solution.storeInternal = not testIsActive #for the SolutionViewer
    settings.timeIntegration.endTime = steps*h
    settings.timeIntegration.numberOfSteps = steps
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.newton.relativeTolerance = 1e-12
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    settings.parallel.numberOfThreads = numberOfThreads
    mbs.SolveDynamic(settings)
    q = np.array(mbs.systemData.GetODE2Coordinates())
    return q, SC, mbs, oMesh, fem.GetNodesInPlane([0, 0, 0], [1, 0, 0])

def Compare(name, q, qReference, tolerance):
    difference = np.max(np.abs(q - qReference))/np.max(np.abs(qReference))
    exu.Print(name + ': relative difference', difference)
    Check(difference < tolerance, name + ': ' + str(difference))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) J2 plasticity with linear hardening
damping = LawDampingRayleigh(alpha=1.)
qJ2, _, mbsJ2, oJ2, clamped = Cantilever(MaterialSolidBasic(density=density, youngsModulus=E, poissonsRatio=nu, damping=damping,
                                                             plasticity=LawPlasticityJ2(yieldStress=yieldStress, hardeningModulus=hardening)))
userJ2 = MaterialSolidUser(density=density, damping=damping, stressUserFunction=plasticitySymbolic,
                           userParameters=[lam, mu, yieldStress, hardening], numberOfHistoryVariables=7)
qUser, SCview, mbsView, oUser, _ = Cantilever(userJ2)
Compare('J2 plasticity, symbolic', qUser, qJ2, 1e-10)
lastCoordinate = qUser[-1]
qThreads, _, _, _, _ = Cantilever(userJ2, numberOfThreads=2)
Compare('J2 plasticity, symbolic in two threads', qThreads, qJ2, 1e-10)
plasticStrain = np.array([mbsJ2.GetObjectOutputSuperElement(oJ2, exu.OutputVariableType.StrainPlasticLocal, i) for i in clamped])
history = np.array([mbsView.GetObjectOutputSuperElement(oUser, exu.OutputVariableType.HistoryLocal, i) for i in clamped])
exu.Print('the largest plastic strain at the clamping', np.max(np.abs(plasticStrain)), ', the history of the user law', history.shape)
Check(np.max(np.abs(plasticStrain)) > 1e-4, 'the cantilever yields')
Compare('the history at the clamped nodes against StrainPlasticLocal', history[:, :6], plasticStrain, 1e-8)
#all 7 components of HistoryLocal, also the equivalent plastic strain alpha: the one point of a TET4 has the history of
#its element in the data node of the element, and a node the mean over its elements
for (name, mbsHistory, oHistory) in [('the user law', mbsView, oUser), ('LawPlasticityJ2', mbsJ2, oJ2)]:
    elementNodes = np.array(mbsHistory.GetObjectParameter(oHistory, 'elementNodes'))
    dataNodes = mbsHistory.GetObjectParameter(oHistory, 'dataNodeNumbers')
    nodeHistory = np.array([mbsHistory.GetObjectOutputSuperElement(oHistory, exu.OutputVariableType.HistoryLocal, i) for i in clamped])
    elementHistory = np.array([np.mean([mbsHistory.GetNodeOutput(dataNodes[e], exu.OutputVariableType.Coordinates)
                                        for e in range(len(elementNodes)) if i in elementNodes[e]], axis=0) for i in clamped])
    Check(nodeHistory.shape == (len(clamped), 7), name + ': 7 history variables at the nodes, ' + str(nodeHistory.shape))
    Check(np.max(np.abs(elementHistory[:, 6])) > 1e-4, name + ': alpha at the clamping')
    Compare(name + ': HistoryLocal at the clamped nodes against the history of their elements', nodeHistory, elementHistory, 1e-13)

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) a Maxwell branch, its step size from mbs.systemData.GetTime
qMaxwell, _, _, _, _ = Cantilever(MaterialSolidBasic(density=density, youngsModulus=E, poissonsRatio=nu, damping=damping,
                                                     viscoelasticity=LawViscoelasticMaxwell(shearModuli=[G], relaxationTimes=[tau])))
qUser, _, _, _, _ = Cantilever(MaterialSolidUser(density=density, damping=damping, stressUserFunction=maxwellSymbolic,
                                                 userParameters=[lam, mu, G, tau], numberOfHistoryVariables=6))
Compare('the Maxwell branch, symbolic', qUser, qMaxwell, 1e-10)

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) refused: a history without the data node, a result without the history
def UFnoHistory(mbs, t, itemNumber, X, E, E_t, h0, h, parameters):
    return Hooke(E, parameters[0], parameters[1])
noHistory = CreateSymbolicUserFunction(mbs, UFnoHistory, 'stressUserFunction', itemTypeName='MaterialSolidUser')
for (case, function, expected) in [('the data node', plasticitySymbolic, 'NodeGenericData'), ('the size of the result', noHistory, 'numberOfHistoryVariables')]:
    try:
        SC = exu.SystemContainer()
        mbs = SC.AddSystem()
        nMaterial = mbs.AddMaterial(MaterialSolidUser(density=density, stressUserFunction=function, userParameters=[lam, mu, yieldStress, hardening],
                                                      numberOfHistoryVariables=7))
        nodes = [mbs.AddNode(NodePoint(referenceCoordinates=p)) for p in [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]]]
        dataNode = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=7, initialCoordinates=[0]*7)) if case != 'the data node' else exu.InvalidIndex()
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

if not testIsActive: #the plastic cantilever, with the equivalent plastic strain alpha of the user law
    SCview.visualizationSettings.contour.outputVariable = exu.OutputVariableType.HistoryLocal
    SCview.visualizationSettings.contour.outputVariableComponent = 6
    mbsView.SolutionViewer()

exu.Print('materialSolidUserHistoryTest: failed checks:', failed)
result = failed + round(lastCoordinate, 8)
exu.Print('solution of materialSolidUserHistoryTest=', result)
exu.sys['testResult'] = result
