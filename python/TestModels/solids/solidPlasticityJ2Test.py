#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  J2 plasticity of ObjectSolidTetrahedron (#3545): MaterialSolidBasic with LawPlasticityJ2 (yield stress,
#           linear isotropic hardening), the history of the integration points in a NodeGenericData of each element.
#           (1) The material item carries the group plasticity. (2) A unit cube of six TET4 in uniaxial stress,
#           linearKinematics, loaded by a prescribed displacement in static steps and unloaded: the stress, the
#           reaction force on the loaded face, against the analytic curve - E up to the yield stress, then the slope
#           E H / (E + H), unloading with E. (3) The same with the geometrically nonlinear element, close to it at the
#           small strain. (4) The analytic Jacobian at a plastic state against numericalJacobian=True. (5) Without
#           data node, the element is refused. (6) The cube stretched into the plastic range and released in one
#           static step: one Newton step, the permanent strain of the analytic curve (#3570). (7) StrainPlasticLocal
#           after the release, the isochoric plastic strain of uniaxial stress (#3575). The result is the number of
#           failed checks plus the final stress.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-17
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import numpy as np
from itertools import permutations

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('solidPlasticityJ2Test: FAILED: ' + message)
        failed += 1

E, nu, density = 1000., 0.3, 100.
yieldStress, H = 10., 100.
Et = E*H/(E + H) #the uniaxial tangent after yielding

def Material(withPlasticity=True):
    return MaterialSolidBasic(density=density, youngsModulus=E, poissonsRatio=nu,
                              plasticity=LawPlasticityJ2(yieldStress=yieldStress if withPlasticity else 0., hardeningModulus=H))

def Cube(mbs, materialNumber, withDataNode=True, initialHistory=None, initial=None, **parameters):
    """the unit cube of six TET4, each with its data node of 1 x 7 history values"""
    points = [np.array([i % 2, (i//2) % 2, i//4], dtype=float) for i in range(8)]
    nodes = {}
    def Node(p):
        key = tuple(np.round(p, 12))
        if key not in nodes:
            nodes[key] = mbs.AddNode(NodePoint(referenceCoordinates=list(p),
                                               initialCoordinates=[0, 0, 0] if initial is None else list(initial(p))))
        return nodes[key]
    elements = []
    for (a, b, c) in permutations([0, 1, 2]):
        corners = [0, 2**a, 2**a + 2**b, 7]
        X = np.array([points[i] for i in corners])
        if np.linalg.det((X[1:] - X[0]).T) < 0:
            corners[1], corners[2] = corners[2], corners[1]
        nodeNumbers = [Node(points[i]) for i in corners]
        dataNode = exu.InvalidIndex()
        if withDataNode:
            dataNode = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=7,
                                                   initialCoordinates=[0]*7 if initialHistory is None else initialHistory))
        elements.append(mbs.AddObject(ObjectSolidTetrahedron(nodeNumbers=nodeNumbers, materialNumber=materialNumber,
                                                             dataNodeNumber=dataNode, **parameters)))
    return (elements, nodes)

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) the material item with the group plasticity
SC = exu.SystemContainer()
mbs = SC.AddSystem()
m = mbs.AddMaterial(Material())
d = mbs.GetMaterial(m)
Check(d['plasticity']['lawType'] == 'PlasticityJ2' and d['plasticity']['yieldStress'] == yieldStress
      and d['plasticity']['hardeningModulus'] == H, 'the group plasticity of the material: ' + str(d['plasticity']))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2), (3) uniaxial stress, loading and unloading by a prescribed displacement of the face x = 1
def Uniaxial(linearKinematics, strains, show=False):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    (elements, nodes) = Cube(mbs, mbs.AddMaterial(Material()), linearKinematics=linearKinematics)
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    loaded = []
    for (p, n) in nodes.items():
        for k in range(3): #symmetry: x = 0, y = 0, z = 0 fixed in their normal direction
            if p[k] == 0:
                mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=n, coordinate=k))]))
        if p[0] == 1: #the face x = 1, pulled
            loaded.append(mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=n, coordinate=0))])))
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.solution.storeInternal = show #run alone: the load path in the SolutionViewer
    settings.staticSolver.verboseMode = 0
    settings.linearSolver.solverType = exu.LinearSolverType.EXUdense
    stresses = []
    for (i, strain) in enumerate(strains):
        settings.solution.file.append = (i > 0)
        for c in loaded:
            mbs.SetObjectParameter(c, 'offset', strain)
        mbs.SolveStatic(settings)
        mbs.systemData.SetSystemState(mbs.systemData.GetSystemState(exu.ConfigurationType.Current), exu.ConfigurationType.Initial)
        stresses.append(-sum(mbs.GetObjectOutput(c, exu.OutputVariableType.Force) for c in loaded)) #Force acts on the ground (marker 0); the face has area 1
    if show: #the cube along the path of strains, the stress xx as contour colors
        SC.visualizationSettings.contour.outputVariable = exu.OutputVariableType.StressLocal
        SC.visualizationSettings.contour.outputVariableComponent = 0
        SC.visualizationSettings.bodies.deformationScaleFactor = 10
        SC.visualizationSettings.nodes.show = False
        mbs.SolutionViewer()
    return stresses

def Analytic(strains):
    """the uniaxial stress of linear isotropic hardening, along the strain path"""
    stress, plastic, alpha, result = 0., 0., 0., []
    for eps in strains:
        trial = E*(eps - plastic)
        f = abs(trial) - (yieldStress + H*alpha)
        if f > 0:
            dgamma = f/(E + H)
            plastic += dgamma*np.sign(trial)
            alpha += dgamma
            trial = E*(eps - plastic)
        result.append(trial)
    return result

path = [0.004, 0.008, 0.012, 0.02, 0.03, 0.025, 0.02]
analytic = Analytic(path)
for linearKinematics in [True, False]:
    stresses = Uniaxial(linearKinematics, path)
    error = max(abs(s - a) for (s, a) in zip(stresses, analytic))
    exu.Print('uniaxial, linearKinematics', linearKinematics, ': stresses', np.round(stresses, 4), ', analytic', np.round(analytic, 4))
    tolerance = 1e-8 if linearKinematics else 0.06*yieldStress #the Green-Lagrange strain differs from the small strain
    Check(error < tolerance, 'uniaxial stress, linearKinematics ' + str(linearKinematics) + ': ' + str(error))
    if linearKinematics:
        finalStress = stresses[-1]

if not testIsActive:
    Uniaxial(True, path, show=True)

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(4) the analytic Jacobian at a plastic state against the numerical one
def Deformed(p):
    return np.array([0.02*p[0] + 0.004*p[1], -0.006*p[1], 0.003*p[2] + 0.002*p[0]])

def Jacobian(numericalJacobian):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    Cube(mbs, mbs.AddMaterial(Material()), initialHistory=[0.001, -0.0005, -0.0005, 0, 0, 0.0002, 0.001], initial=Deformed,
         numericalJacobian=numericalJacobian)
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.linearSolver.solverType = exu.LinearSolverType.EXUdense
    solver = exu.MainSolverImplicitSecondOrder()
    solver.InitializeSolver(mbs, settings)
    n = mbs.systemData.ODE2Size()
    solver.ComputeJacobianODE2RHS(mbs, scalarFactor_ODE2=1, scalarFactor_ODE2_t=0, scalarFactor_ODE1=0)
    return np.array(solver.GetSystemJacobian())[:n, :n]

analyticJacobian = Jacobian(False)
numericalJacobian = Jacobian(True)
difference = np.max(np.abs(analyticJacobian - numericalJacobian))/np.max(np.abs(numericalJacobian))
Check(difference < 1e-6, 'the consistent tangent against the numerical Jacobian: ' + str(difference))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(5) plasticity without the data node is refused
try:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    Cube(mbs, mbs.AddMaterial(Material()), withDataNode=False)
    mbs.Assemble()
    Check(False, 'plasticity without dataNodeNumber raises')
except Exception as e:
    Check('dataNodeNumber' in str(e), 'the error names dataNodeNumber: ' + str(e)[:200])

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(6) the release in one static step (#3570): the cube stretched into the plastic range, then the loaded face set free;
#the points on the yield surface start the step with the elastic tangent, exact for the elastic unloading of
#linearKinematics, so that Newton needs one step
SC = exu.SystemContainer()
mbs = SC.AddSystem()
(elements, nodes) = Cube(mbs, mbs.AddMaterial(Material()), linearKinematics=True)
mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
loaded = []
for (p, n) in nodes.items():
    for k in range(3):
        if p[k] == 0:
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=n, coordinate=k))]))
    if p[0] == 1:
        loaded.append(mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=n, coordinate=0))],
                                                         offset=0.03)))
mbs.Assemble()
settings = exu.SimulationSettings()
settings.linearSolver.solverType = exu.LinearSolverType.EXUdense
settings.staticSolver.adaptiveStep = False
settings.staticSolver.verboseMode = 0
settings.solution.file.write = False
mbs.SolveStatic(settings)
mbs.systemData.SetSystemState(mbs.systemData.GetSystemState(exu.ConfigurationType.Current), exu.ConfigurationType.Initial)
for c in loaded:
    mbs.SetObjectParameter(c, 'activeConnector', False)
solver = exu.MainSolverStatic()
solver.SolveSystem(mbs, settings)
releasedStrain = mbs.GetNodeOutput(nodes[(1., 1., 1.)], exu.OutputVariableType.Displacement)[0]
plasticStrain = Analytic([0.03])[0]/E - 0.03 #minus the plastic strain of the analytic curve
Check(solver.it.newtonStepsCount == 1, 'the release in one Newton step: ' + str(solver.it.newtonStepsCount))
Check(abs(releasedStrain + plasticStrain) < 1e-10, 'the permanent strain after the release: ' + str(releasedStrain))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(7) StrainPlasticLocal after the release (#3575): the plastic strain of uniaxial stress, isochoric, in every element
expected = -plasticStrain*np.array([1, -0.5, -0.5, 0, 0, 0])
for e in elements:
    strainPlastic = np.array(mbs.GetObjectOutputBody(e, exu.OutputVariableType.StrainPlasticLocal, [0.25, 0.25, 0.25]))
    Check(np.max(np.abs(strainPlastic - expected)) < 1e-10, 'StrainPlasticLocal: ' + str(strainPlastic))

exu.Print('solidPlasticityJ2Test: failed checks:', failed)
result = failed + round(finalStress, 8)
exu.Print('solution of solidPlasticityJ2Test=', result)
exu.sys['testResult'] = result
