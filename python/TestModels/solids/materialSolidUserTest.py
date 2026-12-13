#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The user material law MaterialSolidUser (#3688): the second Piola-Kirchhoff stress of a stressUserFunction of
#           the strain E and its rate E_t, symbolic or in Python. (1) The material item with its function and
#           parameters. (2) A cantilever of TET10 (ObjectSolidFEM) under a tip load, dynamic: Neo-Hooke and
#           Mooney-Rivlin written as user laws against MaterialSolidNeoHooke and MaterialSolidMooneyRivlin, symbolic
#           (also in two threads) and in Python, with thermal expansion, and Hooke's law in the linear element; the
#           thermal expansion in the law, of the temperature of the point by mbs.GetObjectOutputBody(itemNumber,
#           Temperature, X), and the outputs refused there that the law computes. (3) A
#           Kelvin-Voigt law of E_t against MaterialSolidBasic with the damping beta. (4) The analytic Jacobian of the
#           Kelvin-Voigt law at a deformed and moving state against numericalJacobian=True. (5) The stress output and the
#           refused damping beta and potential energy. The result is the number of failed checks plus the last
#           coordinate of the cantilever of the symbolic Neo-Hooke law.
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
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform
esym = exu.symbolic

testIsActive = exu.sys.get('testIsActive', False) #run alone: the SolutionViewer of the cantilever

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('materialSolidUserTest: FAILED: ' + message)
        failed += 1

E, nu, density = 2e5, 0.3, 1000.
lam = E*nu/((1 + nu)*(1 - 2*nu))
mu = E/(2*(1 + nu))
c10, c01, bulkModulus = 0.3*mu, 0.2*mu, lam + 2/3*mu
beta = 0.002 #stiffness-proportional damping of the Kelvin-Voigt law
alphaT, T0, T1 = 1e-3, 20., 70. #thermal expansion and the temperatures

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the laws, written for a math module: esym for the recording, cMath for Python
def RightCauchyGreen(E):
    """C = I + 2 E of the Voigt strain E with engineering shear, as 3 x 3 list"""
    return [[1 + 2*E[0], E[5], E[4]], [E[5], 1 + 2*E[1], E[3]], [E[4], E[3], 1 + 2*E[2]]]

def InverseAndDeterminant(C):
    """the inverse (Voigt order xx, yy, zz, yz, xz, xy, symmetric) and the determinant of a symmetric 3 x 3 list"""
    a = [C[1][1]*C[2][2] - C[1][2]*C[1][2], C[0][0]*C[2][2] - C[0][2]*C[0][2], C[0][0]*C[1][1] - C[0][1]*C[0][1],
         C[0][2]*C[0][1] - C[0][0]*C[1][2], C[0][1]*C[1][2] - C[0][2]*C[1][1], C[0][2]*C[1][2] - C[0][1]*C[2][2]]
    det = C[0][0]*a[0] + C[0][1]*a[5] + C[0][2]*a[4]
    return [x/det for x in a], det

def NeoHooke(m, E, p):
    """S = mu (I - C^-1) + lambda ln J C^-1, p = [lambda, mu]"""
    Cinv, I3 = InverseAndDeterminant(RightCauchyGreen(E))
    lnJ = 0.5*m.log(I3)
    return [p[1]*((1 if i < 3 else 0) - Cinv[i]) + p[0]*lnJ*Cinv[i] for i in range(6)]

def MooneyRivlin(m, E, p):
    """S = 2 (psi1 I + psi2 (I1 I - C) + psi3 I3 C^-1), p = [c10, c01, K]"""
    C = RightCauchyGreen(E)
    Cinv, I3 = InverseAndDeterminant(C)
    Cv = [C[0][0], C[1][1], C[2][2], C[1][2], C[0][2], C[0][1]]
    I1 = Cv[0] + Cv[1] + Cv[2]
    I2 = 0.5*(I1*I1 - (Cv[0]**2 + Cv[1]**2 + Cv[2]**2 + 2*(Cv[3]**2 + Cv[4]**2 + Cv[5]**2)))
    J = m.sqrt(I3)
    psi1 = p[0]*m.pow(I3, -1/3)
    psi2 = p[1]*m.pow(I3, -2/3)
    psi3 = -p[0]/3*I1*m.pow(I3, -4/3) - 2/3*p[1]*I2*m.pow(I3, -5/3) + 0.5*p[2]*(J - 1)/J
    return [2*(psi1*(1 if i < 3 else 0) + psi2*(I1*(1 if i < 3 else 0) - Cv[i]) + psi3*I3*Cinv[i]) for i in range(6)]

def Hooke(E, p):
    """S = lambda tr(E) I + 2 mu E, engineering shear: mu E[3..5]; also the Kelvin-Voigt rate part"""
    trace = E[0] + E[1] + E[2]
    return [p[0]*trace + 2*p[1]*E[i] if i < 3 else p[1]*E[i] for i in range(6)]

def UFneoHookeSymbolic(mbs, t, itemNumber, X, E, E_t, h0, h, parameters):
    return NeoHooke(esym, E, parameters)
def UFneoHooke(mbs, t, itemNumber, X, E, E_t, h0, h, parameters):
    return NeoHooke(cMath, E, parameters)
def UFmooneyRivlinSymbolic(mbs, t, itemNumber, X, E, E_t, h0, h, parameters):
    return MooneyRivlin(esym, E, parameters)
def UFhookeSymbolic(mbs, t, itemNumber, X, E, E_t, h0, h, parameters):
    return Hooke(E, parameters)
def UFkelvinVoigtSymbolic(mbs, t, itemNumber, X, E, E_t, h0, h, parameters): #St. Venant-Kirchhoff + beta D0 E_t
    S, Sv = Hooke(E, parameters), Hooke(E_t, parameters)
    return [S[i] + parameters[2]*Sv[i] for i in range(6)]

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) the material item
SC = exu.SystemContainer()
mbs = SC.AddSystem()
neoHookeSymbolic = CreateSymbolicUserFunction(mbs, UFneoHookeSymbolic, 'stressUserFunction', itemTypeName='MaterialSolidUser')
d = mbs.GetMaterial(mbs.AddMaterial(MaterialSolidUser(density=density, stressUserFunction=UFneoHooke, userParameters=[lam, -mu])))
Check(d['materialType'] == 'SolidUser' and list(d['userParameters']) == [lam, -mu] and d['stressUserFunction']['type'] == 'Python',
      'the material item: ' + str(d))
Check(mbs.GetMaterialDefaults('SolidUser')['stressUserFunction'] == 0, 'the default stressUserFunction is 0')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) the cantilever: a block 1 x 0.2 x 0.2 of TET10, clamped at x = 0, a tip load in -z, dynamic
force, h, steps = -40., 0.01, 10
def Cantilever(material, linearKinematics=False, temperature=False, numberOfThreads=1, stressOutput=False):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    nMaterial = mbs.AddMaterial(material)
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[1, 0.2, 0.2], divisions=[4, 1, 1], elementType='Tet10')
    positions = fem.GetNodePositionsAsArray()
    parameters = dict(linearKinematics=linearKinematics, elementsPerTask=1) #a task per element, for the threads
    if temperature: #a temperature linear in x
        parameters['temperature'] = [T0 + (T1 - T0)*p[0] for p in positions]
    [oMesh, nodes] = CreateSolidFEM(mbs, fem, nMaterial, **parameters)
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
    stress = mbs.GetObjectOutputSuperElement(oMesh, exu.OutputVariableType.StressLocal, tip[0]) if stressOutput else None
    return q, stress, SC, mbs

def Compare(name, q, qReference, tolerance):
    difference = np.max(np.abs(q - qReference))/np.max(np.abs(qReference))
    exu.Print(name + ': relative difference', difference)
    Check(difference < tolerance, name + ': ' + str(difference))

material = dict(density=density, damping=LawDampingRayleigh(alpha=1.))
qNeoHooke, stressNeoHooke, _, _ = Cantilever(MaterialSolidNeoHooke(youngsModulus=E, poissonsRatio=nu, **material), stressOutput=True)
qUser, stressUser, SCview, mbsView = Cantilever(MaterialSolidUser(stressUserFunction=neoHookeSymbolic, userParameters=[lam, mu], **material),
                                                stressOutput=True)
Compare('Neo-Hooke, symbolic', qUser, qNeoHooke, 1e-10)
lastCoordinate = qUser[-1]
Compare('the stress output of Neo-Hooke', stressUser, stressNeoHooke, 1e-8)
qThreads, _, _, _ = Cantilever(MaterialSolidUser(stressUserFunction=neoHookeSymbolic, userParameters=[lam, mu], **material), numberOfThreads=2)
Compare('Neo-Hooke, symbolic in two threads', qThreads, qNeoHooke, 1e-10)
qPython, _, _, _ = Cantilever(MaterialSolidUser(stressUserFunction=UFneoHooke, userParameters=[lam, mu], **material), numberOfThreads=2)
Compare("Neo-Hooke, Python, in the main thread of two", qPython, qNeoHooke, 1e-8)

qThermal, _, _, _ = Cantilever(MaterialSolidNeoHooke(youngsModulus=E, poissonsRatio=nu, thermalExpansion=LawThermalExpansion(coefficient=alphaT, referenceTemperature=T0), **material),
                               temperature=True)
qUserThermal, _, _, _ = Cantilever(MaterialSolidUser(stressUserFunction=neoHookeSymbolic, userParameters=[lam, mu],
                                                     thermalExpansion=LawThermalExpansion(coefficient=alphaT, referenceTemperature=T0), **material),
                                   temperature=True)
Compare('Neo-Hooke with thermal expansion, symbolic', qUserThermal, qThermal, 1e-10)

#the thermal expansion in the law itself (#3689): the temperature of the integration point by
#mbs.GetObjectOutputBody(itemNumber, Temperature, X), the elastic strain of F/theta and S = theta S(E_e); the position
#of the point is X plus its displacement, a term that vanishes
def UFneoHookeThermalSymbolic(mbs, t, itemNumber, X, E, E_t, h0, h, parameters):
    temperature = mbs.GetObjectOutputBody(itemNumber, exu.OutputVariableType.Temperature, X)
    position = mbs.GetObjectOutputBody(itemNumber, exu.OutputVariableType.Position, X)
    displacement = mbs.GetObjectOutputBody(itemNumber, exu.OutputVariableType.Displacement, X)
    theta = 1 + parameters[2]*(temperature - parameters[3])
    elasticStrain = [(E[i] + 0.5)/theta**2 - 0.5 if i < 3 else E[i]/theta**2 for i in range(6)]
    gap = position - X - displacement
    return [theta*S + 1e3*gap[i % 3] for (i, S) in enumerate(NeoHooke(esym, elasticStrain, parameters))]
neoHookeThermalSymbolic = CreateSymbolicUserFunction(mbs, UFneoHookeThermalSymbolic, 'stressUserFunction', itemTypeName='MaterialSolidUser')
for numberOfThreads in [1, 2]:
    qUserThermal, _, _, _ = Cantilever(MaterialSolidUser(stressUserFunction=neoHookeThermalSymbolic, userParameters=[lam, mu, alphaT, T0], **material),
                                       temperature=True, numberOfThreads=numberOfThreads)
    Compare('Neo-Hooke with the temperature of the point in the law, symbolic, ' + str(numberOfThreads) + ' thread(s)', qUserThermal, qThermal, 1e-10)
def UFreadsStrainOutput(mbs, t, itemNumber, X, E, E_t, h0, h, parameters):
    return mbs.GetObjectOutputBody(itemNumber, exu.OutputVariableType.StrainLocal, X)
def UFreadsOtherPoint(mbs, t, itemNumber, X, E, E_t, h0, h, parameters):
    return mbs.GetObjectOutputBody(itemNumber, exu.OutputVariableType.Temperature, [0, 0, 0])*E
for function in [UFreadsStrainOutput, UFreadsOtherPoint]:
    try:
        CreateSymbolicUserFunction(mbs, function, 'stressUserFunction', itemTypeName='MaterialSolidUser')
        Check(False, function.__name__ + ' is refused')
    except ValueError as e:
        Check('itemNumber' in str(e), 'the error of ' + function.__name__ + ': ' + str(e)[:300])

mooneyRivlinSymbolic = CreateSymbolicUserFunction(mbs, UFmooneyRivlinSymbolic, 'stressUserFunction', itemTypeName='MaterialSolidUser')
qMooneyRivlin, _, _, _ = Cantilever(MaterialSolidMooneyRivlin(c10=c10, c01=c01, bulkModulus=bulkModulus, **material))
qUser, _, _, _ = Cantilever(MaterialSolidUser(stressUserFunction=mooneyRivlinSymbolic, userParameters=[c10, c01, bulkModulus], **material))
Compare('Mooney-Rivlin, symbolic', qUser, qMooneyRivlin, 1e-10)

hookeSymbolic = CreateSymbolicUserFunction(mbs, UFhookeSymbolic, 'stressUserFunction', itemTypeName='MaterialSolidUser')
qHooke, _, _, _ = Cantilever(MaterialSolidBasic(youngsModulus=E, poissonsRatio=nu, **material), linearKinematics=True)
qUser, _, _, _ = Cantilever(MaterialSolidUser(stressUserFunction=hookeSymbolic, userParameters=[lam, mu], **material), linearKinematics=True)
Compare("Hooke's law in the linear element, symbolic", qUser, qHooke, 1e-10)

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) Kelvin-Voigt: St. Venant-Kirchhoff plus beta D0 E_t, against MaterialSolidBasic with the damping beta
kelvinVoigtSymbolic = CreateSymbolicUserFunction(mbs, UFkelvinVoigtSymbolic, 'stressUserFunction', itemTypeName='MaterialSolidUser')
qBasic, _, _, _ = Cantilever(MaterialSolidBasic(density=density, youngsModulus=E, poissonsRatio=nu, damping=LawDampingRayleigh(beta=beta)))
qUser, _, _, _ = Cantilever(MaterialSolidUser(density=density, stressUserFunction=kelvinVoigtSymbolic, userParameters=[lam, mu, beta]))
Compare('Kelvin-Voigt, symbolic', qUser, qBasic, 1e-10)

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(4) the analytic Jacobian of the Kelvin-Voigt law, by the positions and the velocities, against the numerical one
def Jacobians(numericalJacobian, stressUserFunction):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    nMaterial = mbs.AddMaterial(MaterialSolidUser(density=density, stressUserFunction=stressUserFunction, userParameters=[lam, mu, beta]))
    corners = [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]]
    P = [np.array(p, dtype=float) for p in corners]
    points = P + [0.5*(P[i] + P[j]) for (i, j) in [(0, 1), (1, 2), (2, 0), (0, 3), (1, 3), (2, 3)]]
    nodes = [mbs.AddNode(NodePoint(referenceCoordinates=list(p),
                                   initialCoordinates=list(np.diag([0.05, -0.03, 0.02]) @ p + 0.01*np.array([cMath.sin(5*p[k] + k + 1) for k in range(3)])),
                                   initialVelocities=[0.3*cMath.cos(3*p[k] + k) for k in range(3)])) for p in points]
    mbs.AddObject(ObjectSolidTetrahedron(nodeNumbers=nodes, materialNumber=nMaterial, numericalJacobian=numericalJacobian))
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.linearSolver.solverType = exu.LinearSolverType.EXUdense
    solver = exu.MainSolverImplicitSecondOrder()
    solver.InitializeSolver(mbs, settings)
    n = mbs.systemData.ODE2Size()
    jacobians = []
    for (factorODE2, factorODE2_t) in [(1, 0), (0, 1)]:
        solver.ComputeJacobianODE2RHS(mbs, scalarFactor_ODE2=factorODE2, scalarFactor_ODE2_t=factorODE2_t, scalarFactor_ODE1=0)
        jacobians.append(np.array(solver.GetSystemJacobian())[:n, :n])
    return jacobians

for (name, function) in [('symbolic', kelvinVoigtSymbolic), ('Python', UFkelvinVoigtSymbolic)]:
    numerical = Jacobians(True, function)
    for (analytic, reference, which) in zip(Jacobians(False, function), numerical, ['positions', 'velocities']):
        difference = np.max(np.abs(analytic - reference))/np.max(np.abs(reference))
        exu.Print('the Jacobian by the ' + which + ', ' + name + ', against the numerical one:', difference)
        Check(difference < 1e-6, 'the Jacobian by the ' + which + ', ' + name + ': ' + str(difference))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(5) refused: the damping beta, the potential energy
for (case, materialItem) in [('damping.beta', MaterialSolidUser(density=density, stressUserFunction=hookeSymbolic, userParameters=[lam, mu],
                                                                   damping=LawDampingRayleigh(beta=beta))),
                             ('PotentialEnergy', MaterialSolidUser(density=density, stressUserFunction=hookeSymbolic, userParameters=[lam, mu]))]:
    try:
        SC = exu.SystemContainer()
        mbs = SC.AddSystem()
        nMaterial = mbs.AddMaterial(materialItem)
        nodes = [mbs.AddNode(NodePoint(referenceCoordinates=p)) for p in [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]]]
        oTet = mbs.AddObject(ObjectSolidTetrahedron(nodeNumbers=nodes, materialNumber=nMaterial))
        mbs.Assemble()
        if case == 'PotentialEnergy':
            mbs.GetObjectOutputBody(oTet, exu.OutputVariableType.PotentialEnergy, [0, 0, 0])
        else:
            settings = exu.SimulationSettings()
            settings.timeIntegration.numberOfSteps = 1
            settings.timeIntegration.endTime = 0.01
            settings.timeIntegration.verboseMode = 0
            settings.solution.file.write = False
            mbs.SolveDynamic(settings)
        Check(False, case + ' is refused')
    except Exception as e:
        Check(case.split('.')[-1] in str(e) or 'potential energy' in str(e), 'the error of ' + case + ': ' + str(e)[:300])

if not testIsActive: #the cantilever under the tip load, with the stress of the user law
    SCview.visualizationSettings.contour.outputVariable = exu.OutputVariableType.StressLocal
    SCview.visualizationSettings.contour.outputVariableComponent = 0
    mbsView.SolutionViewer()

exu.Print('materialSolidUserTest: failed checks:', failed)
result = failed + round(lastCoordinate, 8)
exu.Print('solution of materialSolidUserTest=', result)
exu.sys['testResult'] = result
