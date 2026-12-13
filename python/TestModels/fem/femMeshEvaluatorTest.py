#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The MeshEvaluator of exudyn.FEM.nonlinear, the element formulas of the solid elements on a mesh without a
#           system: (1) for the seven element types and St. Venant-Kirchhoff, at a random displacement u: the internal
#           forces against the strain energy, the tangent against the internal forces and the directional derivative
#           against the tangent, by central differences; the tangent against the Jacobian of a system of the solid
#           elements of CreateSolidFEM, the linear stiffness against ComputeMassAndStiffnessMatrices; for linear fields
#           u = G X, w = H X, which every type represents exactly, the stresses at the integration points, the
#           geometric stiffness of that stress, w^T K_G(S) w = V S : H^T H, and the material part
#           w^T (K_T(u) - K_G(S(u))) w = V dE : C : dE, dE = sym(F^T H); the projected element forces summed over the
#           elements against Psi^T f(Psi q); (2) the mixed mesh of Hex8, Wedge6 and Pyramid5 with two materials per
#           element set against the system, an element in two element sets in ComputeMassAndStiffnessMatrices as in the
#           evaluator (the material of the last set, the mass once), the tangent of prestressState with and without
#           meanDilatation for Mooney-Rivlin against the system; (3) a cantilever of HEX20 bent by a tip load, solved by Newton
#           on the internal forces and the tangent of the evaluator, against the static solver of CreateSolidFEM;
#           (4) the internal forces of a steel bar at displacements of 1e-12 m against K u for the three laws, the
#           round-off of the strain. The result is the number of failed checks plus the tip displacement of (3).
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-11
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
from exudyn.FEM import FEMmodel
from exudyn.FEM.nonlinear import CreateSolidFEM, MeshEvaluator
import numpy as np
import exudyn.cMath as cMath
import scipy.sparse.linalg
import os

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('femMeshEvaluatorTest: FAILED: ' + message)
        failed += 1

def SystemTangent(fem, material, u, **parameters):
    """the tangent stiffness of the solid elements of CreateSolidFEM with nonlinear kinematics at the displacements u,
    the system Jacobian; material: one, or {elementSet: material}"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    nodeNumbers = None
    for (elementSet, setMaterial) in (material.items() if isinstance(material, dict) else [(None, material)]):
        [_, nodeNumbers] = CreateSolidFEM(mbs, fem, mbs.AddMaterial(setMaterial), elementSet=elementSet,
                                          nodeNumbers=nodeNumbers, linearKinematics=False, **parameters)
    mbs.Assemble()
    initial = exu.ConfigurationType.Initial
    mbs.systemData.SetODE2Coordinates(np.array(mbs.systemData.GetODE2Coordinates(initial)) + u, configuration=initial)
    return mbs.ComputeLinearizedSystem(useSparseMatrices=True)[1]

def RelativeError(A, B):
    A = A.toarray() if hasattr(A, 'toarray') else np.asarray(A)
    B = B.toarray() if hasattr(B, 'toarray') else np.asarray(B)
    return np.max(np.abs(A - B))/np.max(np.abs(B))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) a block of 2 x 1 x 1 cells of each element type, St. Venant-Kirchhoff (MaterialSolidBasic)
(E, nu, rho) = (1e3, 0.3, 1.)
(lam, mu) = (E*nu/((1 + nu)*(1 - 2*nu)), E/(2*(1 + nu)))
size = np.array([0.4, 0.3, 0.2])
material = MaterialSolidBasic(density=rho, youngsModulus=E, poissonsRatio=nu)
def C(eps): #the stress of St. Venant-Kirchhoff for the strain eps
    return lam*np.trace(eps)*np.eye(3) + 2*mu*eps
def Sym(A):
    return 0.5*(A + A.T)
def Voigt(S):
    return np.array([S[0, 0], S[1, 1], S[2, 2], S[1, 2], S[0, 2], S[0, 1]])

rng = np.random.default_rng(1)
h = 1e-6 #the step of the central differences
for elementType in ['Tet4', 'Tet10', 'Hex8', 'Hex20', 'Wedge6', 'Wedge15', 'Pyramid5']:
    fem = FEMmodel()
    fem.CreateBlockMesh(size=list(size), divisions=[2, 1, 1], elementType=elementType,
                        transformation=exu.HT(translation=[0.1, -0.2, 0.05]))
    ev = MeshEvaluator(fem, material, enforceFullIntegration=True) #the full rule: a row of Hex20 has spurious modes otherwise
    X = np.array(fem.GetNodePositionsAsArray())
    n = X.size
    u = 0.02*rng.standard_normal(n)
    v = rng.standard_normal(n)
    columns = rng.choice(n, 8, replace=False) #the differences in a few directions
    f = ev.InternalForces(u)
    KT = ev.TangentStiffness(u)
    errors = {}
    errors['f-energy'] = max(abs(f[j] - (ev.StrainEnergy(u + h*e) - ev.StrainEnergy(u - h*e))/(2*h))
                             for (j, e) in ((j, np.eye(n)[j]) for j in columns))/np.max(np.abs(f))
    errors['K-f'] = max(RelativeError((ev.InternalForces(u + h*e) - ev.InternalForces(u - h*e))/(2*h), KT[:, j].toarray().ravel())
                        for (j, e) in ((j, np.eye(n)[j]) for j in columns))
    errors['dK-K'] = RelativeError((ev.TangentStiffness(u + 1e-4*v) - ev.TangentStiffness(u - 1e-4*v))/2e-4,
                                   ev.TangentDirectionalDerivative(u, v))
    errors['K symmetric'] = RelativeError(KT.T, KT)

    #the Jacobian of the system of the solid elements
    errors['K-system'] = RelativeError(KT, SystemTangent(fem, material, u, enforceFullIntegration=True))
    errors['K0-linear'] = RelativeError(ev.TangentStiffness(0*u), fem.ComputeMassAndStiffnessMatrices(material, enforceFullIntegration=True)[1])

    #linear fields: the stress of u = G X at all points, K_G of it and the material part of the tangent
    G = 0.1*rng.standard_normal((3, 3))
    H = rng.standard_normal((3, 3))
    uLinear = X @ G.T #as n x 3
    w = (X @ H.T).ravel()
    F = np.eye(3) + G
    S = C(0.5*(F.T @ F - np.eye(3)))
    dE = Sym(F.T @ H)
    volume = np.prod(size)
    stress = ev.IntegrationPointStresses(uLinear)
    Check(stress.shape == (ev.NumberOfIntegrationPoints(), 6), 'one row of stresses per integration point')
    errors['stress'] = np.max(np.abs(stress - Voigt(S)))/np.max(np.abs(S))
    KG = ev.GeometricStiffness(stress)
    errors['K_G'] = abs(w @ (KG @ w)/(volume*np.sum(S*(H.T @ H))) - 1)
    errors['K_T - K_G'] = abs(w @ ((ev.TangentStiffness(uLinear) - KG) @ w)/(volume*np.sum(dE*C(dE))) - 1)

    #the projected element forces: per element, summed over the elements the projected forces of the mesh
    (m, nSnapshots) = (3, 4)
    Psi = rng.standard_normal((n, m))
    Q = 0.01*rng.standard_normal((m, nSnapshots))
    Gprojected = ev.ProjectedElementForces(Psi, Q)
    Check(Gprojected.shape == (nSnapshots*m, len(ev.elementNumbers)), 'the shape of the projected element forces')
    reference = np.concatenate([Psi.T @ ev.InternalForces(Psi @ Q[:, s]) for s in range(nSnapshots)])
    errors['projected'] = RelativeError(Gprojected @ np.ones(len(ev.elementNumbers)), reference)

    exu.Print('femMeshEvaluatorTest:', elementType, ', '.join(name + ' ' + '{:.1e}'.format(value) for (name, value) in errors.items()))
    for (name, value) in errors.items():
        #differences of the forces and of the tangent O(h^2) and round-off/h; the others round-off
        Check(value < (1e-8 if name in ('f-energy', 'K-f', 'dK-K') else 1e-11), elementType + ': ' + name)

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) a mesh of Hex8, Wedge6 and Pyramid5 with a material per element set, one of them Neo-Hooke
fem = FEMmodel()
fem.ImportFromAbaqusInputFile(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'testData', 'abaqus', 'blockMixedLevel1.inp'))
materials = {'hexa': material, 'wedges': MaterialSolidNeoHooke(density=rho, youngsModulus=0.3*E, poissonsRatio=0.25), 'pyramids': material}
ev = MeshEvaluator(fem, materials)
exu.Print('femMeshEvaluatorTest:', ev)
u = 0.01*rng.standard_normal(3*fem.NumberOfNodes())
error = RelativeError(ev.TangentStiffness(u), SystemTangent(fem, materials, u))
exu.Print('femMeshEvaluatorTest: mixed mesh, the tangent against the system', error)
Check(error < 1e-12, 'the tangent of the mixed mesh against the system')
Check(len(ev.elementNumbers) == 88 and ev.NumberOfIntegrationPoints() == 24*8 + 16*6 + 48*8, 'the elements and points of the mixed mesh')

#an element in two element sets has the material of the last, in ComputeMassAndStiffnessMatrices as in the evaluator
[M0, K0] = fem.ComputeMassAndStiffnessMatrices(materials)
fem.AddElementSet('someHexa', fem.GetElementSet('hexa')[:6])
overlapping = dict(materials, someHexa=MaterialSolidBasic(density=rho, youngsModulus=0.1*E, poissonsRatio=nu))
[M, K] = fem.ComputeMassAndStiffnessMatrices(overlapping)
error = RelativeError(K, MeshEvaluator(fem, overlapping).TangentStiffness(0*u))
exu.Print('femMeshEvaluatorTest: elements in two sets, the stiffness against the evaluator', error, ', the mass against one set', RelativeError(M, M0))
Check(error < 1e-12 and RelativeError(K, K0) > 1e-2, 'the stiffness of an element in two sets, of the material of the last')
Check(RelativeError(M, M0) < 1e-14, 'the mass of an element in two sets counted once')

#the tangent of a prestress with meanDilatation (Mooney-Rivlin) against the system of the elements
rubber = MaterialSolidMooneyRivlin(density=rho, c10=200., c01=50., bulkModulus=3000.)
block = FEMmodel()
block.CreateBlockMesh(size=list(size), divisions=[2, 1, 1], elementType='Hex8')
uBlock = 0.02*np.random.default_rng(3).standard_normal(3*block.NumberOfNodes())
tangents = []
for meanDilatation in [False, True]:
    tangents.append(block.ComputeMassAndStiffnessMatrices(rubber, prestressState=uBlock, meanDilatation=meanDilatation)[1])
    error = RelativeError(tangents[-1], SystemTangent(block, rubber, uBlock, meanDilatation=meanDilatation))
    exu.Print('femMeshEvaluatorTest: prestressState with meanDilatation=' + str(meanDilatation) + ' against the system', error)
    Check(error < 1e-12, 'the tangent of prestressState with meanDilatation=' + str(meanDilatation))
Check(RelativeError(tangents[1], tangents[0]) > 1e-3, 'meanDilatation changes the tangent')

#refused: a material with a history, a stress of a wrong shape
for (name, Call) in [('plasticity', lambda: MeshEvaluator(fem, MaterialSolidBasic(density=rho, youngsModulus=E, poissonsRatio=nu,
                                                                                    plasticity=LawPlasticityJ2(yieldStress=10., hardeningModulus=1.)))),
                     ('stress', lambda: ev.GeometricStiffness(np.zeros((3, 6))))]:
    try:
        Call()
        Check(False, 'refused: ' + name)
    except ValueError:
        pass

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) a cantilever [0, L] x [0, b] x [0, b] of HEX20, clamped at x = 0, a tip load that bends it by about 6 percent of L:
#    Newton on the internal forces and the tangent of the evaluator against the static solver of CreateSolidFEM
(L, b) = (1., 0.1)
material = MaterialSolidBasic(density=1000., youngsModulus=1e7, poissonsRatio=0.3)
tipLoad = np.array([200., 0, -30.])
fem = FEMmodel()
fem.CreateBlockMesh(size=[L, b, b], divisions=[4, 1, 1], elementType='Hex20')
clamped = fem.GetNodesInPlane([0, 0, 0], [1, 0, 0])
tip = fem.GetNodesInPlane([L, 0, 0], [1, 0, 0])
nCoordinates = 3*fem.NumberOfNodes()
free = np.setdiff1d(np.arange(nCoordinates), (3*np.array(clamped)[:, None] + np.arange(3)).ravel())
load = np.zeros((fem.NumberOfNodes(), 3))
load[tip] = tipLoad/len(tip)
load = load.ravel()

ev = MeshEvaluator(fem, material, enforceFullIntegration=True)
u = np.zeros(nCoordinates)
for step in range(1, 5): #4 load steps, as the static solver
    for iteration in range(20):
        residual = (ev.InternalForces(u) - step/4*load)[free]
        if cMath.norm(residual) < 1e-10*cMath.norm(load):
            break
        u[free] -= scipy.sparse.linalg.spsolve(ev.TangentStiffness(u)[free][:, free].tocsc(), residual)
uTip = u.reshape(-1, 3)[tip].mean(axis=0)
exu.Print('femMeshEvaluatorTest: cantilever, tip displacement by Newton on the evaluator', uTip, ', strain energy', ev.StrainEnergy(u))

SC = exu.SystemContainer()
mbs = SC.AddSystem()
[oMesh, nodes] = CreateSolidFEM(mbs, fem, material, enforceFullIntegration=True)
mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
for i in clamped:
    for k in range(3):
        mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[i], coordinate=k))]))
for i in tip:
    mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=nodes[i])), loadVector=list(tipLoad/len(tip))))
mbs.Assemble()
settings = exu.SimulationSettings()
settings.solution.file.write = False
settings.staticSolver.numberOfLoadSteps = 4
settings.staticSolver.verboseMode = 0
mbs.SolveStatic(settings)
uSystem = np.array([mbs.GetNodeOutput(n, exu.OutputVariableType.Displacement) for n in nodes]).ravel()
error = np.max(np.abs(u - uSystem))/np.max(np.abs(uSystem))
exu.Print('femMeshEvaluatorTest: cantilever, the displacements against the static solver', error)
Check(error < 1e-9, 'the Newton solution of the evaluator against the static solver')
energySystem = float(np.ravel(mbs.GetObjectOutputBody(oMesh, exu.OutputVariableType.PotentialEnergy, localPosition=[0, 0, 0]))[0])
Check(abs(ev.StrainEnergy(u)/energySystem - 1) < 1e-9, 'the strain energy of the static state against the elements of the system')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(4) the round-off of the strain: a steel bar of TET10 at random displacements of 1e-12 m, the internal forces of the
#    three laws against the linear stiffness, K u; the strain of the displacement gradient keeps the error at the size
#    of the strain (2e-10 here), where 1/2 (F^T F - I) left 1e-6, the round-off of 1 times the Young's modulus
femBar = FEMmodel()
femBar.CreateBlockMesh(size=[1, 0.1, 0.1], divisions=[10, 2, 2], elementType='Tet10')
uSmall = 1e-12*np.random.default_rng(1).standard_normal(3*femBar.NumberOfNodes())
for steel in [MaterialSolidBasic(density=7800., youngsModulus=2.1e11, poissonsRatio=0.3),
              MaterialSolidNeoHooke(density=7800., youngsModulus=2.1e11, poissonsRatio=0.3),
              MaterialSolidMooneyRivlin(density=7800., c10=3e10, c01=1e10, bulkModulus=1.75e11)]:
    femBar.ComputeMassAndStiffnessMatrices(steel)
    forcesLinear = femBar.GetStiffnessMatrix() @ uSmall
    error = np.max(np.abs(MeshEvaluator(femBar, steel).InternalForces(uSmall) - forcesLinear))/np.max(np.abs(forcesLinear))
    exu.Print('femMeshEvaluatorTest: the forces at displacements of 1e-12 against K u,', type(steel).__name__, error)
    Check(error < 1e-8, 'the round-off of the forces at small strain of ' + type(steel).__name__)

if not testIsActive: #the static state
    SC.visualizationSettings.contour.outputVariable = exu.OutputVariableType.Displacement
    SC.visualizationSettings.contour.outputVariableComponent = 2
    SC.renderer.Start()
    SC.renderer.DoIdleTasks()
    SC.renderer.Stop()

result = failed + cMath.norm(uTip)
exu.Print('solution of femMeshEvaluatorTest=', result)
exu.sys['testResult'] = result
