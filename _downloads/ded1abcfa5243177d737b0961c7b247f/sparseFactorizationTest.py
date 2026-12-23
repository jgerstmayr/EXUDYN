#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  exudyn.solver.SparseFactorization, the factorization of a sparse matrix by Intel MKL PARDISO for many
#           right-hand sides, and backend='pardiso' of the FEMmodel functions, which factorize with it. On a Tet10
#           block mesh of FEMmodel: the stiffness matrix clamped at one end factorized as symmetric positive definite
#           (Cholesky), as symmetric indefinite and as unsymmetric, each solved for several right-hand sides against
#           scipy; the shifted matrix K - sigma M as symmetric indefinite, whose negative eigenvalues PARDISO counts,
#           against the eigenfrequencies below the shift; the free-free eigenmodes (ComputeEigenmodes) and the
#           Hurty-Craig-Bampton modes of an RBE2 interface (the inner stiffness matrix), of an RBE3 interface (the
#           saddle-point system) and of both together, with backend='native' and 'pardiso', agree to the accuracy
#           of the eigensolver. A matrix that is not positive definite, a wrong solverType and a wrong backend
#           raise a ValueError. Without MKL, SparseFactorization and backend='pardiso' raise a ValueError that says
#           how to install it. The result is the sum of the first four elastic eigenfrequencies of the free block in
#           kHz plus the number of failed checks, the same with and without MKL.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-09
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.itemInterface import MaterialSolidBasic
from exudyn.FEM import FEMmodel, HCBstaticModeSelection
from exudyn.solver import SparseFactorization
import numpy as np
from scipy.sparse.linalg import spsolve

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('sparseFactorizationTest: FAILED: ' + message)
        failed += 1

def Raises(function, message, text=''):
    """function raises a ValueError whose message contains text"""
    try:
        function()
    except ValueError as e:
        Check(text in str(e), message + ': the message contains ' + repr(text))
        return
    Check(False, message + ' raises no ValueError')

def RelativeDifference(A, B):
    """the largest difference of the columns of A and B relative to the largest entry of B, each column of A with the
    sign of B (an eigenvector may change its sign)"""
    A = np.asarray(A)
    B = np.asarray(B)
    if A.ndim == 2:
        A = A*np.sign(np.sum(A*B, axis=0))
    return np.max(np.abs(A - B))/np.max(np.abs(B))

steel = MaterialSolidBasic(density=7850, youngsModulus=2.1e11, poissonsRatio=0.3)
fem = FEMmodel()
fem.CreateBlockMesh(size=[1, 0.1, 0.1], divisions=[10, 2, 2], elementType='Tet10')
fem.ComputeMassAndStiffnessMatrices(material=steel)
left = fem.GetNodesInPlane([0, 0, 0], [1, 0, 0])
right = fem.GetNodesInPlane([1, 0, 0], [1, 0, 0])

#the free-free eigenmodes of the factorization of scipy: the reference and the result
fem.ComputeEigenmodes(nEigenModes=4, excludeRigidBodyModes=6)
reference = {'free': [fem.GetEigenFrequenciesHz(), fem.modeBasis['matrix']]}
exu.Print('free-free eigenfrequencies (Hz):', reference['free'][0])

#the Hurty-Craig-Bampton modes of an RBE2, an RBE3 interface and both, with the factorization of scipy
def Interfaces(case):
    interfaces = [fem.GetInterface(left), fem.GetInterface(right)]
    if case == 'RBE2 and RBE3':
        interfaces[0]['type'] = 'RBE2'
        interfaces[1]['type'] = 'RBE3'
    else:
        for interface in interfaces:
            interface['type'] = case
    return interfaces
hcbCases = ['RBE2', 'RBE3', 'RBE2 and RBE3']
for case in hcbCases:
    fem.ComputeHurtyCraigBamptonModes(Interfaces(case), nEigenModes=4, computationMode=HCBstaticModeSelection.RBE2)
    reference[case] = [fem.GetEigenFrequenciesHz(), fem.modeBasis['matrix']]
    exu.Print('eigenfrequencies of the Hurty-Craig-Bampton modes, ' + case + ' (Hz):', reference[case][0])

#the stiffness matrix clamped at x = 0 and the mass matrix, sparse
free = np.ones(fem.NumberOfCoordinates(), dtype=bool)
free[[3*node + i for node in left for i in range(3)]] = False
K = fem.GetStiffnessMatrix(sparse=True).tocsr()[free][:, free].tocsr()
M = fem.GetMassMatrix(sparse=True).tocsr()[free][:, free].tocsr()
n = K.shape[0]
B = (np.outer(np.arange(n), np.arange(1, 7)) % 7) - 3. #6 right-hand sides, exact on every platform
X = np.column_stack([spsolve(K.tocsc(), B[:, j]) for j in range(B.shape[1])]) #the solves of both agree to 2e-11, the rounding of K

info = exu.special.solver.PardisoInfo()
exu.Print('sparseFactorizationTest: PardisoInfo', info)
if info['available']:
    #the clamped stiffness matrix by Cholesky, as symmetric indefinite and as unsymmetric matrix
    for (symmetric, positiveDefinite) in [(True, True), (True, False), (False, False)]:
        F = SparseFactorization(K, symmetric=symmetric, positiveDefinite=positiveDefinite)
        text = 'symmetric=' + str(symmetric) + ', positiveDefinite=' + str(positiveDefinite)
        Check(RelativeDifference(F.Solve(B), X) < 1e-9, text + ': the solves against scipy')
        Check(RelativeDifference(F.Solve(B[:, 0]), X[:, 0]) < 1e-9 and F.Solve(B[:, 0]).shape == (n,), text + ': a vector')
    Check(F.Info()['matrixType'] == 11 and F.Info()['size'] == n, 'Info gives the unsymmetric type')

    #K - sigma M about a shift between the third and the fourth eigenvalue of the clamped block: three negative eigenvalues
    F = SparseFactorization(K, symmetric=True, positiveDefinite=True)
    from scipy.sparse.linalg import eigsh, LinearOperator
    from exudyn.advancedUtilities import _ArpackStartVector
    values = eigsh(K, k=4, M=M, sigma=0., which='LM', OPinv=LinearOperator((n, n), matvec=lambda v: F.Solve(np.ravel(v))),
                   v0=_ArpackStartVector(n), return_eigenvectors=False)
    values = np.sort(values)
    sigma = 0.5*(values[2] + values[3])
    F = SparseFactorization((K - sigma*M).tocsr(), symmetric=True)
    Check(F.Info()['negativeEigenvalues'] == 3 and F.Info()['positiveEigenvalues'] == n - 3,
          'the inertia of K - sigma M: ' + str(F.Info()))
    F.Factorize((K - 0.5*values[0]*M).tocsr()) #a new shift with the same pattern, below the first eigenvalue
    Check(F.Info()['negativeEigenvalues'] == 0, 'a new factorization of K - sigma M')
    Raises(lambda: SparseFactorization((K - sigma*M).tocsr(), symmetric=True, positiveDefinite=True),
           'Cholesky of a matrix that is not positive definite', 'not positive definite')

    #the FEMmodel functions with backend='pardiso' against 'native'
    fem.ComputeEigenmodes(nEigenModes=4, excludeRigidBodyModes=6, backend='pardiso')
    Check(RelativeDifference(fem.GetEigenFrequenciesHz(), reference['free'][0]) < 1e-10, 'the free-free eigenfrequencies')
    Check(RelativeDifference(fem.modeBasis['matrix'], reference['free'][1]) < 1e-6, 'the free-free eigenmodes')
    for case in hcbCases:
        fem.ComputeHurtyCraigBamptonModes(Interfaces(case), nEigenModes=4, backend='pardiso', computationMode=HCBstaticModeSelection.RBE2)
        Check(RelativeDifference(fem.GetEigenFrequenciesHz(), reference[case][0]) < 1e-10, case + ': the HCB eigenfrequencies')
        Check(RelativeDifference(fem.modeBasis['matrix'], reference[case][1]) < 1e-8, case + ': the HCB modes')
else:
    Raises(lambda: SparseFactorization(K, symmetric=True), 'SparseFactorization without MKL', 'pip install mkl')
    Raises(lambda: fem.ComputeEigenmodes(nEigenModes=4, excludeRigidBodyModes=6, backend='pardiso'),
           "backend='pardiso' without MKL", 'pip install mkl')

Raises(lambda: SparseFactorization(K, solverType=exu.LinearSolverType.EigenSparse), 'solverType EigenSparse', 'solverType')
Raises(lambda: fem.ComputeEigenmodes(nEigenModes=4, backend='umfpack'), "backend='umfpack'", 'backend')

exu.Print('failed checks:', failed)
u = 1e-3*sum(reference['free'][0]) + failed #kHz
exu.Print('solution of sparseFactorizationTest=', u)
exu.sys['testResult'] = u
exu.sys['testTolerance'] = 1e-7 #the eigenfrequencies of scipy (ARPACK), which differ on arm64 beyond 3e-11
