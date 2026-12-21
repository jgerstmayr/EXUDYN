#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  The linear algebra of exudyn.FEM, in one place: the factorization of a matrix or of a saddle-point system,
#           its solves with many right-hand sides, and the smallest eigenvalues of K x = lambda M x, also with
#           constraints C x = 0, by shift-invert from a fixed start vector, so that the results repeat; the dense
#           eigenvalues for small systems. The backend 'ngsolve' factorizes with the sparse Cholesky factorization of
#           NGsolve, the backend 'pardiso' with Intel MKL PARDISO
#           through exudyn.solver.SparseFactorization. Private: the functions of FEMmodel call it.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-07
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import numpy as np
from exudyn.advancedUtilities import _ArpackStartVector

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = []

def _IsSparse(A):
    from scipy import sparse
    return sparse.issparse(A)

def _ImportNGsolve(where):
    """the module ngsolve, or an ImportError that names the function which needs it"""
    try:
        import ngsolve
    except ImportError:
        raise ImportError(where + ": backend='ngsolve' needs the package ngsolve, which is not installed "
                          '(pip install ngsolve)') from None
    return ngsolve

def _CheckBackend(backend, where):
    """a ValueError for a backend other than 'native', 'pardiso' and 'ngsolve'; for 'ngsolve' the ImportError of
    _ImportNGsolve if ngsolve is missing, for 'pardiso' a ValueError if MKL is missing; returns the backend"""
    if backend not in ('native', 'pardiso', 'ngsolve'):
        raise ValueError(where + ": backend must be 'native', 'pardiso' or 'ngsolve', not " + repr(backend))
    if backend == 'ngsolve':
        _ImportNGsolve(where)
    if backend == 'pardiso':
        import exudyn
        info = exudyn.special.solver.PardisoInfo()
        if not info['available']:
            raise ValueError(where + ": backend='pardiso' needs Intel MKL PARDISO: " + info['message'])
    return backend

def _NGsolveFactorize(A):
    """the sparse Cholesky factorization of NGsolve of the symmetric positive definite sparse matrix A; returns a
    function that solves A X = B for a vector or a matrix B of many right-hand sides, as _Factorize"""
    from scipy import sparse
    ngs = _ImportNGsolve('FEMmodel')
    SparseMatrix = getattr(ngs.la, 'SparseMatrixd', None) or getattr(ngs.la, 'SparseMatrixdouble') #the name differs between versions
    coo = sparse.coo_matrix(A)
    n = A.shape[0]
    matrix = SparseMatrix.CreateFromCOO(coo.row.tolist(), coo.col.tolist(), coo.data.tolist(), n, n)
    with ngs.TaskManager():
        inverse = matrix.Inverse(inverse='sparsecholesky')
    def Solve(B):
        B = B.toarray() if sparse.issparse(B) else np.asarray(B, dtype=float)
        columns = B.reshape(n, -1)
        m = columns.shape[1]
        rhs = ngs.MultiVector(matrix.CreateColVector(), m)
        for j in range(m):
            rhs[j].FV().NumPy()[:] = columns[:, j]
        result = ngs.MultiVector(matrix.CreateColVector(), m)
        if m == 1 and n < 10000: #the solves of the eigensolver on small meshes, faster than the start of the threads (3 ms)
            result[:] = inverse * rhs
        else:
            with ngs.TaskManager():
                result[:] = inverse * rhs
        X = np.empty((n, m))
        for j in range(m):
            X[:, j] = result[j].FV().NumPy()
        return X.reshape(B.shape)
    return Solve

def _Factorize(A, symmetric=False, backend='native', positiveDefinite=False):
    """the sparse factorization (SuperLU of scipy) of the square sparse matrix A; returns a function that solves A X = B
    for a vector or a matrix B of many right-hand sides; symmetric: A is symmetric, and a CSR matrix is factorized as
    its transpose in CSC, without a copy, ordered by the minimum degree of A^T + A (for these matrices faster than
    the default COLAMD: 22 instead of 32 s for 53k coordinates of a Tet10 mesh); backend 'ngsolve': the sparse Cholesky
    factorization of NGsolve, for a symmetric positive definite A; backend 'pardiso': Intel MKL PARDISO
    (exudyn.solver.SparseFactorization) for a symmetric A, by Cholesky if positiveDefinite, else symmetric indefinite"""
    if backend in ('ngsolve', 'pardiso') and not symmetric:
        raise ValueError("FEMmodel: backend='" + backend + "' factorizes symmetric matrices only")
    if backend == 'ngsolve':
        return _NGsolveFactorize(A)
    if backend == 'pardiso':
        from exudyn.solver import SparseFactorization
        return SparseFactorization(A, symmetric=True, positiveDefinite=positiveDefinite).Solve
    from scipy import sparse
    from scipy.sparse.linalg import splu
    symmetricCSR = symmetric and A.format == 'csr'
    factorization = splu(A.T if symmetricCSR else A.tocsc(), permc_spec='MMD_AT_PLUS_A' if symmetric else 'COLAMD')
    def Solve(B):
        B = B.toarray() if sparse.issparse(B) else np.asarray(B, dtype=float)
        return factorization.solve(B)
    return Solve

def _SaddlePointSolve(K, C, anchors, backend='native'):
    """the solve of the saddle-point matrix [[K, C^T], [C, 0]] of the static problem with the m constraints C x = g, for
    a sparse symmetric K, which may be singular by the rigid body motions, and few rows C, which may be dense (the
    weighted means over an interface of thousands of nodes; a sparse LU of the whole matrix fills in along them)

    K + U U^T, with springs of the size of the stiffness on the coordinates anchors (those of three nodes not on a
    line hold the rigid body motions), is factorized sparse (_Factorize with backend, positive definite); C and U enter by the Schur
    complement of their m + a columns, so that the solution is that of K, exactly

    Args:
        K: the sparse symmetric matrix, n x n
        C: the m rows of the constraints, sparse or dense
        anchors: the coordinates of the springs that hold the rigid body motions
        backend: the backend of _Factorize for K + U U^T

    Returns:
        a function that solves [[K, C^T], [C, 0]] [x; mu] = R for R of n + m rows, a vector or a matrix
    """
    from scipy import sparse
    from scipy.linalg import lu_factor, lu_solve
    n = K.shape[0]
    m = C.shape[0]
    a = len(anchors)
    U = sparse.csr_matrix((np.full(a, np.sqrt(np.max(np.abs(K.diagonal())))), (np.asarray(anchors), np.arange(a))), shape=(n, a))
    solveK = _Factorize(sparse.csr_matrix(K + U @ U.T), symmetric=True, backend=backend, positiveDefinite=True)
    B2 = sparse.vstack([sparse.csr_matrix(C), U.T]).tocsr() #the rows of the constraints and of U^T x
    Z = solveK(sparse.hstack([sparse.csr_matrix(C).T, -U]).toarray()) #(K + U U^T)^-1 [C^T, -U]
    D = np.zeros((m + a, m + a))
    D[m:, m:] = -np.eye(a)
    schur = lu_factor(D - B2 @ Z)
    def Solve(R):
        R = np.asarray(R, dtype=float)
        y = solveK(R[:n])
        g = np.concatenate([R[n:], np.zeros((a,) + R.shape[1:])])
        mu = lu_solve(schur, g - B2 @ y)
        return np.concatenate([y - Z @ mu, mu[:m]])
    return Solve

def _ModeSigns(vectors):
    """the eigenvectors (columns) with a sign that does not depend on the solver, the factorization or the platform: in
    each column the first entry of at least half the largest magnitude is positive - the first, and not the largest, so
    that two entries of equal magnitude (a mode antisymmetric in a symmetric mesh) do not decide by round-off; the
    orientation of the modes of a repeated eigenvalue within their space is not fixed by this"""
    if vectors.size == 0:
        return vectors
    magnitudes = np.abs(vectors)
    first = np.argmax(magnitudes >= 0.5*magnitudes.max(axis=0), axis=0)
    return vectors*np.where(vectors[first, np.arange(vectors.shape[1])] < 0., -1., 1.)

def _NegativeShift(K, M):
    """the shift on the negative axis of a stiffness K that may be singular by the rigid body motions, so that K - sigma M
    is positive definite: (1e-3 of the frequency of a node)^2"""
    return -1e-6*np.max(np.abs(K.diagonal()))/np.max(np.abs(M.diagonal()))

def _SmallestEigenvalues(K, M, k, solve=None, constraints=0, sigma=0., backend='native'):
    """the k smallest eigenvalues and the eigenvectors of K x = lambda M x, the eigenvectors normalized with M

    Args:
        K: the stiffness matrix; K and M both sparse (ARPACK, shift-invert about sigma, from a fixed start vector) or
            both dense (scipy.linalg.eigh)
        M: the mass matrix, sparse or dense as K
        k: the number of eigenvalues
        solve: sparse only: the solve of the factorization of K (_Factorize), so that a factorization done already
            serves again; with constraints the solve of the saddle-point matrix [[K, C^T], [C, 0]]
        constraints: the number of rows of C: the eigenvectors then fulfill C x = 0, the eigenvalues are those of
            K and M restricted to the null space of C
        sigma: sparse only: the shift of shift-invert, the eigenvalues nearest to it; solve is then the one of K - sigma M
        backend: sparse only, without solve: 'ngsolve' factorizes K - sigma M with NGsolve, 'pardiso' with PARDISO
            (by Cholesky for sigma < 0, else symmetric indefinite), sigma shifted on the negative axis if it is 0 (K
            may be singular by the rigid body motions, which these factorizations do not take)

    Returns:
        [eigenvalues, eigenvectors], k values (abs; ascending before abs) and n x k vectors, for both solvers, the sign
        of each vector fixed by _ModeSigns
    """
    if not _IsSparse(K):
        if constraints:
            raise ValueError('FEMmodel: the eigenvalues with constraints need sparse matrices')
        from scipy.linalg import eigh
        [values, vectors] = eigh(K, M) #all, as subset_by_index takes another LAPACK driver, whose values differ by 1e-13
        return [np.abs(values[:k]), _ModeSigns(vectors[:, :k])]

    from scipy.sparse.linalg import eigsh, LinearOperator
    n = K.shape[0]
    if solve is None and backend in ('ngsolve', 'pardiso'):
        if sigma == 0.:
            sigma = _NegativeShift(K, M)
        solve = _Factorize((K - sigma*M).tocsr(), symmetric=True, backend=backend, positiveDefinite=sigma < 0)
    if constraints:
        if solve is None:
            raise ValueError('FEMmodel: the eigenvalues with constraints need the solve of the saddle-point matrix')
        def ConstrainedSolve(v): #x of [[K, C^T], [C, 0]] [x; mu] = [v; 0], in the null space of C
            return solve(np.concatenate([np.ravel(v), np.zeros(constraints)]))[:n]
        OPinv = LinearOperator((n, n), matvec=ConstrainedSolve, dtype=float)
        v0 = ConstrainedSolve(M @ _ArpackStartVector(n)) #in the range of the operator, which is the null space of C
    else:
        OPinv = None if solve is None else LinearOperator((n, n), matvec=lambda v: solve(np.ravel(v)), dtype=float)
        v0 = _ArpackStartVector(n)
    #"LM" (largest magnitude) of the shift-inverted problem about sigma: the eigenvalues closest to sigma, also zero ones
    [values, vectors] = eigsh(A=K, k=k, M=M, v0=v0, which='LM', sigma=sigma, mode='normal', OPinv=OPinv) #ascending
    return [np.abs(values), _ModeSigns(vectors)]
