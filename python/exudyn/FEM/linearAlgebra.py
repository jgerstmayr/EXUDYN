#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  The linear algebra of exudyn.FEM, in one place: the factorization of a matrix or of a saddle-point system,
#           its solves with many right-hand sides, and the smallest eigenvalues of K x = lambda M x, also with
#           constraints C x = 0, by shift-invert from a fixed start vector, so that the results repeat; the dense
#           eigenvalues for small systems. The backend 'ngsolve' factorizes with the sparse Cholesky factorization of
#           NGsolve. Private: the functions of FEMmodel call it.
#
# Author:   Johannes Gerstmayr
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
    """a ValueError for a backend other than 'native' and 'ngsolve'; for 'ngsolve' the ImportError of _ImportNGsolve
    if ngsolve is missing"""
    if backend not in ('native', 'ngsolve'):
        raise ValueError(where + ": backend must be 'native' or 'ngsolve', not " + repr(backend))
    if backend == 'ngsolve':
        _ImportNGsolve(where)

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

def _Factorize(A, symmetric=False, backend='native'):
    """the sparse factorization (SuperLU of scipy) of the square sparse matrix A; returns a function that solves A X = B
    for a vector or a matrix B of many right-hand sides; symmetric: A is symmetric, and a CSR matrix is factorized as
    its transpose in CSC, without a copy, as the shift-invert of scipy's eigsh does, so that this factorization gives
    the same eigenvectors there; backend 'ngsolve': the sparse Cholesky factorization of NGsolve, for a symmetric
    positive definite A"""
    if backend == 'ngsolve':
        if not symmetric:
            raise ValueError("FEMmodel: backend='ngsolve' factorizes symmetric matrices only")
        return _NGsolveFactorize(A)
    from scipy import sparse
    from scipy.sparse.linalg import factorized
    solve = factorized(A.T if (symmetric and A.format == 'csr') else A.tocsc()) #factorized expects csc format
    return lambda B: solve(B.toarray() if sparse.issparse(B) else np.asarray(B))

def _SaddlePointSolve(K, C, anchors, backend='native'):
    """the solve of the saddle-point matrix [[K, C^T], [C, 0]] of the static problem with the m constraints C x = g, for
    a sparse symmetric K, which may be singular by the rigid body motions, and few rows C, which may be dense (the
    weighted means over an interface of thousands of nodes; a sparse LU of the whole matrix fills in along them)

    K + U U^T, with springs of the size of the stiffness on the coordinates anchors (those of three nodes not on a
    line hold the rigid body motions), is factorized sparse (_Factorize with backend); C and U enter by the Schur
    complement of their m + a columns, so that the solution is that of K, exactly

    Returns:
        a function that solves [[K, C^T], [C, 0]] [x; mu] = R for R of n + m rows, a vector or a matrix
    """
    from scipy import sparse
    from scipy.linalg import lu_factor, lu_solve
    n = K.shape[0]
    m = C.shape[0]
    a = len(anchors)
    U = sparse.csr_matrix((np.full(a, np.sqrt(np.max(np.abs(K.diagonal())))), (np.asarray(anchors), np.arange(a))), shape=(n, a))
    solveK = _Factorize(sparse.csr_matrix(K + U @ U.T), symmetric=True, backend=backend)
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

def _SmallestEigenvalues(K, M, k, solve=None, constraints=0, sigma=0., backend='native'):
    """the k smallest eigenvalues and the eigenvectors of K x = lambda M x, the eigenvectors normalized with M

    Args:
        K, M: the stiffness and the mass matrix, both sparse (ARPACK, shift-invert about 0, from a fixed start vector)
            or both dense (scipy.linalg.eigh)
        k: the number of eigenvalues
        solve: sparse only: the solve of the factorization of K (_Factorize), so that a factorization done already
            serves again; with constraints the solve of the saddle-point matrix [[K, C^T], [C, 0]]
        constraints: the number of rows of C: the eigenvectors then fulfill C x = 0, the eigenvalues are those of
            K and M restricted to the null space of C
        sigma: sparse only: the shift of shift-invert, the eigenvalues nearest to it; solve is then the one of K - sigma M
        backend: sparse only, without solve: 'ngsolve' factorizes K - sigma M with NGsolve, sigma shifted on the
            negative axis if it is 0 (K may be singular by the rigid body motions, which the Cholesky factorization
            does not take)

    Returns:
        [eigenvalues, eigenvectors], k values (abs; ascending before abs) and n x k vectors, for both solvers
    """
    if not _IsSparse(K):
        if constraints:
            raise ValueError('FEMmodel: the eigenvalues with constraints need sparse matrices')
        from scipy.linalg import eigh
        [values, vectors] = eigh(K, M) #all, as subset_by_index takes another LAPACK driver, whose values differ by 1e-13
        return [np.abs(values[:k]), vectors[:, :k]]

    from scipy.sparse.linalg import eigsh, LinearOperator
    n = K.shape[0]
    if solve is None and backend == 'ngsolve':
        if sigma == 0.:
            sigma = -1e-6*np.max(np.abs(K.diagonal()))/np.max(np.abs(M.diagonal())) #(1e-3 of the frequency of a node)^2
        solve = _Factorize((K - sigma*M).tocsr(), symmetric=True, backend=backend)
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
    #"LM" (largest magnitude) of the shift-inverted problem about sigma=0: the smallest eigenvalues, also zero ones
    [values, vectors] = eigsh(A=K, k=k, M=M, v0=v0, which='LM', sigma=sigma, mode='normal', OPinv=OPinv) #ascending
    return [np.abs(values), vectors]
