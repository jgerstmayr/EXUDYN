#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  The geometrically nonlinear reduced body (the mixin _ReducedNonlinearMixin of FEMmodel): the basis enriched
#           by the modal derivatives of its modes and by the nonlinear static snapshots of its interfaces and loads,
#           appended to the mode basis mass-orthonormal; the forces and tangents of the mesh from the MeshEvaluator, for
#           all element types.
#
# Author:   Johannes Gerstmayr
# Date:     2026-12-12
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
import exudyn.cMath as cMath
import numpy as np

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = []

def _MassNorms(M, X):
    """the norms sqrt(x^T M x) of the columns of X"""
    return np.sqrt(np.maximum(np.sum(X*np.asarray(M @ X), axis=0), 0.))

def _RotationMatrix(rotationVector):
    """the rotation matrix of a rotation vector (Rodrigues' formula)"""
    from exudyn.rigidBodyUtilities import RotationVector2RotationMatrix
    return np.asarray(RotationVector2RotationMatrix(np.asarray(rotationVector, dtype=float)))


#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class _ReducedNonlinearMixin:
    """the enriched basis of the geometrically nonlinear reduced body; a part of FEMmodel, which holds the data"""

    def _NonlinearEvaluator(self, material, numberOfIntegrationPoints, enforceFullIntegration, where):
        """the MeshEvaluator of the mesh; refuses the ties of TieSurfaces, which the element formulas do not contain"""
        from .stiffening import _MeshEvaluator
        if self.ties:
            raise ValueError(where + ': the mesh has ties of TieSurfaces, which the element formulas do not contain')
        return _MeshEvaluator(self, material, numberOfIntegrationPoints, enforceFullIntegration)

    def _ClampedCoordinates(self, interfaceNodes):
        """the coordinates of the nodes of the interfaces (lists of nodes), each node once, sorted"""
        nodes = np.unique(np.concatenate([np.asarray(nodes, dtype=int) for nodes in interfaceNodes]))
        return (3*nodes[:, None] + np.arange(3)).ravel()

    #%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    def ComputeModalDerivatives(self, material=None, modeIndices=None, amplitudes=None, support=None, tolerance=1e-3,
                                numberOfIntegrationPoints=0, enforceFullIntegration=False, backend='native', verbose=False):
        """the static modal derivatives of the modes of modeBasis, the second-order shapes that a geometrically
        nonlinear deformation of the modes excites - in a solid mesh the axial and thickness shapes of bending -, for
        the enriched basis of a reduced body (EnrichBasis); of the modes psi_i, psi_j (columns of modeBasis) with the
        support of the basis, K_0 theta_ij = -(dK_T/du . psi_j) psi_i, symmetric in i, j: theta_ij is the
        second-order displacement of the load K_0 psi_i, u(e) = e psi_i + e^2 theta_ii/2 + ..., and of a pair, of
        the mixed term; the derivative of the tangent of the mesh along psi_j comes from the element formulas of the
        solid elements with nonlinear kinematics (MeshEvaluator, all element types), exact for St. Venant-Kirchhoff
        (MaterialSolidBasic); one factorization of K_0 serves all pairs; with the interfaces clamped the derivatives
        vanish at the interface nodes, and the second-order motion of an interface that turns comes from
        ComputeNonlinearSnapshots; the basis is not changed

        Args:
            material: the material as in ComputeMassAndStiffnessMatrices; None: the materials stored (SetMaterial); elastic
                materials only, as in MeshEvaluator
            modeIndices: the columns of modeBasis whose pairs i <= j are derived; None: the vibration modes of the
                basis, the columns that vanish at the interface nodes of its Hurty-Craig-Bampton modes (all columns for a
                basis without interfaces), without rigid body motions
            amplitudes: the largest amplitude expected of each mode of modeIndices, in the coordinates of the columns of
                modeBasis, which weights the pairs by a_i a_j |theta_ij| for the tolerance; None: the amplitudes of equal
                strain energy, inversely proportional to the eigenfrequency of the mode
            support: None: the nodes of all interfaces of the Hurty-Craig-Bampton modes of modeBasis clamped, inertia
                relief for a basis without interfaces; 'inertiaRelief': the loads balanced by the inertia of the
                rigid-body motion, R^T M theta = 0, as in ComputeInertiaReliefModes, for a free body; or the index of an
                interface of modeBasis, or a list of them, whose nodes are clamped
            tolerance: the pairs whose weight a_i a_j |theta_ij| (mass norm) is below tolerance times the largest are
                left out; 0 keeps all pairs
            numberOfIntegrationPoints: of the tetrahedra, as in ComputeMassAndStiffnessMatrices
            enforceFullIntegration: of the other element types, as in ComputeMassAndStiffnessMatrices
            backend: the factorization of K_0 with clamped interfaces, as in ComputeEigenmodes: 'native', 'pardiso' or
                'ngsolve'
            verbose: if True, the pairs and their weights are printed

        Returns:
            :ArrayLike: Theta, n x k, the modal derivatives theta_ij of the columns of modeBasis as they are, of the
            pairs (i, j), i <= j of modeIndices kept, in the order (0,0), (0,1), ..., (1,1), ...; not normalized and not
            yet in the basis

        Example:
            root = fem.GetNodesInPlane([0, 0, 0], [1, 0, 0])
            fem.ComputeHurtyCraigBamptonModes([root], 6, computationMode=HCBstaticModeSelection.RBE2, frame='firstInterface')
            Theta = fem.ComputeModalDerivatives(modeIndices=[0, 1, 2, 3]) #the 10 pairs of the lowest four modes
            fem.EnrichBasis(Theta)
        """
        from .CMS import _InertiaRelief
        from .linearAlgebra import _CheckBackend, _Factorize
        from .stiffening import _TangentDerivative
        where = 'FEMmodel.ComputeModalDerivatives'
        backend = _CheckBackend(backend, where)
        Psi = self._ModeBasisMatrix('ComputeModalDerivatives')
        n = Psi.shape[0]
        M = self.GetMassMatrix(sparse=True)
        interfaceNodes = self.modeBasis.get('interfaceNodes', [])
        R = self.GetRigidBodyDirections()
        if modeIndices is None:
            rigid = _MassNorms(M, Psi - R @ np.linalg.solve(R.T @ np.asarray(M @ R), np.asarray(M @ R).T @ Psi)) <= 1e-8*_MassNorms(M, Psi)
            vanishing = np.ones(Psi.shape[1], dtype=bool)
            if len(interfaceNodes):
                rows = self._ClampedCoordinates(interfaceNodes)
                vanishing = np.max(np.abs(Psi[rows]), axis=0) <= 1e-12*np.max(np.abs(Psi), axis=0)
            modeIndices = [int(k) for k in np.nonzero(vanishing & ~rigid)[0]]
            if len(modeIndices) == 0:
                raise ValueError(where + ': modeBasis has no vibration modes (columns that vanish at the interfaces); '
                                 'give modeIndices')
        modeIndices = [int(k) for k in modeIndices]
        if len(modeIndices) == 0 or min(modeIndices) < 0 or max(modeIndices) >= Psi.shape[1]:
            raise ValueError(where + ': modeIndices must be indices of the ' + str(Psi.shape[1]) + ' columns of modeBasis')
        if support is None:
            support = list(range(len(interfaceNodes))) if len(interfaceNodes) else 'inertiaRelief'
        if isinstance(support, str):
            if support != 'inertiaRelief':
                raise ValueError(where + ": support must be None, 'inertiaRelief' or indices of interfaces of modeBasis")
        else:
            support = [int(k) for k in np.atleast_1d(support)]
            if len(support) == 0 or min(support) < 0 or max(support) >= len(interfaceNodes):
                raise ValueError(where + ': support ' + str(support) + ' must be indices of the interfaces of the '
                                 'Hurty-Craig-Bampton modes of modeBasis (' + str(len(interfaceNodes)) + ' interfaces)')

        evaluator = self._NonlinearEvaluator(material, numberOfIntegrationPoints, enforceFullIntegration, where)
        K0 = evaluator.TangentStiffness(np.zeros(n))
        modes = Psi[:, modeIndices]
        masses = _MassNorms(M, modes)**2
        omegaSquared = np.maximum(np.sum(modes*np.asarray(K0 @ modes), axis=0)/masses, 0.)
        if amplitudes is None: #equal strain energy a_i^2 omega_i^2 masses_i, relative to the lowest mode
            omega = np.sqrt(np.maximum(omegaSquared, 1e-12*np.max(omegaSquared)))
            a = np.min(omega)/(omega*np.sqrt(masses))
        else:
            a = np.abs(np.asarray(amplitudes, dtype=float).ravel())
            if len(a) != len(modeIndices):
                raise ValueError(where + ': amplitudes must have one value per mode of modeIndices (' + str(len(modeIndices)) + ')')
        size = np.max(np.ptp(self._NodePositions('ComputeModalDerivatives'), axis=0))
        loads = {} #the loads -(dK_T/du . psi_j) psi_i of the pairs (i, j), one derivative of the tangent per j
        for j in range(len(modeIndices)):
            dK = _TangentDerivative(evaluator, modes[:, j], size)
            for i in range(j + 1):
                loads[(i, j)] = -(dK @ modes[:, i])
        pairs = sorted(loads)
        loads = np.column_stack([loads[pair] for pair in pairs])
        Theta = np.zeros(loads.shape)
        nonzero = np.any(loads != 0., axis=0)
        if isinstance(support, str):
            if np.any(nonzero):
                Theta[:, nonzero] = _InertiaRelief(K0, M, R, loads[:, nonzero], None, self._NodePositions('ComputeModalDerivatives'), where)
        else:
            fixed = self._ClampedCoordinates([interfaceNodes[k] for k in support])
            free = np.delete(np.arange(n), fixed)
            Kff = K0[free][:, free].tocsr()
            Theta[free] = _Factorize(Kff, symmetric=True, backend=backend, positiveDefinite=True)(loads[free])
        weights = np.array([a[i]*a[j] for (i, j) in pairs])*_MassNorms(M, Theta)
        kept = weights >= tolerance*np.max(weights) if np.max(weights) > 0. else np.zeros(len(pairs), dtype=bool)
        if verbose:
            exu.Print(where + ':', int(np.sum(kept)), 'of', len(pairs), 'pairs kept; the relative weights',
                      ', '.join(str((modeIndices[i], modeIndices[j])) + ': ' + format(w/np.max(weights), '.2e')
                                for ((i, j), w) in zip(pairs, weights)))
        return Theta[:, kept]

    #%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    def _StaticPath(self, evaluator, free, prescribed, Prescribed, load, C, loadSteps, tolerance, backend, where, verbose):
        """the nonlinear static states of one load path, n x loadSteps: f_int(u) = lambda load at lambda = s/loadSteps,
        the coordinates prescribed at Prescribed(lambda), the others free, with the rows C u = 0 and their multipliers
        (inertia relief) or None; Newton's method from the state of the previous step, the step halved where it fails;
        converged on the residual relative to the larger of the load and the internal forces, or on the correction
        relative to the state"""
        from scipy import sparse
        from scipy.sparse.linalg import splu
        from .linearAlgebra import _Factorize
        n = len(load)
        states = np.zeros((n, loadSteps))
        u = np.zeros(n)
        multipliers = np.zeros(0 if C is None else C.shape[0])
        done = 0.
        step = 1./loadSteps
        for s in range(loadSteps):
            target = (s + 1.)/loadSteps
            while done < target - 1e-14:
                factor = min(done + step, target)
                (v, mu, converged) = (u.copy(), multipliers.copy(), False)
                #the increment of the prescribed coordinates, applied with the first correction, whose tangent
                #carries it into the free coordinates: moved alone, they would distort the elements at the interface
                delta = Prescribed(factor) - v[prescribed]
                for iteration in range(25):
                    r = evaluator.InternalForces(v) - factor*load
                    rFree = (r if C is None else r + C.T @ mu)[free]
                    scale = max(factor*cMath.norm(load), cMath.norm(r + factor*load), 1e-300)
                    error = cMath.norm(rFree)/scale
                    if verbose:
                        exu.Print(where + ': load factor', factor, ', iteration', iteration, ', residual', error)
                    if error <= tolerance and (iteration > 0 or len(prescribed) == 0):
                        converged = True
                        break
                    if not np.isfinite(error) or (iteration > 3 and error > 1.):
                        break
                    J = evaluator.TangentStiffness(v)
                    if C is None:
                        if iteration == 0 and len(prescribed):
                            rFree = rFree + J[free][:, prescribed] @ delta
                            v[prescribed] += delta
                        dv = _Factorize(J[free][:, free].tocsr(), symmetric=True, backend=backend)(-rFree)
                        v[free] += dv
                    else: #the rows C scaled to the size of the stiffness
                        c = np.max(np.abs(J.diagonal()))/np.max(np.abs(C))
                        x = splu(sparse.bmat([[J, c*C.T], [c*C, None]], format='csc')).solve(-np.r_[rFree, c*(C @ v)])
                        (dv, mu) = (x[:n], mu + c*x[n:])
                        v += dv
                    if iteration > 0 and cMath.norm(dv) <= tolerance*cMath.norm(v):
                        converged = True
                        break
                if not converged:
                    step *= 0.5
                    if step < 1e-4/loadSteps:
                        raise ValueError(where + ': no static state found at the load factor ' + str(factor) + ' of a '
                                         'load path (Newton does not converge); reduce the amplitudes or the loads')
                    continue
                (u, multipliers, done) = (v, mu, factor)
            states[:, s] = u
        return states

    #%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    def ComputeNonlinearSnapshots(self, material=None, interfaces=None, amplitudes=None, pairs=True, loadVectors=None,
                                  support=None, loadSteps=2, tolerance=1e-8, numberOfIntegrationPoints=0,
                                  enforceFullIntegration=False, backend='native', verbose=False):
        """the nonlinear static snapshots of a reduced body, the displacements of the mesh along load paths, for the
        enriched basis (EnrichBasis) and the training of a hyper-reduced force: the interfaces turned as rigid surfaces
        by large motions, the nodes of interface k moved by t + (R(theta) - I)(X_i - X_c), X_c their weighted center,
        with the second-order rigid motion that a linear basis lacks - its linear rotation theta x (X_i - X_c) strains
        an interface by theta^2/2 -, and the loads of loadVectors; one path per motion of an interface, in each of the
        six directions (translations and rotations along x, y, z) with both signs and, with pairs, two directions
        together, each ramped in loadSteps steps; the static equilibrium f_int(u) = loads of the solid elements with
        nonlinear kinematics (MeshEvaluator, all element types) by Newton's method; the basis is not changed

        Args:
            material: the material as in ComputeMassAndStiffnessMatrices; None: the materials stored (SetMaterial); elastic
                materials only, as in MeshEvaluator
            interfaces: the interfaces, node lists or dicts of GetInterface (their weights give the center); the one of
                support is clamped and the others are moved; None: the interfaces of the Hurty-Craig-Bampton modes of
                modeBasis, the centers the means of their nodes; [] for the load vectors only
            amplitudes: [translation, rotation], the largest translation and rotation (in rad) of the moved interfaces;
                by default (None) 0.05 times the size of the mesh and 0.2 rad
            pairs: if True, also the paths of two directions together with all four combinations of their signs, 60
                paths besides the 12 of the single directions per moved interface
            loadVectors: None, or the loads (n x k, or one vector of the n coordinates) of further load paths, each at
                its full value at the end of its path, with the interfaces at rest; e.g. a tip load, or the inertia
                loads of GetInertiaLoadVectors scaled to a speed
            support: None: the first interface clamped, inertia relief without interfaces; the index of the interface
                clamped; or 'inertiaRelief' for the load vectors of a free body, the loads balanced by the inertia of
                the rigid-body motion and R^T M u = 0, as in ComputeInertiaReliefModes, without the interface paths
            loadSteps: the number of steps of each path, each step a snapshot
            tolerance: of Newton's method, the residual relative to the loads and internal forces, or the correction
                relative to the state
            numberOfIntegrationPoints: of the tetrahedra, as in ComputeMassAndStiffnessMatrices
            enforceFullIntegration: of the other element types, as in ComputeMassAndStiffnessMatrices
            backend: the factorization of the tangents with a clamped interface, as in ComputeEigenmodes: 'native',
                'pardiso' or 'ngsolve'
            verbose: if True, the residuals of Newton's method are printed

        Returns:
            :ArrayLike: U, n x N_s, the displacements of the snapshots: the paths of the moved interfaces in their
            order, per interface the single directions +t_x, -t_x, +t_y, ..., -theta_z, then with pairs the
            directions d_a, d_b, a < b, with the signs ++, +-, -+, --; then the paths of loadVectors; per path its
            loadSteps steps

        Example:
            interfaces = [fem.GetNodesInPlane([0, 0, 0], [1, 0, 0]), fem.GetNodesInPlane([1, 0, 0], [1, 0, 0])]
            fem.ComputeHurtyCraigBamptonModes(interfaces, 6, computationMode=HCBstaticModeSelection.RBE2, frame='firstInterface')
            U = fem.ComputeNonlinearSnapshots(amplitudes=[0.05, 0.3], pairs=False)  #interface 1 moved, 12 paths
            fem.EnrichBasis(U)
        """
        from .CMS import _InterfaceNodesAndWeights
        from .linearAlgebra import _CheckBackend
        from scipy import sparse
        where = 'FEMmodel.ComputeNonlinearSnapshots'
        backend = _CheckBackend(backend, where)
        n = self.NumberOfCoordinates()
        positions = self._NodePositions('ComputeNonlinearSnapshots')
        size = np.max(np.ptp(positions, axis=0))
        if interfaces is None:
            interfaces = [np.asarray(nodes, dtype=int) for nodes in self.modeBasis.get('interfaceNodes', [])]
        [nodeLists, weightLists] = _InterfaceNodesAndWeights(interfaces, where) if len(interfaces) else [[], []]
        if support is None:
            support = 0 if len(nodeLists) else 'inertiaRelief'
        if isinstance(support, str):
            if support != 'inertiaRelief':
                raise ValueError(where + ": support must be None, 'inertiaRelief' or the index of an interface")
            moved = []
        else:
            if not 0 <= int(support) < len(nodeLists):
                raise ValueError(where + ': support ' + str(support) + ' is no index of the ' + str(len(nodeLists)) + ' interfaces')
            support = int(support)
            moved = [k for k in range(len(nodeLists)) if k != support]
        if amplitudes is None:
            amplitudes = [0.05*size, 0.2]
        (translation, rotation) = [float(a) for a in amplitudes]
        loads = np.zeros((n, 0)) if loadVectors is None else np.asarray(loadVectors, dtype=float)
        if loads.ndim == 1:
            loads = loads[:, None]
        if loads.ndim != 2 or loads.shape[0] != n:
            raise ValueError(where + ': loadVectors must have ' + str(n) + ' rows, one per coordinate, but has the shape '
                             + str(loads.shape))
        if int(loadSteps) < 1:
            raise ValueError(where + ': loadSteps must be at least 1')
        loadSteps = int(loadSteps)
        evaluator = self._NonlinearEvaluator(material, numberOfIntegrationPoints, enforceFullIntegration, where)

        C = None
        if support == 'inertiaRelief':
            M = self.GetMassMatrix(sparse=True)
            R = self.GetRigidBodyDirections()
            MR = np.asarray(M @ R)
            loads = loads - MR @ np.linalg.solve(R.T @ MR, R.T @ loads) #balanced by the inertia of the rigid-body motion
            C = sparse.csr_matrix(MR.T)
            fixed = np.zeros(0, dtype=int)
        else:
            fixed = self._ClampedCoordinates([nodeLists[support]])
        directions = np.eye(6)
        paths = [s*d for d in directions for s in (1., -1.)]
        if pairs:
            paths += [sa*directions[a] + sb*directions[b] for a in range(6) for b in range(a + 1, 6)
                      for (sa, sb) in ((1., 1.), (1., -1.), (-1., 1.), (-1., -1.))]
        snapshots = []
        for k in moved:
            nodes = np.asarray(nodeLists[k], dtype=int)
            if np.any(np.isin(nodes, fixed//3)):
                raise ValueError(where + ': interface ' + str(k) + ' shares nodes with the clamped interface ' + str(support))
            relative = positions[nodes] - np.asarray(weightLists[k]) @ positions[nodes]
            prescribed = (3*nodes[:, None] + np.arange(3)).ravel()
            free = np.delete(np.arange(n), np.concatenate([fixed, prescribed]))
            for path in paths:
                (t, theta) = (translation*path[:3], rotation*path[3:])
                def Prescribed(factor, t=t, theta=theta, relative=relative):
                    return (factor*t + relative @ (_RotationMatrix(factor*theta) - np.eye(3)).T).ravel()
                snapshots.append(self._StaticPath(evaluator, free, prescribed, Prescribed, np.zeros(n), None, loadSteps,
                                                  tolerance, backend, where, verbose))
        free = np.delete(np.arange(n), fixed)
        for load in loads.T:
            snapshots.append(self._StaticPath(evaluator, free, np.zeros(0, dtype=int), lambda factor: np.zeros(0), load, C,
                                              loadSteps, tolerance, backend, where, verbose))
        return np.hstack(snapshots) if len(snapshots) else np.zeros((n, 0))

    #%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    def EnrichBasis(self, shapes, tolerance=1e-3, normalize=True):
        """append shapes to modeBasis, for the geometric nonlinearity of a reduced body: the modal derivatives of
        ComputeModalDerivatives or the nonlinear snapshots of ComputeNonlinearSnapshots; the part of each shape in the
        span of the basis is removed, r = u - Psi (Psi^T M Psi)^-1 Psi^T M u, for a basis in the mean-axis frame (all
        columns mass-orthogonal to the rigid-body motions) also its rigid-body part, so that the frame stays; the
        remainders are compressed by the singular value decomposition in the mass metric, the directions of the
        singular values above tolerance times the largest kept; the existing columns stay as they are, so that the
        coordinates of the constraint modes of interfaces keep their meaning; the new columns are mass-orthonormal, to
        each other and to the basis, each with a fixed sign (its first entry of at least half the largest magnitude
        positive); the reduced mass matrix, the quadratic velocity terms and the markers of the reduced body stay
        exact, and a geometrically nonlinear elastic force of the mesh projected on the enriched basis reaches much
        further than the linear basis; a new basis clears the stiffening matrices

        Args:
            shapes: the shapes, n x k, or one vector of the n coordinates
            tolerance: the relative singular value below which the directions are left out, e.g. 1e-3 to 1e-4
            normalize: if True, each remainder is scaled to the mass norm 1 before the decomposition, so that the
                shapes count equally, whatever their amplitude - the nonlinear part of a snapshot grows with the square of
                its load -; if False the shapes count with their size, e.g. modal derivatives scaled by the amplitudes

        Returns:
            :ArrayLike: the columns appended, n x k_added (none if all shapes are in the span of the basis, which then
            stays unchanged)

        Example:
            fem.ComputeHurtyCraigBamptonModes([root], 6, computationMode=HCBstaticModeSelection.RBE2, frame='firstInterface')
            fem.EnrichBasis(fem.ComputeModalDerivatives(modeIndices=[0, 1, 2, 3]))
            fem.EnrichBasis(fem.ComputeNonlinearSnapshots(loadVectors=tipLoad), tolerance=1e-4)
        """
        from .linearAlgebra import _ModeSigns
        where = 'FEMmodel.EnrichBasis'
        Psi = self._ModeBasisMatrix('EnrichBasis')
        n = Psi.shape[0]
        U = np.asarray(shapes, dtype=float)
        if U.ndim == 1:
            U = U[:, None]
        if U.ndim != 2 or U.shape[0] != n:
            raise ValueError(where + ': shapes must have ' + str(n) + ' rows, one per coordinate, but has the shape ' + str(U.shape))
        M = self.GetMassMatrix(sparse=True)
        R = self.GetRigidBodyDirections()
        meanAxis = Psi.shape[1] > 0 and self.CheckMeanAxisConditions(Psi) < 1e-8
        A = np.hstack([Psi, R]) if meanAxis else Psi #the span removed

        def Outside(X): #the part of the columns X mass-orthogonal to the span of A, twice for the round-off
            MA = np.asarray(M @ A)
            G = A.T @ MA
            for _ in range(2):
                X = X - A @ np.linalg.solve(G, MA.T @ X)
            return X
        norms = _MassNorms(M, U)
        X = Outside(U)
        remainders = _MassNorms(M, X)
        used = remainders > 1e-8*np.where(norms > 0., norms, 1.)
        X = X[:, used]
        if normalize:
            X = X/remainders[used]
        added = np.zeros((n, 0))
        if X.shape[1]:
            [values, vectors] = np.linalg.eigh(X.T @ np.asarray(M @ X)) #the squares of the singular values in the mass metric
            order = np.argsort(values)[::-1]
            order = order[values[order] > tolerance**2*values[order[0]]]
            added = Outside(X @ vectors[:, order])
            [values, vectors] = np.linalg.eigh(added.T @ np.asarray(M @ added)) #mass-orthonormal after the second projection
            added = _ModeSigns(added @ (vectors[:, ::-1]/np.sqrt(values[::-1])))
        if added.shape[1]:
            self.modeBasis = dict(self.modeBasis, matrix=np.hstack([Psi, added])) #clears the stiffening matrices of the former basis
        return added
