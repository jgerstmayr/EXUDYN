#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  The geometrically nonlinear reduced body (the mixin _ReducedNonlinearMixin of FEMmodel): the basis enriched
#           by the modal derivatives of its modes and by the nonlinear static snapshots of its interfaces and loads,
#           appended to the mode basis mass-orthonormal; the hyper-reduction of its elastic force by sampled and weighted
#           elements (ECSW), and the exact cubic force of a Saint Venant-Kirchhoff material as its reference; the forces and
#           tangents of the mesh from the MeshEvaluator, for all element types.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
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

def _NNLS(G, b, tolerance, x=None):
    """the non-negative least squares min |G x - b|, x >= 0, by Lawson and Hanson, stopped as soon as
    |G x - b| <= tolerance |b|, so that few columns are taken; x: the start, whose positive entries are the first active
    set (the weights of the former blocks); of the columns that decrease the residual as much as the best one, to 1e-6,
    the first is taken, so that ties by symmetry are not decided by round-off; returns x and the relative residual"""
    nColumns = G.shape[1]
    x = np.zeros(nColumns) if x is None else np.array(x, dtype=float)
    active = x > 0.
    x[~active] = 0.
    bNorm = cMath.norm(b)
    if bNorm == 0.:
        return (np.zeros(nColumns), 0.)
    blocked = np.zeros(nColumns, dtype=bool) #columns that left the active set at once, skipped until the next step
    r = b - G @ x
    for iteration in range(3*nColumns + 10):
        if cMath.norm(r) <= tolerance*bNorm:
            break
        w = G.T @ r
        w[active | blocked] = -np.inf
        j = int(np.argmax(w))
        if not w[j] > 1e-14*cMath.norm(G[:, j])*cMath.norm(r): #optimal: no column decreases the residual
            break
        #the first of the columns within 1e-6 of the largest: the elements of a symmetric mesh tie to round-off, and
        #the one taken must not depend on it (#4161); real gaps are 1e-3 and more
        j = int(np.argmax(w >= w[j]*(1. - 1e-6)))
        active[j] = True
        while True: #the least squares of the active columns, moved back into x >= 0 where an entry turns negative
            columns = np.nonzero(active)[0]
            z = np.linalg.lstsq(G[:, columns], b, rcond=None)[0]
            if np.all(z > 0.):
                x[:] = 0.
                x[columns] = z
                break
            negative = z <= 0.
            current = x[columns]
            ratios = current[negative]/(current[negative] - z[negative])
            x[columns] = current + np.min(ratios)*(z - current)
            x[columns[negative][np.argmin(ratios)]] = 0.
            active &= x > 0.
            x[~active] = 0.
        blocked[:] = False
        if not active[j]:
            blocked[j] = True
        r = b - G @ x
    return (x, cMath.norm(r)/bNorm)


#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class _ReducedNonlinearMixin:
    """the enriched basis and the hyper-reduced force of the geometrically nonlinear reduced body; a part of FEMmodel, which holds the data"""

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
                the rigid-body motion and R^T M u = 0, as in ComputeInertiaReliefModes, without the interface paths;
                the support must be that of the body in its model: for a basis clamped at its first interface
                (frame='firstInterface') snapshots that move this interface - e.g. with interfaces=[] - carry its
                rigid-body motion into the enriched basis as soft modes, and a warning is given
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
        U = np.hstack(snapshots) if len(snapshots) else np.zeros((n, 0))
        #a basis clamped at its first interface: snapshots that move it put rigid-body motion into the basis (#4107)
        basisInterfaces = self.modeBasis.get('interfaceNodes', [])
        if self.modeBasis.get('frame', 'none') == 'firstInterface' and len(basisInterfaces) and U.shape[1]:
            largest = np.max(np.abs(U))
            clampedMotion = np.max(np.abs(U[self._ClampedCoordinates([basisInterfaces[0]])]))
            if largest > 0. and clampedMotion > 1e-3*largest:
                exu.diagnostics.Warn('FEM.snapshotsMoveClampedInterface', where + ': the snapshots move the interface at which '
                                     'modeBasis is clamped by ' + format(clampedMotion/largest, '.2g') + ' of their largest '
                                     'displacement, rigid-body motion in an enriched basis; clamp it by interfaces=None, support=None')
        return U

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
    #%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    def TrainECSW(self, material=None, snapshotCoordinates=None, tolerance=1e-3, linearStiffness=True, memoryLimit=2**28,
                  numberOfIntegrationPoints=0, enforceFullIntegration=False, verbose=False):
        """the hyper-reduction of the elastic force of a geometrically nonlinear reduced body by energy-conserving sampling
        and weighting (ECSW): the reduced force f_r(q) = Psi^T f(Psi q) of the mesh, Psi the columns of modeBasis,
        approximated by a few sampled elements e with positive weights w_e, f_r(q) ~ sum_e w_e Psi_e^T f_e(Psi_e q),
        Psi_e the rows of the nodes of element e; the elements and weights by non-negative least squares (Lawson-Hanson)
        on training snapshots, the projected forces of each snapshot scaled by the norm of their sum over all elements,
        stopped when the residual is below tolerance, elements of equal benefit (mirror images in a symmetric mesh) taken
        in a fixed order, so that the sampling does not depend on round-off and platform; with linearStiffness also the m^2 entries of the reduced linear
        stiffness Psi^T K_0 Psi in the training, so that the sampled model has the linear frequencies of the basis to the
        tolerance; the whole elastic force is sampled, the linear part included (a reduced body with it has no
        stiffnessMatrixReduced); the reduced tangent sum_e w_e Psi_e^T K_e Psi_e is symmetric and the sampled force has
        the potential sum_e w_e U_e, so that a time integration conserves the energy as with the full mesh; any elastic
        material of the solid elements (MeshEvaluator); a mesh larger than memoryLimit allows is streamed in blocks of
        elements in a random order (fixed), each block trained together with the elements sampled so far, of which only
        those with positive weights are kept, the blocks swept up to three times while the residual stays above the
        tolerance; the target is the force of the whole mesh; stored in fem.hyperReduction, which is saved with the
        FEMmodel and cleared by a new basis

        Args:
            material: the material as in ComputeMassAndStiffnessMatrices; None: the materials stored (SetMaterial); elastic
                materials only, as in MeshEvaluator
            snapshotCoordinates: the states of the training, the coordinates q_s of the columns of modeBasis, m x N_s; or
                the displacements of the mesh, n x N_s (e.g. of ComputeNonlinearSnapshots), projected on the basis in the
                metric of the mass matrix; the load paths of the application, at large and small amplitudes
            tolerance: the residual of the training, relative to the target, at which the sampling stops, e.g. 1e-2 to 1e-4;
                smaller values sample more elements
            linearStiffness: if True, the entries K_ij of the reduced linear stiffness, by central differences of the
                forces, are trained as well, each relative to sqrt(K_ii K_jj), so that the soft modes count as the stiff ones
            memoryLimit: the memory in bytes of the projected forces of the elements of one block, 8 (N_s + 2 m) m bytes per
                element
            numberOfIntegrationPoints: of the tetrahedra, as in ComputeMassAndStiffnessMatrices
            enforceFullIntegration: of the other element types, as in ComputeMassAndStiffnessMatrices
            verbose: if True, the blocks and the sampled elements are printed

        Returns:
            :dict: fem.hyperReduction = {'elementNumbers': the sampled elements (numbers of GetSolidElementsByType), sorted,
            'weights': their weights, 'tolerance', 'error': the relative residual of the training, 'basisColumns': m,
            'material': the material given (None: the materials stored), 'numberOfIntegrationPoints',
            'enforceFullIntegration', 'linearStiffness', 'numberOfSnapshots', 'numberOfBlocks'}

        Example:
            fem.ComputeHurtyCraigBamptonModes([root], 6, computationMode=HCBstaticModeSelection.RBE2, frame='firstInterface')
            fem.EnrichBasis(fem.ComputeModalDerivatives(modeIndices=[0, 1, 2, 3]))
            U = fem.ComputeNonlinearSnapshots(loadVectors=tipLoads, loadSteps=5) #the full states of the load paths
            ecsw = fem.TrainECSW(snapshotCoordinates=U, tolerance=1e-3)
            ev = MeshEvaluator(fem)
            fr = ev.ProjectedElementForces(Psi, q, ecsw['elementNumbers']) @ ecsw['weights'] #the hyper-reduced force at q
        """
        from .CMS import _SolidMaterialOf
        where = 'FEMmodel.TrainECSW'
        Psi = self._ModeBasisMatrix('TrainECSW')
        (n, m) = Psi.shape
        if snapshotCoordinates is None:
            raise ValueError(where + ': snapshotCoordinates must be given, the states of the training')
        Q = np.asarray(snapshotCoordinates, dtype=float)
        if Q.ndim == 1:
            Q = Q[:, None]
        if Q.ndim != 2 or Q.shape[0] not in (m, n):
            raise ValueError(where + ': snapshotCoordinates must have ' + str(m) + ' rows (the columns of modeBasis) or ' + str(n)
                             + ' (the coordinates of the mesh), but has the shape ' + str(Q.shape))
        if Q.shape[0] == n and n != m: #displacements projected on the basis
            MPsi = np.asarray(self.GetMassMatrix(sparse=True) @ Psi)
            Q = np.linalg.solve(Psi.T @ MPsi, MPsi.T @ Q)
        if not 0. < tolerance < 1.:
            raise ValueError(where + ': tolerance must be between 0 and 1')
        evaluator = self._NonlinearEvaluator(material, numberOfIntegrationPoints, enforceFullIntegration, where)

        #the targets of the whole mesh, Psi^T f(Psi q_s), and the scaling of their rows
        targets = np.column_stack([Psi.T @ evaluator.InternalForces(Psi @ q) for q in Q.T])
        norms = np.linalg.norm(targets, axis=0)
        used = norms > 0. #the reference state gives no row
        (Q, targets, norms) = (Q[:, used], targets[:, used], norms[used])
        nSnapshots = Q.shape[1]
        if linearStiffness: #central differences along each column, e max|psi_j| = 1e-4 of the size of the mesh
            size = np.max(np.ptp(self._NodePositions('TrainECSW'), axis=0))
            steps = 1e-4*size/np.maximum(np.max(np.abs(Psi), axis=0), 1e-300)
            Qlinear = np.hstack([np.diag(steps), -np.diag(steps)])
            Klinear = np.column_stack([Psi.T @ (evaluator.InternalForces(Psi @ q) - evaluator.InternalForces(-Psi @ q)) for q in Qlinear[:, :m].T])/(2*steps)
            Q = np.hstack([Q, Qlinear])
        if nSnapshots == 0 and not linearStiffness:
            raise ValueError(where + ': snapshotCoordinates contains no state other than the reference')
        b = (targets/norms).T.ravel()
        if linearStiffness:
            #each entry relative to the diagonal, K_ij/sqrt(K_ii K_jj), so that the soft modes count as the stiff ones
            diagonal = np.sqrt(np.maximum(np.diag(Klinear), 1e-12*np.max(np.abs(Klinear))))
            linearScale = np.outer(diagonal, diagonal)
            linearScale *= cMath.norm((Klinear/linearScale).ravel())
            b = np.r_[b, (Klinear/linearScale).T.ravel()]

        def TrainingMatrix(elements): #the scaled rows of the elements, one column each
            G = evaluator.ProjectedElementForces(Psi, Q, elements)
            rows = G[:nSnapshots*m].reshape(nSnapshots, m, len(elements))/norms[:, None, None]
            if not linearStiffness:
                return rows.reshape(nSnapshots*m, len(elements))
            plus = G[nSnapshots*m:(nSnapshots + m)*m].reshape(m, m, len(elements))
            minus = G[(nSnapshots + m)*m:].reshape(m, m, len(elements))
            linear = (plus - minus)/(2*steps[:, None, None]*linearScale.T[:, :, None])
            return np.vstack([rows.reshape(nSnapshots*m, len(elements)), linear.reshape(m*m, len(elements))])

        elements = np.random.default_rng(0).permutation(evaluator.elementNumbers) #the order of the blocks
        blockSize = max(int(memoryLimit)//(8*Q.shape[1]*m), 1)
        blocks = [elements[k:k + blockSize] for k in range(0, len(elements), blockSize)]
        (sampled, weights, Gsampled, error) = (np.zeros(0, dtype=int), np.zeros(0), np.zeros((len(b), 0)), 1.)
        for sweep in range(3): #further sweeps over the blocks take up elements left out early, while above the tolerance
            before = len(sampled)
            for (k, block) in enumerate(blocks):
                block = block[~np.isin(block, sampled)]
                G = np.hstack([Gsampled, TrainingMatrix(block)])
                (x, error) = _NNLS(G, b, tolerance, np.r_[weights, np.zeros(len(block))])
                kept = x > 0.
                (sampled, weights, Gsampled) = (np.r_[sampled, block][kept], x[kept], G[:, kept])
                if verbose:
                    exu.Print(where + ': block', k + 1, 'of', len(blocks), ',', len(sampled), 'elements sampled, residual', error)
            if error <= tolerance or len(blocks) == 1 or len(sampled) <= before:
                break
        if error > tolerance:
            exu.diagnostics.Warn('FEM.trainingTolerance', where + ': the residual ' + format(error, '.3g') + ' of the training '
                                 'stays above the tolerance ' + str(tolerance) + ' with ' + str(len(sampled)) + ' of '
                                 + str(len(elements)) + ' elements; the force of the basis is not reached by positive weights')
        order = np.argsort(sampled)
        def Stored(material): #the dict of a material, as saved with the FEMmodel
            material = _SolidMaterialOf(material, where)
            return material if isinstance(material, dict) else dict(material)
        if material is not None:
            material = ({key: Stored(value) for (key, value) in material.items()}
                        if isinstance(material, dict) and 'materialType' not in material else Stored(material))
        self.hyperReduction = {'elementNumbers': sampled[order], 'weights': weights[order], 'tolerance': tolerance,
                               'error': error, 'basisColumns': m, 'material': material,
                               'numberOfIntegrationPoints': numberOfIntegrationPoints,
                               'enforceFullIntegration': enforceFullIntegration, 'linearStiffness': bool(linearStiffness),
                               'numberOfSnapshots': nSnapshots, 'numberOfBlocks': len(blocks)}
        return self.hyperReduction

    #%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    def ComputeReducedSVKTensors(self, material=None, numberOfIntegrationPoints=0, enforceFullIntegration=False):
        """the reduced elastic force of a St. Venant-Kirchhoff body as the exact cubic polynomial of the coordinates q of
        the columns of modeBasis, f_r(q) = Psi^T f(Psi q), f_r,i = K1_ij q_j + K2_ijk q_j q_k + K3_ijkl q_j q_k q_l, and
        its tangent K1_ij + 2 K2_ijk q_k + 3 K3_ijkl q_k q_l, K2 symmetric in j, k and K3 in j, k, l; from the derivatives
        of the tangent of the mesh, the first along each column and the second along each pair of columns, m (m + 3)/2 in
        all (MeshEvaluator); for other materials the tensors are those of the derivatives at the reference, not the force;
        the reference of a hyper-reduction (TrainECSW), separating its error from that of the basis, for small m: the
        cost grows with m^2 derivatives and the force with m^4

        Args:
            material: the material as in ComputeMassAndStiffnessMatrices; None: the materials stored (SetMaterial);
                MaterialSolidBasic (St. Venant-Kirchhoff)
            numberOfIntegrationPoints: of the tetrahedra, as in ComputeMassAndStiffnessMatrices
            enforceFullIntegration: of the other element types, as in ComputeMassAndStiffnessMatrices

        Returns:
            :dict: {'K1': m x m, 'K2': m x m x m, 'K3': m x m x m x m}

        Example:
            T = fem.ComputeReducedSVKTensors()
            fr = T['K1'] @ q + np.einsum('ijk,j,k->i', T['K2'], q, q) + np.einsum('ijkl,j,k,l->i', T['K3'], q, q, q)
        """
        from .stiffening import _TangentDerivative
        where = 'FEMmodel.ComputeReducedSVKTensors'
        Psi = self._ModeBasisMatrix('ComputeReducedSVKTensors')
        m = Psi.shape[1]
        evaluator = self._NonlinearEvaluator(material, numberOfIntegrationPoints, enforceFullIntegration, where)
        size = np.max(np.ptp(self._NodePositions('ComputeReducedSVKTensors'), axis=0))
        K1 = Psi.T @ np.asarray(evaluator.TangentStiffness(np.zeros(Psi.shape[0])) @ Psi)
        B = np.zeros((m, m, m)) #B[k] = Psi^T A1(psi_k) Psi, A1 the derivative of the tangent along psi_k
        for k in range(m):
            B[k] = Psi.T @ np.asarray(_TangentDerivative(evaluator, Psi[:, k], size) @ Psi)
        C = np.zeros((m, m, m, m)) #C[k, l] = Psi^T A2(psi_k, psi_l) Psi, K_T(u) = K_0 + A1(u) + A2(u, u)
        for k in range(m):
            a = 0.3*size/max(np.max(np.abs(Psi[:, k])), 1e-300) #the derivative at a psi_k along psi_l is A1(psi_l) + 2 a A2(psi_k, psi_l), for any a; a large a reduces the round-off
            for l in range(k, m):
                C[k, l] = (Psi.T @ np.asarray(evaluator.TangentDirectionalDerivative(a*Psi[:, k], Psi[:, l]) @ Psi) - B[l])/(2*a)
                C[l, k] = C[k, l]
        #f_r,i = K1_ij q_j + 1/2 B_kij q_k q_j + 1/3 C_klij q_k q_l q_j, symmetrized over the indices of q
        K2 = 0.5*B.transpose(1, 0, 2)
        K2 = 0.5*(K2 + K2.transpose(0, 2, 1))
        K3 = C.transpose(2, 0, 1, 3)/3.
        K3 = (K3 + K3.transpose(0, 1, 3, 2) + K3.transpose(0, 2, 1, 3) + K3.transpose(0, 2, 3, 1) + K3.transpose(0, 3, 1, 2)
              + K3.transpose(0, 3, 2, 1))/6.
        return {'K1': K1, 'K2': K2, 'K3': K3}

    #%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    def _ReducedSolidForcesData(self, where):
        """the parameters of ObjectReducedSolidForces of fem.hyperReduction, without a system: the sampled elements as
        padded rows into their own nodes (the tetrahedra positively oriented), the reference positions and the rows of
        the mode basis of these nodes, the weights, the materials as dicts and the index of the material of each element,
        the integration rule; refuses a hyper-reduction of another basis"""
        from .CMS import _SolidMaterialOf, _PositivelyOrientedTets
        reduction = self.hyperReduction
        if len(reduction) == 0:
            raise ValueError(where + ': the FEMmodel has no hyper-reduction; compute it with FEMmodel.TrainECSW for the mode basis')
        Psi = self._ModeBasisMatrix(where)
        if reduction['basisColumns'] != Psi.shape[1]:
            raise ValueError(where + ': fem.hyperReduction was trained for ' + str(reduction['basisColumns']) + ' modes, but the mode basis has '
                             + str(Psi.shape[1]) + '; train it again for this basis')
        numbers = np.asarray(reduction['elementNumbers'], dtype=int)
        rows = np.array(self.GetSolidElements(padded=True)[numbers])
        nElementsMesh = sum(len(n) for (n, elements) in self.GetSolidElementsByType().values())
        material = reduction['material']
        elementMaterials = np.zeros(nElementsMesh, dtype=int) #the index in materials of each element of the mesh
        if material is None: #the materials stored, as in MeshEvaluator
            stored = self.metaData.get('materials', [])
            if len(stored) == 1 and stored[0]['elementSet'] == '':
                materials = [stored[0]['material']]
            else:
                (entries, elementMaterials) = self._ElementMaterials(where)
                materials = [entry['material'] for entry in entries]
        elif isinstance(material, dict) and 'materialType' not in material: #{elementSet: material}
            materials = []
            elementMaterials = np.full(nElementsMesh, -1)
            for (elementSet, setMaterial) in material.items():
                name = self._ElementSetName(elementSet, where)
                elementMaterials[slice(None) if name is None else self.GetElementSet(name)] = len(materials)
                materials.append(_SolidMaterialOf(setMaterial, where))
        else:
            materials = [_SolidMaterialOf(material, where)]
        (usedMaterials, elementMaterials) = np.unique(np.asarray(elementMaterials)[numbers], return_inverse=True)
        if np.any(usedMaterials < 0):
            raise ValueError(where + ': a sampled element has no material')
        counts = np.sum(rows >= 0, axis=1)
        for nNodes in (4, 10): #the tetrahedra positively oriented, the order of NETGEN reversed
            tetrahedra = counts == nNodes
            if np.any(tetrahedra):
                rows[tetrahedra, :nNodes] = _PositivelyOrientedTets(self.GetNodePositionsAsArray(), rows[tetrahedra, :nNodes])
        numberOfIntegrationPoints = int(reduction.get('numberOfIntegrationPoints', 0))
        if numberOfIntegrationPoints != 0 and np.any((counts != 4) & (counts != 10)):
            raise ValueError(where + ': numberOfIntegrationPoints of the hyper-reduction is a rule of the tetrahedra, but sampled elements '
                             'have other types')
        nodes = np.unique(rows[rows >= 0])
        local = -np.ones(self.NumberOfNodes(), dtype=int)
        local[nodes] = np.arange(len(nodes))
        return {'referencePositions': np.array(self.GetNodePositionsAsArray(), dtype=float)[nodes],
                'modeBasis': np.array(Psi[(3*nodes[:, None] + np.arange(3)).ravel()]),
                'elementNodes': np.where(rows >= 0, local[np.maximum(rows, 0)], -1),
                'elementWeights': np.array(reduction['weights'], dtype=float),
                'materials': [materials[k] if isinstance(materials[k], dict) else dict(materials[k]) for k in usedMaterials],
                'elementMaterials': [int(k) for k in elementMaterials] if len(usedMaterials) > 1 else [],
                'numberOfIntegrationPoints': numberOfIntegrationPoints,
                'enforceFullIntegration': bool(reduction.get('enforceFullIntegration', False))}
