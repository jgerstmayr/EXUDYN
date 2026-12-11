#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  The geometric stiffening of reduced bodies (the mixin _StiffeningMixin of FEMmodel): the unit inertia loads
#           of a moving frame, their static responses, and the geometric stiffness of these prestresses projected on the
#           mode basis; the reduced stiffness of a large prestress fitted over the speed from the nonlinear static
#           centrifugal states; the tangent of the mesh at a displacement from a temporary system of CreateSolidFEM, for
#           all element types.
#
# Author:   Johannes Gerstmayr
# Date:     2026-12-10
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
import exudyn.cMath as cMath
import numpy as np

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = []

#the load cases of GetInertiaLoadVectors and their parameters, in the order of the columns
_inertiaLoadCases = {'omegaSquared': ['omega1^2', 'omega2^2', 'omega3^2', 'omega1*omega2', 'omega2*omega3', 'omega1*omega3'],
                     'angularAcceleration': ['alpha1', 'alpha2', 'alpha3'],
                     'acceleration': ['a1', 'a2', 'a3']}

def _GeometricStiffnessMatrices(geometricStiffening, numberOfModes, where):
    """the parameter geometricStiffnessMatrices of ObjectFFRFreducedOrder from fem.geometricStiffening: the m x m
    matrices of the six omega_i omega_j stacked to 6m x m; raises if they are missing or belong to another basis"""
    if not geometricStiffening or 'omegaSquared' not in list(geometricStiffening.get('loadCases', [])):
        raise ValueError(where + ": geometricStiffening=True needs the geometric stiffening matrices of the load case "
                         "'omegaSquared'; compute them by FEMmodel.ComputeGeometricStiffeningMatrices for the mode basis")
    if int(geometricStiffening['basisColumns']) != numberOfModes:
        raise ValueError(where + ': the geometric stiffening matrices belong to a basis of ' + str(geometricStiffening['basisColumns'])
                         + ' modes, but modeBasis has ' + str(numberOfModes) + '; compute them again for this basis')
    loadCases = list(geometricStiffening['loadCases'])
    first = sum(len(_inertiaLoadCases[case]) for case in loadCases[:loadCases.index('omegaSquared')])
    return np.vstack(np.asarray(geometricStiffening['matrices'], dtype=float)[first:first + 6])


#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class _StiffeningMixin:
    """the geometric stiffening of the reduced body; a part of FEMmodel, which holds the data"""

    def GetInertiaLoadVectors(self, loadCases=('omegaSquared',)):
        """the nodal loads of the inertia of a moving frame per unit load parameter, the mass matrix times the field of
        the body force per unit density, about the origin of the mesh: for the angular velocity omega of the frame
        the centrifugal force -rho omega x (omega x x), linear in the six products omega_i omega_j; for its angular
        acceleration alpha the force -rho alpha x x; for its acceleration a the force -rho a; the loads of
        ComputeInertiaReliefModes and ComputeGeometricStiffeningMatrices

        Args:
            loadCases: a list of 'omegaSquared' (6 columns: omega1^2, omega2^2, omega3^2, omega1 omega2, omega2 omega3,
                omega1 omega3), 'angularAcceleration' (3 columns: alpha1, alpha2, alpha3) and 'acceleration' (3
                columns: a1, a2, a3), in the coordinates of the mesh

        Returns:
            :ArrayLike: the loads, n x k, one column per load parameter, n the number of coordinates

        Example:
            loads = fem.GetInertiaLoadVectors(['omegaSquared'])
            fem.ComputeInertiaReliefModes(loads[:, 2])  #the deformation of a rotation about z
        """
        if isinstance(loadCases, str):
            loadCases = [loadCases]
        X = np.array(self.GetNodePositionsAsArray(), dtype=float)
        (x, y, z, o) = (X[:, 0], X[:, 1], X[:, 2], np.zeros(len(X)))
        fields = []
        for case in loadCases:
            if case == 'omegaSquared': #rho (|omega|^2 x - omega (omega . x)) per omega_i omega_j
                fields += [(o, y, z), (x, o, z), (x, y, o), (-y, -x, o), (o, -z, -y), (-z, o, -x)]
            elif case == 'angularAcceleration': #-rho e_i x x
                fields += [(o, z, -y), (-z, o, x), (y, -x, o)]
            elif case == 'acceleration': #-rho e_i
                fields += [tuple(-np.ones(len(X)) if j == i else o for j in range(3)) for i in range(3)]
            else:
                raise ValueError('FEMmodel.GetInertiaLoadVectors: unknown load case ' + repr(case) + '; the load cases are '
                                 + ', '.join(_inertiaLoadCases))
        if len(fields) == 0:
            return np.zeros((3*len(X), 0))
        F = np.column_stack([np.column_stack(field).ravel() for field in fields])
        return np.asarray(self.GetMassMatrix(sparse=True) @ F)

    #%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    def _TemporarySolidSystem(self, regions, linearKinematics, numberOfIntegrationPoints=0, lumpedMass=False,
                              enforceFullIntegration=False):
        """the mesh as solid elements in a system of its own (CreateSolidFEM), assembled: for the matrices of the
        mesh and the tangent at a displacement, for all element types; regions: [(elementSet, material), ...]"""
        from .nonlinear import CreateSolidFEM
        SC = exu.SystemContainer()
        mbs = SC.AddSystem()
        nodeNumbers = None
        for (elementSet, regionMaterial) in regions:
            [_, nodeNumbers] = CreateSolidFEM(mbs, self, mbs.AddMaterial(regionMaterial), elementSet=elementSet,
                                              nodeNumbers=nodeNumbers, linearKinematics=linearKinematics,
                                              lumpedMass=lumpedMass, numberOfIntegrationPoints=numberOfIntegrationPoints,
                                              enforceFullIntegration=enforceFullIntegration)
        mbs.Assemble()
        return (SC, mbs)

    def _MaterialRegions(self, material, where):
        """the regions [(elementSet, material), ...] of a material argument as ComputeMassAndStiffnessMatrices takes it"""
        if material is None:
            stored = self.metaData.get('materials', [])
            if len(stored) == 0:
                raise ValueError('FEMmodel.' + where + ': no material given and none stored (SetMaterial)')
            return [(entry['elementSet'] if entry['elementSet'] != '' else None, entry['material']) for entry in stored]
        if isinstance(material, dict) and 'materialType' not in material:
            return list(material.items()) #{elementSet: material}
        return [(None, material)]

    @staticmethod
    def _TangentStiffness(mbs, u):
        """the tangent stiffness of the nonlinear temporary system at the displacements u of the mesh nodes (sparse);
        the initial state of mbs is restored"""
        initial = exu.ConfigurationType.Initial
        q0 = np.array(mbs.systemData.GetODE2Coordinates(initial))
        try:
            mbs.systemData.SetODE2Coordinates(q0 + u, configuration=initial)
            K = mbs.ComputeLinearizedSystem(useSparseMatrices=True)[1]
        finally:
            mbs.systemData.SetODE2Coordinates(q0, configuration=initial)
        return K

    @staticmethod
    def _InternalForces(mbs, U):
        """the internal forces f_int(u) of the nonlinear temporary system, which has no loads, at the displacements u
        of the mesh nodes, the columns of U (n x S); the current state of mbs is restored"""
        current = exu.ConfigurationType.Current
        settings = exu.SimulationSettings()
        settings.solution.file.write = False
        settings.solution.sensors.active = False
        solver = exu.MainSolverStatic()
        solver.InitializeSolver(mbs, settings)
        q0 = np.array(mbs.systemData.GetODE2Coordinates(current))
        forces = np.zeros(U.shape)
        try:
            for (s, u) in enumerate(U.T):
                mbs.systemData.SetODE2Coordinates(q0 + u, configuration=current)
                solver.ComputeODE2RHS(mbs) #the ODE2 RHS of a system without loads is -f_int
                forces[:, s] = -np.array(solver.GetSystemResidual())[:U.shape[0]]
        finally:
            mbs.systemData.SetODE2Coordinates(q0, configuration=current)
        return forces

    def _GeometricStiffness(self, mbs, u):
        """the derivative of the tangent stiffness along the displacement u, dK_T/du . u, by the central difference
        (K_T(e u) - K_T(-e u))/(2 e) of the temporary system: exact for St. Venant-Kirchhoff, whose tangent is quadratic
        in the displacements, O(e^2) for other laws; e scaled so that e u reaches 1e-3 of the size of the mesh: the
        geometric stiffness of the stress of the linear displacement u with its initial displacement part"""
        size = np.max(np.ptp(np.array(self.GetNodePositionsAsArray()), axis=0))
        largest = np.max(np.abs(u))
        if largest == 0.:
            return 0.*self._TangentStiffness(mbs, 0.*u)
        e = 1e-3*size/largest
        return (self._TangentStiffness(mbs, e*u) - self._TangentStiffness(mbs, -e*u))/(2*e)

    #%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    def ComputeGeometricStiffeningMatrices(self, material=None, loadCases=('omegaSquared',), support=None,
                                           numberOfIntegrationPoints=0, enforceFullIntegration=False):
        """the geometric stiffening matrices of the reduced body, the stiffness of the prestress of each unit load
        parameter p_k of GetInertiaLoadVectors projected on modeBasis, Kbar_k = Psi^T (dK_T/du . u_k) Psi, so that the
        stiffness of the body is K_r + sum_k p_k Kbar_k, e.g. with p the products omega_i omega_j of the angular
        velocity of the frame of a rotor or a blade; u_k is the linear static response to the unit load k with the
        support; the derivative of the tangent of the mesh along u_k comes from a temporary system of the solid
        elements with nonlinear kinematics (CreateSolidFEM, all element types), exact for St. Venant-Kirchhoff
        (MaterialSolidBasic); the basis should contain the static shapes u_k, added before by
        ComputeInertiaReliefModes(GetInertiaLoadVectors(...)), or by ComputeStaticResponseModes with the support
        clamped, else the deformation itself is missing: the part of
        each u_k outside the span of the basis is reported ('outsideBasis'), with a warning if the basis lacks the
        centrifugal deformation of all three axes; the basis is not changed

        Args:
            material: the material as in ComputeMassAndStiffnessMatrices; None: the materials stored (SetMaterial)
            loadCases: the load cases of GetInertiaLoadVectors, by default 'omegaSquared'
            support: None: from the frame of the basis - the first interface clamped for HCB modes with
                frame='firstInterface' (blades, arms), inertia relief otherwise (frame 'none' or 'meanAxis', the other
                bases: rotors, free bodies); 'inertiaRelief': the load balanced by the inertia of the rigid-body motion
                it causes, the prestress of a free body; or the index of an interface of the Hurty-Craig-Bampton modes
                of modeBasis, whose nodes are clamped
            numberOfIntegrationPoints, enforceFullIntegration: as in ComputeMassAndStiffnessMatrices

        Returns:
            :dict: also stored as fem.geometricStiffening, and saved with the file: 'loadCases', 'matrices' (k x m x m),
            'support', 'basisColumns' (m), 'outsideBasis' (per load parameter the mass-weighted part of u_k outside
            the span of the basis); a new modeBasis clears it

        Example:
            fem.ComputeHurtyCraigBamptonModes([interface0, interface1], 8, frame='none')
            fem.ComputeInertiaReliefModes(fem.GetInertiaLoadVectors(['omegaSquared'])[:, 2]) #rotation about z
            stiffening = fem.ComputeGeometricStiffeningMatrices()
            Psi = fem.modeBasis['matrix']
            Kz = Psi.T @ fem.GetStiffnessMatrix() @ Psi + Omega**2*stiffening['matrices'][2]
        """
        from .CMS import _InertiaRelief
        where = 'FEMmodel.ComputeGeometricStiffeningMatrices'
        if 'matrix' not in self.modeBasis:
            raise ValueError(where + ': no modeBasis; compute the modes first')
        if isinstance(loadCases, str):
            loadCases = [loadCases]
        Psi = np.asarray(self.modeBasis['matrix'], dtype=float)
        M = self.GetMassMatrix(sparse=True)
        K = self.GetStiffnessMatrix(sparse=True)
        loads = self.GetInertiaLoadVectors(loadCases)
        support = self._SupportOfBasis(support, where)
        U = np.zeros(loads.shape)
        if isinstance(support, str):
            R = self.GetRigidBodyDirections()
            MR = M @ R
            balanced = loads - MR @ np.linalg.solve(R.T @ MR, R.T @ loads)
            #a uniform acceleration is balanced by the rigid-body inertia alone: no prestress
            deforming = [j for j in range(loads.shape[1]) if cMath.norm(balanced[:, j]) > 1e-12*cMath.norm(loads[:, j])]
            if len(deforming):
                U[:, deforming] = _InertiaRelief(K, M, R, loads[:, deforming], self._TieRows(np.arange(K.shape[0]), where),
                                                 self._NodePositions('ComputeGeometricStiffeningMatrices'), where)
        else:
            U = self._FixedStaticResponse(loads, self.modeBasis['interfaceNodes'][support], where)
        (SC, mbs) = self._TemporarySolidSystem(self._MaterialRegions(material, 'ComputeGeometricStiffeningMatrices'),
                                               linearKinematics=False, numberOfIntegrationPoints=numberOfIntegrationPoints,
                                               enforceFullIntegration=enforceFullIntegration)
        matrices = []
        for u in U.T:
            reduced = Psi.T @ (self._GeometricStiffness(mbs, u) @ Psi)
            matrices.append(0.5*(reduced + reduced.T))
        #the part of each static response outside the span of the basis, mass-weighted
        MPsi = np.asarray(M @ Psi)
        inside = Psi @ np.linalg.solve(Psi.T @ MPsi, MPsi.T @ U)
        norms = np.sqrt(np.maximum(np.sum(U*(M @ U), axis=0), 1e-300))
        outside = np.sqrt(np.maximum(np.sum((U - inside)*(M @ (U - inside)), axis=0), 0.))/norms
        outside[np.sum(np.abs(U), axis=0) == 0.] = 0.
        #a warning if the basis has the centrifugal deformation of no axis (#4021); a rotor needs that of its axis only
        if 'omegaSquared' in loadCases:
            first = sum(len(_inertiaLoadCases[case]) for case in loadCases[:list(loadCases).index('omegaSquared')])
            if np.min(outside[first:first + 3]) > 1e-2:
                remedy = ('fem.ComputeInertiaReliefModes(fem.GetInertiaLoadVectors()[:, axis])' if support == 'inertiaRelief'
                          else 'fem.ComputeStaticResponseModes(fem.GetInertiaLoadVectors()[:, axis], interfaceNodes)')
                exu.diagnostics.Warn('FEM.geometricStiffeningBasis', where + ': modeBasis lacks the centrifugal deformation '
                                     'of every axis (' + ', '.join(str(round(100*part, 1)) + '%' for part in outside[first:first + 3])
                                     + ' of the static responses to omega1^2, omega2^2, omega3^2 outside its span), so the reduced '
                                     'body misses the stretch and its stresses; add the one of the axis of rotation before by '
                                     + remedy + ' (outsideBasis of the result)')
        self.geometricStiffening = {'loadCases': list(loadCases), 'matrices': np.array(matrices).reshape(-1, Psi.shape[1], Psi.shape[1]),
                                    'support': support, 'basisColumns': Psi.shape[1], 'outsideBasis': outside}
        return self.geometricStiffening

    #%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    def _SupportOfBasis(self, support, where):
        """the support of the static states: None follows the frame of modeBasis (the first interface clamped for
        frame='firstInterface', else inertia relief), 'inertiaRelief' or the index of an interface of modeBasis"""
        if support is None:
            return 0 if self.modeBasis.get('frame', 'none') == 'firstInterface' else 'inertiaRelief'
        if isinstance(support, str):
            if support != 'inertiaRelief':
                raise ValueError(where + ": support must be None, 'inertiaRelief' or the index of an interface")
            return support
        interfaceNodes = self.modeBasis.get('interfaceNodes', [])
        if not 0 <= int(support) < len(interfaceNodes):
            raise ValueError(where + ': support ' + str(support) + ' is no index of the interfaces of the Hurty-Craig-Bampton '
                             'modes of modeBasis (' + str(len(interfaceNodes)) + ' interfaces)')
        return int(support)

    def _CentrifugalStaticStates(self, mbs, speeds, rotationAxis, support, tolerance, where, verbose):
        """the nonlinear static states u0 of the mesh spinning with each speed about the axis through the origin, n x S:
        f_int(u) = Omega^2 M P (X + u), P the projection normal to the axis, the centrifugal load at the deformed
        position, as LoadDistributed of type FrameMotion; the interface support clamped, or inertia relief by the six
        rows R^T M u = 0 and their multipliers; Newton's method on K_T(u) - Omega^2 M P, continued in Omega^2 from the
        state of the previous speed, the step halved where it fails"""
        from scipy import sparse
        from scipy.sparse.linalg import splu
        M = self.GetMassMatrix(sparse=True)
        n = M.shape[0]
        normal = np.ones(3)
        normal[rotationAxis] = 0.
        MP = sparse.csr_matrix(M @ sparse.diags(np.tile(normal, n//3)))
        load = MP @ np.array(self.GetNodePositionsAsArray(), dtype=float).ravel() #of the unit speed at the reference
        if cMath.norm(load) == 0.:
            raise ValueError(where + ': the mesh has no centrifugal load about the axis ' + str(rotationAxis))
        if support == 'inertiaRelief':
            (free, C) = (np.arange(n), sparse.csr_matrix((M @ self.GetRigidBodyDirections()).T))
        else:
            fixed = [3*int(node) + i for node in self.modeBasis['interfaceNodes'][support] for i in range(3)]
            (free, C) = (np.delete(np.arange(n), fixed), None)
        current = exu.ConfigurationType.Current
        settings = exu.SimulationSettings() #an evaluation solver of the residual, sparse, without files
        settings.solution.file.write = False
        settings.solution.sensors.active = False
        settings.staticSolver.verboseMode = 0
        settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
        solver = exu.MainSolverStatic()
        solver.InitializeSolver(mbs, settings)
        q0 = np.array(mbs.systemData.GetODE2Coordinates(current))

        def Residual(u, speedSquared): #f_int(u) - f_cf(u); the temporary system has no loads, its ODE2 RHS is -f_int
            mbs.systemData.SetODE2Coordinates(q0 + u, configuration=current)
            solver.ComputeODE2RHS(mbs)
            return -np.array(solver.GetSystemResidual())[:n] - speedSquared*(load + MP @ u)

        def Solve(speedSquared, u): #Newton's method; None if it does not converge
            (scale, multipliers) = (speedSquared*cMath.norm(load), np.zeros(0 if C is None else C.shape[0]))
            for iteration in range(25):
                r = Residual(u, speedSquared)
                error = cMath.norm((r if C is None else r + C.T @ multipliers)[free])/scale
                if verbose:
                    exu.Print(where + ': Omega^2 =', speedSquared, ', iteration', iteration, ', residual', error)
                if error <= tolerance:
                    return u
                if not np.isfinite(error) or (iteration > 3 and error > 1.):
                    return None
                J = self._TangentStiffness(mbs, u) - speedSquared*MP
                du = np.zeros(n)
                if C is None:
                    du[free] = splu(sparse.csc_matrix(J[free][:, free])).solve(-r[free])
                else: #the rows R^T M scaled to the size of the stiffness
                    c = np.max(np.abs(J.diagonal()))/np.max(np.abs(C))
                    x = splu(sparse.bmat([[J, c*C.T], [c*C, None]], format='csc')).solve(-np.r_[r, c*(C @ u)])
                    (du, multipliers) = (x[:n], c*x[n:])
                u = u + du
                if iteration > 0 and cMath.norm(du) <= tolerance*cMath.norm(u): #a small prestress: the residual
                    return u                                                           #at the round-off of the stresses
            return None

        states = np.zeros((n, len(speeds)))
        (u, done) = (np.zeros(n), 0.)
        try:
            for s in np.argsort(speeds):
                target = speeds[s]**2
                step = target - done
                while done < target:
                    speedSquared = min(done + step, target)
                    state = Solve(speedSquared, u*(speedSquared/done) if done > 0. else u)
                    if state is None:
                        step *= 0.5
                        if step < 1e-4*target:
                            raise ValueError(where + ': no static state found at the speed ' + str(np.sqrt(speedSquared))
                                             + ' (Newton does not converge); the load may exceed the stability of the support')
                        continue
                    (u, done) = (state, speedSquared)
                states[:, s] = u
        finally:
            mbs.systemData.SetODE2Coordinates(q0, configuration=current)
        return states

    #%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    def ComputeParametricStiffeningMatrices(self, speeds, material=None, rotationAxis=2, support=None, basisFunction=None,
                                            numberOfModes=None, numberOfIntegrationPoints=0, enforceFullIntegration=False,
                                            tolerance=1e-10, verbose=False, degree=2):
        """the reduced stiffness of the mesh spinning about a global axis at large prestress, fitted over the speed as
        a polynomial of p = (Omega/Omega_ref)^2, Kbar(p) = Kbar_0 + p Kbar_1 + ... + p^d Kbar_d, d the degree and
        Omega_ref the largest speed: for each speed Omega_s the nonlinear static centrifugal state u0(Omega_s) of the
        mesh, with the centrifugal load at the deformed position and the support of the basis, and the tangent
        stiffness K_T(u0(Omega_s)) there without the spin softening, projected on the mode basis; Kbar_0 is the reduced
        linear stiffness and Kbar_1, ..., Kbar_d the least-squares fit of
        (Kbar_T(Omega_s) - Kbar_0)/p_s = Kbar_1 + p_s Kbar_2 + ... + p_s^(d-1) Kbar_d; the higher terms measure the
        nonlinearity of the prestress in the speed, which a small prestress does not have - then Kbar_1/Omega_ref^2 is
        the geometric stiffening matrix of the axis of ComputeGeometricStiffeningMatrices -, and one speed gives the
        secant Kbar_1 = Kbar_T(Omega_1) - Kbar_0, the higher terms zero; the static offset f(p) = f_1 p + ... + f_d p^d
        is fitted the same way from f_s = Kbar(p_s) q0_s - Psi^T f_int(u0(Omega_s)), q0_s the reduced static state
        and f_int the internal forces of the mesh, so that the reduced elastic force Kbar(p) q - f(p) is that of the
        mesh at the static state; the spin softening and the gyroscopic terms
        come from the kinetic energy, as in the reduced body; the static states are added to modeBasis where they are
        not in its span (to 1e-4 of their size) - for a basis with the rigid body motions (frame 'none') also their
        small rotations, the rigid motions of the deformed mesh, which keeps them zero modes -, and with basisFunction
        the basis is the global one of the bases of the tangents of all speeds; the reference stays the undeformed mesh; the tangent comes from a temporary system
        of the solid elements with nonlinear kinematics (CreateSolidFEM, all element types)

        Args:
            speeds: the speeds Omega_s in rad/s at which the static states and tangents are computed, a list of
                distinct positive values, e.g. three up to the largest speed of the model; one speed gives the secant
            material: the material as in ComputeMassAndStiffnessMatrices; None: the materials stored (SetMaterial)
            rotationAxis: the axis of rotation, 0, 1 or 2 for x, y, z, through the origin of the mesh
            support: of the static states, as in ComputeGeometricStiffeningMatrices: None from the frame of the basis -
                the first interface clamped for Hurty-Craig-Bampton modes with frame='firstInterface' (blades, arms),
                inertia relief otherwise (rotors, free bodies; the six mean-axis conditions R^T M u = 0);
                'inertiaRelief' or the index of an interface of the Hurty-Craig-Bampton modes of modeBasis
            basisFunction: None: modeBasis is the basis, the static states added; or a function basisFunction(fem) that
                computes modeBasis from the stiffness matrix of fem, e.g. lambda fem: fem.ComputeHurtyCraigBamptonModes(
                interfaces, 8, frame='firstInterface'): it is called with the linear stiffness and with the tangent of
                each speed, and the global basis is the leading part of the singular value decomposition of all these
                modes, each normalized by the mass matrix and weighted by 1/omega, omega^2 its Rayleigh quotient in the
                stiffness of its speed (the rigid body motions kept exactly if the first basis has them), with the static
                states added; the modes of a large prestress change with the speed, and a basis of the linear stiffness
                alone may miss them by percents
            numberOfModes: with basisFunction, the number of modes of the global basis before the static states are
                added; None: that of the basis of the linear stiffness
            numberOfIntegrationPoints, enforceFullIntegration: as in ComputeMassAndStiffnessMatrices
            tolerance: of Newton's method for the static states, of the residual relative to the centrifugal load or
                of the correction relative to the state
            verbose: if True, the residuals of Newton's method and the size of the basis are printed
            degree: the degree d of the polynomial in p, at least 1; with fewer speeds S than d the terms above S are
                zero

        Returns:
            :dict: also stored as fem.parametricStiffening, and saved with the file: 'rotationAxis', 'speeds',
            'degree' (d), 'referenceSpeed' (Omega_ref), 'matrices' (d+1 x m x m: Kbar_0, ..., Kbar_d), 'offsets'
            (d+1 x m: f_0 = 0, f_1, ..., f_d), 'support', 'basisColumns' (m), 'staticStates' (the displacements u0
            of the mesh, n x S, one column per speed), 'reducedStaticStates' (q0, m x S, their mass-weighted
            projection on the basis), 'fitError' (per speed the relative error of the fit of the stiffening
            Kbar_T(Omega_s) - Kbar_0), 'offsetFitError' (per speed the relative error of the fit of f_s), 'addedModes'
            (the number of columns of the static states added to the basis); a new modeBasis clears it

        Example:
            root = fem.GetNodesInPlane([0, 0, 0], [1, 0, 0])
            fem.ComputeHurtyCraigBamptonModes([fem.GetInterface(root)], 6, frame='firstInterface')
            fem.ComputeStaticResponseModes(fem.GetInertiaLoadVectors()[:, 2], root) #the stretch of a rotation about z
            stiffening = fem.ComputeParametricStiffeningMatrices([200, 400, 600])
            p = (Omega/stiffening['referenceSpeed'])**2
            Kbar = sum(p**k*K for (k, K) in enumerate(stiffening['matrices'])) #the stiffness of the reduced body at the speed Omega
        """
        where = 'FEMmodel.ComputeParametricStiffeningMatrices'
        speeds = np.array(speeds, dtype=float).ravel()
        if len(speeds) == 0 or np.any(speeds <= 0.) or len(np.unique(speeds)) != len(speeds):
            raise ValueError(where + ': speeds must be distinct positive values, at least one; got ' + str(list(speeds)))
        if rotationAxis not in (0, 1, 2):
            raise ValueError(where + ': rotationAxis must be 0, 1 or 2')
        if int(degree) != degree or degree < 1:
            raise ValueError(where + ': degree must be an integer of at least 1; got ' + str(degree))
        degree = int(degree)
        if self.ties:
            raise ValueError(where + ': the mesh has ties of TieSurfaces, which the temporary system does not contain')
        regions = self._MaterialRegions(material, 'ComputeParametricStiffeningMatrices')
        if basisFunction is not None:
            basisFunction(self)
        if 'matrix' not in self.modeBasis:
            raise ValueError(where + ': no modeBasis; compute the modes first')
        basis = dict(self.modeBasis)
        Psi = np.asarray(basis['matrix'], dtype=float)
        support = self._SupportOfBasis(support, where)
        (SC, mbs) = self._TemporarySolidSystem(regions, linearKinematics=False, numberOfIntegrationPoints=numberOfIntegrationPoints,
                                               enforceFullIntegration=enforceFullIntegration)
        states = self._CentrifugalStaticStates(mbs, speeds, rotationAxis, support, tolerance, where, verbose)
        tangentZero = self._TangentStiffness(mbs, 0.*states[:, 0])
        tangents = [self._TangentStiffness(mbs, u) for u in states.T]
        M = self.GetMassMatrix(sparse=True)

        def Outside(A, B): #the part of the columns B mass-orthogonal to the span of A
            MA = np.asarray(M @ A)
            return B - A @ np.linalg.solve(A.T @ MA, MA.T @ B)

        def LeadingSpan(A, count, threshold=0.): #the leading directions of the columns of A, mass-orthonormal
            [values, vectors] = np.linalg.eigh(A.T @ np.asarray(M @ A))
            order = np.argsort(values)[::-1][:count]
            order = order[values[order] > threshold**2]
            return (A @ vectors[:, order])/np.sqrt(values[order])

        R = self.GetRigidBodyDirections()
        rigid = Outside(Psi, R)
        rigidInBasis = np.max(np.sum(rigid*np.asarray(M @ rigid), axis=0)/np.sum(R*np.asarray(M @ R), axis=0)) < 1e-16
        changed = basisFunction is not None
        if basisFunction is not None:
            (stiffness, bases) = (self.stiffnessMatrix, [Psi])
            try:
                for KT in tangents:
                    self.stiffnessMatrix = KT
                    basisFunction(self)
                    bases.append(np.asarray(self.modeBasis['matrix'], dtype=float))
            finally:
                self.stiffnessMatrix = stiffness
            count = Psi.shape[1] if numberOfModes is None else int(numberOfModes)
            #each mode normalized by its mass and weighted by 1/omega, omega^2 its Rayleigh quotient in the stiffness of its speed:
            #the low modes of every speed dominate the decomposition
            weighted = []
            for (modes, KT) in zip(bases, [self.GetStiffnessMatrix(sparse=True)] + tangents):
                masses = np.sum(modes*np.asarray(M @ modes), axis=0)
                omegaSquared = np.abs(np.sum(modes*np.asarray(KT @ modes), axis=0))/masses
                omegaSquared = np.maximum(omegaSquared, 1e-6*np.max(omegaSquared))
                weighted.append(modes/np.sqrt(masses*omegaSquared))
            columns = np.hstack(weighted)
            if rigidInBasis:
                Psi = np.hstack([R, LeadingSpan(Outside(R, columns), count - R.shape[1])]) #the rigid motions exactly
            else:
                Psi = LeadingSpan(columns, count)
        #the static states outside the span of the basis
        size = np.sqrt(np.max(np.sum(states*np.asarray(M @ states), axis=0)))
        shapes = states
        if rigidInBasis: #the rigid motions of the deformed mesh, the rotations of the states, for the zero modes
            shapes = np.hstack([states] + [np.cross(np.eye(3)[k], states.T.reshape(len(speeds), -1, 3)).reshape(len(speeds), -1).T
                                           for k in range(3)])
        added = LeadingSpan(Outside(Psi, shapes), shapes.shape[1], 1e-4*size)
        if added.shape[1] or changed:
            Psi = np.hstack([Psi, added])
            Psi = Psi/np.max(np.abs(Psi), axis=0)
        m = Psi.shape[1]

        def Project(A):
            reduced = Psi.T @ np.asarray(A @ Psi)
            return 0.5*(reduced + reduced.T)
        K0 = Project(self.GetStiffnessMatrix(sparse=True))
        referenceSpeed = np.max(speeds)
        p = (speeds/referenceSpeed)**2 #the scaled variable of the polynomial, in (0, 1]: a well conditioned fit
        nFit = min(degree, len(speeds)) #the terms 1..nFit fitted, the higher ones zero
        powers = p[:, None]**np.arange(nFit) #(Kbar_T(p_s) - Kbar_0)/p_s = sum_k p_s^(k-1) Kbar_k

        def Fit(values): #the coefficients 1..degree of the polynomial through zero of the rows of values (S x ...)
            slopes = (values/p.reshape((-1,) + (1,)*(values.ndim - 1))).reshape(len(speeds), -1)
            coefficients = np.zeros((degree, slopes.shape[1]))
            coefficients[:nFit] = np.linalg.lstsq(powers, slopes, rcond=None)[0]
            return coefficients.reshape((degree,) + values.shape[1:])

        def Evaluate(coefficients, ps): #the polynomial through zero of the coefficients 1..degree at ps
            return sum(ps**(k + 1)*C for (k, C) in enumerate(coefficients))

        def FitErrors(values, coefficients):
            return np.array([cMath.norm(np.ravel(values[s] - Evaluate(coefficients, ps)))/max(cMath.norm(np.ravel(values[s])), 1e-300)
                             for (s, ps) in enumerate(p)])
        stiffening = np.array([Project(KT - tangentZero) for KT in tangents]) #the tangent of each speed less the linear one
        Kfit = Fit(stiffening)
        fitError = FitErrors(stiffening, Kfit)
        #the static offset: the reduced elastic force Kbar(p) q - f(p) is Psi^T f_int(u0) at the reduced static state q0
        MPsi = np.asarray(M @ Psi)
        reducedStates = np.linalg.solve(Psi.T @ MPsi, MPsi.T @ states)
        forces = self._InternalForces(mbs, states)
        offsetValues = np.array([(K0 + Evaluate(Kfit, ps)) @ reducedStates[:, s] - Psi.T @ forces[:, s] for (s, ps) in enumerate(p)])
        offsets = Fit(offsetValues)
        offsetFitError = FitErrors(offsetValues, offsets)
        if added.shape[1] or changed:
            self.modeBasis = dict(basis, matrix=Psi) #clears the stiffening matrices of the former basis
        self.parametricStiffening = {'rotationAxis': rotationAxis, 'speeds': speeds, 'degree': degree, 'referenceSpeed': referenceSpeed,
                                     'matrices': np.concatenate([[K0], Kfit]), 'offsets': np.concatenate([np.zeros((1, m)), offsets]),
                                     'support': support, 'basisColumns': m, 'staticStates': states,
                                     'reducedStaticStates': reducedStates, 'fitError': fitError, 'offsetFitError': offsetFitError,
                                     'addedModes': added.shape[1]}
        if verbose:
            exu.Print(where + ': a basis of', m, 'modes,', added.shape[1], 'of them of the static states; fit error', fitError,
                      '; of the offset', offsetFitError)
        return self.parametricStiffening
