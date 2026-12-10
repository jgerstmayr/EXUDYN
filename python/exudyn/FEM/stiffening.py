#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  The geometric stiffening of reduced bodies (the mixin _StiffeningMixin of FEMmodel): the unit inertia loads
#           of a moving frame, their static responses, and the geometric stiffness of these prestresses projected on the
#           mode basis; the tangent of the mesh at a displacement from a temporary system of CreateSolidFEM, for all
#           element types.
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
        if support is None:
            support = 0 if self.modeBasis.get('frame', 'none') == 'firstInterface' else 'inertiaRelief'
        U = np.zeros(loads.shape)
        if isinstance(support, str):
            if support != 'inertiaRelief':
                raise ValueError(where + ": support must be None, 'inertiaRelief' or the index of an interface")
            R = self.GetRigidBodyDirections()
            MR = M @ R
            balanced = loads - MR @ np.linalg.solve(R.T @ MR, R.T @ loads)
            #a uniform acceleration is balanced by the rigid-body inertia alone: no prestress
            deforming = [j for j in range(loads.shape[1]) if cMath.norm(balanced[:, j]) > 1e-12*cMath.norm(loads[:, j])]
            if len(deforming):
                U[:, deforming] = _InertiaRelief(K, M, R, loads[:, deforming], self._TieRows(np.arange(K.shape[0]), where),
                                                 self._NodePositions('ComputeGeometricStiffeningMatrices'), where)
        else:
            interfaceNodes = self.modeBasis.get('interfaceNodes', [])
            if not 0 <= int(support) < len(interfaceNodes):
                raise ValueError(where + ': support ' + str(support) + ' is no index of the interfaces of the Hurty-Craig-Bampton '
                                 'modes of modeBasis (' + str(len(interfaceNodes)) + ' interfaces)')
            U = self._FixedStaticResponse(loads, interfaceNodes[int(support)], where)
            support = int(support)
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
