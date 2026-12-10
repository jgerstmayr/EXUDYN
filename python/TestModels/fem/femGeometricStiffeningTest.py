#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The geometric stiffening matrices of reduced bodies (FEMmodel.ComputeGeometricStiffeningMatrices): (1) the
#           unit inertia loads of GetInertiaLoadVectors against the resultant forces of the centrifugal field, the
#           angular and the translational acceleration of a block; (2) a blade of HEX20 clamped at its root, reduced by
#           Hurty-Craig-Bampton modes in the frame of the root, spinning about z: the flapwise bending frequency
#           rises as omega^2 = omega0^2 + S Omega^2 with the Southwell coefficient S of an Euler-Bernoulli beam
#           (1.193), and follows the full mesh with its own geometric stiffness (the basis of all coordinates); a new
#           modeBasis clears the matrices; (3) a rotor of CreateRotorMesh with a disk, free, its modes with the rigid
#           motions (frame none) and the inertia-relief mode of the rotation about z: the centrifugal deformation
#           in the span of the basis, and the umbrella mode of the disk rising by 3 percent at 1500 rad/s in the
#           frame turning with the rotor (Southwell S of about 1). The result is the number of failed checks plus
#           the Southwell coefficients of the blade and of the umbrella mode.
#
# Author:   Johannes Gerstmayr
# Date:     2026-12-10
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
from exudyn.FEM import FEMmodel
import numpy as np
import scipy.linalg
import scipy.sparse as sparse
import scipy.sparse.linalg

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('femGeometricStiffeningTest: FAILED: ' + message)
        failed += 1

(rho, E, nu) = (7800., 2.1e11, 0.3)
steel = MaterialSolidBasic(density=rho, youngsModulus=E, poissonsRatio=nu) #St. Venant-Kirchhoff: the derivative is exact

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) the unit inertia loads of a block [0, L] x [-b/2, b/2] x [-h/2, h/2]: the resultant forces of the fields
(L, b, h) = (1.0, 0.1, 0.02)
fem = FEMmodel()
fem.CreateBlockMesh(size=[L, b, h], divisions=[20, 2, 1], elementType='Hex20', transformation=exu.HT(translation=[0, -b/2, -h/2]))
fem.ComputeMassAndStiffnessMatrices(steel, enforceFullIntegration=True)
loads = fem.GetInertiaLoadVectors(['omegaSquared', 'angularAcceleration', 'acceleration'])
resultants = np.array([loads[:, k].reshape(-1, 3).sum(axis=0) for k in range(loads.shape[1])])
(m, c) = (rho*L*b*h, np.array([L/2, 0, 0]))
expected = m*np.array([[0, c[1], c[2]], [c[0], 0, c[2]], [c[0], c[1], 0], [-c[1], -c[0], 0], [0, -c[2], -c[1]], [-c[2], 0, -c[0]],
                       -np.cross([1, 0, 0], c), -np.cross([0, 1, 0], c), -np.cross([0, 0, 1], c),
                       [-1, 0, 0], [0, -1, 0], [0, 0, -1]])
Check(loads.shape == (fem.NumberOfCoordinates(), 12) and np.max(np.abs(resultants - expected)) < 1e-12*m,
      'the resultant forces of the unit inertia loads')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) the blade clamped at x = 0, spinning about z: flapwise bending along z, no spin softening along the axis
root = fem.GetNodesInPlane([0, 0, 0], [1, 0, 0])
fem.ComputeHurtyCraigBamptonModes([fem.GetInterface(root)], 6, frame='firstInterface')
#the stretch of the blade, the static response to omega3^2 with the root clamped, added to the basis
nC = fem.NumberOfCoordinates()
free = np.delete(np.arange(nC), [3*node + i for node in root for i in range(3)])
stretch = np.zeros(nC)
stretch[free] = scipy.sparse.linalg.spsolve(fem.GetStiffnessMatrix()[free][:, free].tocsc(), loads[free, 2])
fem.modeBasis = dict(fem.modeBasis, matrix=np.column_stack([fem.modeBasis['matrix'], stretch/np.max(np.abs(stretch))]))
stiffening = fem.ComputeGeometricStiffeningMatrices(enforceFullIntegration=True) #support: the root clamped
Check(stiffening['support'] == 0 and stiffening['matrices'].shape == (6, 7, 7) and stiffening['outsideBasis'][2] < 1e-8,
      'the support, the size of the matrices and the stretch in the basis')
Psi = fem.modeBasis['matrix']
(Mr, Kr) = (Psi.T @ fem.GetMassMatrix() @ Psi, Psi.T @ fem.GetStiffnessMatrix() @ Psi)
def Flapwise(M, K, Kg, speed):
    """the lowest eigenvalue omega^2 of the blade at speed, its flapwise bending"""
    return scipy.linalg.eigh(K + speed**2*Kg, M, eigvals_only=True)[0]
speed = 30.
(w0, w1) = (Flapwise(Mr, Kr, stiffening['matrices'][2], 0.), Flapwise(Mr, Kr, stiffening['matrices'][2], speed))
southwellBlade = (w1 - w0)/speed**2
exu.Print('femGeometricStiffeningTest: blade flapwise', np.sqrt(w0)/(2*np.pi), 'Hz, Southwell coefficient', southwellBlade)
Check(abs(southwellBlade/1.1927 - 1) < 0.015, 'the Southwell coefficient of the blade against the Euler-Bernoulli beam')

#the full mesh, its own geometric stiffness through a basis of the free coordinates, the root clamped as before
fem.modeBasis = {'matrix': np.eye(nC)[:, free], 'type': 'free coordinates', 'interfaceNodes': [root]}
Check(fem.geometricStiffening == {}, 'a new modeBasis clears the geometric stiffening')
fullStiffening = fem.ComputeGeometricStiffeningMatrices(support=0, enforceFullIntegration=True)
(M, K) = (fem.GetMassMatrix()[free][:, free].toarray(), fem.GetStiffnessMatrix()[free][:, free].toarray())
(f0, f1) = (Flapwise(M, K, fullStiffening['matrices'][2], 0.), Flapwise(M, K, fullStiffening['matrices'][2], speed))
Check(abs(np.sqrt(w1/f1) - 1) < 1e-4 and abs((w1 - w0)/(f1 - f0) - 1) < 1e-3,
      'the reduced blade against the full mesh: ' + str([np.sqrt(w1/f1) - 1, (w1 - w0)/(f1 - f0) - 1]))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) a free rotor: shaft radius 0.025, a disk of radius 0.15 and thickness 0.015, the modes with the rigid motions
sections = [(0, 0.04, 0.025, 'bearing0', 1), (0.04, 0.25, 0.025, 'shaft0', 3), (0.25, 0.265, 0.15, 'disk', 1),
            (0.265, 0.76, 0.025, 'shaft1', 6), (0.76, 0.8, 0.025, 'bearing1', 1)]
contour = [{'axialRange': [z0, z1], 'radius': r, 'name': name, 'axialDivisions': n} for (z0, z1, r, name, n) in sections]
rotor = FEMmodel()
rotor.CreateRotorMesh(contour, circumferentialDivisions=8, radialDivisions=1, elementType='Hex20')
rotor.ComputeMassAndStiffnessMatrices(steel)
interfaces = [rotor.GetInterface(rotor.GetNodeSet(name + '.outer')) for name in ['bearing0', 'bearing1']]
rotor.ComputeHurtyCraigBamptonModes(interfaces, 8, frame='none')
rotor.ComputeInertiaReliefModes(rotor.GetInertiaLoadVectors(['omegaSquared'])[:, 2]) #the stretch of the rotation about z
stiffening = rotor.ComputeGeometricStiffeningMatrices() #support: inertia relief, from the frame none
Check(stiffening['support'] == 'inertiaRelief' and stiffening['outsideBasis'][2] < 1e-8,
      'the centrifugal deformation about z in the span of the basis: ' + str(stiffening['outsideBasis']))
Psi = rotor.modeBasis['matrix']
Mperp = sparse.kron(sparse.eye(rotor.NumberOfNodes()), sparse.diags([1., 1., 0.])) @ rotor.GetMassMatrix() #spin softening
(Mr, Kr, Mpr) = (Psi.T @ rotor.GetMassMatrix() @ Psi, Psi.T @ rotor.GetStiffnessMatrix() @ Psi, Psi.T @ Mperp @ Psi)
def Umbrella(speed, Kg):
    """omega^2 of the umbrella mode of the disk: the lowest mode of the circumferential harmonic 0 above 500 Hz, of
    the stiffness of the turning frame without the gyroscopic coupling, which harmonic 0 does not have"""
    (values, V) = scipy.linalg.eigh(Kr + speed**2*(Kg - Mpr), Mr)
    n = rotor.GetCircumferentialHarmonics(Psi @ V)[0]
    return values[(n == 0) & (values > (2*np.pi*500)**2)][0]
speed = 1500.
(u0, u1, uLinear) = (Umbrella(0., stiffening['matrices'][2]), Umbrella(speed, stiffening['matrices'][2]), Umbrella(speed, 0*Mpr))
southwellUmbrella = (u1 - u0)/speed**2
exu.Print('femGeometricStiffeningTest: umbrella mode', np.sqrt(u0)/(2*np.pi), 'Hz, rising by', np.sqrt(u1/u0) - 1,
          'at 1500 rad/s, Southwell coefficient', southwellUmbrella)
Check(abs(np.sqrt(uLinear/u0) - 1) < 1e-3, 'the umbrella mode without stiffening constant')
Check(0.025 < np.sqrt(u1/u0) - 1 < 0.04, 'the umbrella mode rising with the speed')

result = failed + southwellBlade + southwellUmbrella
exu.Print('solution of femGeometricStiffeningTest=', result)
exu.sys['testResult'] = result
exu.sys['testTolerance'] = 1e-9 #the derivative of the tangent by a central difference
