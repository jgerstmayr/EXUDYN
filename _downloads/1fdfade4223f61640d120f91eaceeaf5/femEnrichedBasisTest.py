#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The enriched basis of a geometrically nonlinear reduced body (FEMmodel.ComputeModalDerivatives,
#           ComputeNonlinearSnapshots, EnrichBasis): a TET10 cantilever 1 x 0.1 x 0.1 of St. Venant-Kirchhoff material,
#           clamped at x = 0, reduced by six eigenmodes with the root clamped; static large deflections under a tip
#           load of 100 (linear deflection 0.4, nonlinear 0.345 with a shortening of 0.075) at 30 degrees in the y-z
#           plane and along z with an axial load, by the full mesh and by the full nonlinear force projected on the
#           basis (Galerkin); the error of the tip displacement of the linear basis (84 percent, it lacks the
#           shortening), with the modal derivatives of the lowest four modes appended (0.55 percent), and with the
#           nonlinear snapshots of tip loads along y, z and at 45 degrees as well (0.05 percent); the existing columns
#           unchanged, the new ones mass-orthonormal; the modal derivatives symmetric and against the second-order part
#           of static solutions; the warning for snapshots by inertia relief, which move the clamped root; the
#           snapshots of a turned interface with the second-order rigid motion; the modal derivatives of a free body by
#           inertia relief, the mean-axis conditions kept. The result is the number of failed checks plus the three
#           errors.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-12
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
import exudyn.cMath as cMath
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
from exudyn.FEM import FEMmodel, HCBstaticModeSelection
from exudyn.FEM.nonlinear import MeshEvaluator
import numpy as np
from scipy.sparse.linalg import splu

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('femEnrichedBasisTest: FAILED: ' + message)
        failed += 1

material = MaterialSolidBasic(density=1000, youngsModulus=1e7, poissonsRatio=0.3) #St. Venant-Kirchhoff
fem = FEMmodel()
fem.CreateBlockMesh(size=[1, 0.1, 0.1], divisions=[10, 1, 1], elementType='Tet10')
fem.ComputeMassAndStiffnessMatrices(material)
M = fem.GetMassMatrix()
n = fem.NumberOfCoordinates()
root = fem.GetNodesInPlane([0, 0, 0], [1, 0, 0])
tip = fem.GetNodesInPlane([1, 0, 0], [1, 0, 0])
weights = fem.GetNodeWeightsFromSurfaceAreas(tip)
tipRows = 3*np.array(tip)[:, None] + np.arange(3)
free = np.delete(np.arange(n), (3*np.array(root)[:, None] + np.arange(3)).ravel())
evaluator = MeshEvaluator(fem, material)

def TipLoad(force):
    """the force (3 values) distributed to the tip nodes by their weights"""
    F = np.zeros(n)
    F[tipRows] = np.outer(weights, force)
    return F

def TipDisplacement(u):
    return weights @ u[tipRows]

def StaticFull(F, steps=4):
    """the static state of the full mesh, root clamped, by Newton's method in load steps"""
    u = np.zeros(n)
    for s in range(1, steps + 1):
        for iteration in range(20):
            r = evaluator.InternalForces(u) - s/steps*F
            if cMath.norm(r[free]) < 1e-11*cMath.norm(F):
                break
            u[free] -= splu(evaluator.TangentStiffness(u)[free][:, free].tocsc()).solve(r[free])
    return u

def StaticReduced(Psi, F, steps=4):
    """the static state of the reduced body with the full nonlinear force projected on the basis Psi (Galerkin)"""
    q = np.zeros(Psi.shape[1])
    for s in range(1, steps + 1):
        for iteration in range(20):
            r = Psi.T @ (evaluator.InternalForces(Psi @ q) - s/steps*F)
            if cMath.norm(r) < 1e-11*cMath.norm(Psi.T @ F):
                break
            q -= np.linalg.solve(Psi.T @ (evaluator.TangentStiffness(Psi @ q) @ Psi), r)
    return Psi @ q

#the validation outside the training: the tip load at 30 degrees in the y-z plane, and along z with an axial load
validation = [TipLoad([0, 100*cMath.cos(np.pi/6), 100*cMath.sin(np.pi/6)]), TipLoad([-50, 0, 100])]
fullTips = [TipDisplacement(StaticFull(F)) for F in validation]

def Error(Psi):
    """the largest error of the tip displacement of the reduced body, relative to the full mesh"""
    return max(cMath.norm(TipDisplacement(StaticReduced(Psi, F)) - tipFull)/cMath.norm(tipFull)
               for (F, tipFull) in zip(validation, fullTips))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the linear basis: six eigenmodes with the root clamped, as Hurty-Craig-Bampton modes in the frame of the root
fem.ComputeHurtyCraigBamptonModes([root], 6, computationMode=HCBstaticModeSelection.RBE2, frame='firstInterface')
Psi0 = fem.modeBasis['matrix'].copy()
errorLinear = Error(Psi0)

#the modal derivatives of the lowest four modes, 10 pairs, the root clamped as in the basis
Theta = fem.ComputeModalDerivatives(modeIndices=[0, 1, 2, 3], tolerance=0)
Check(Theta.shape == (n, 10) and np.max(np.abs(Theta[3*np.array(root)])) == 0., 'the 10 pairs, zero at the clamped root')
Theta10 = fem.ComputeModalDerivatives(modeIndices=[1, 0], tolerance=0)[:, 1] #theta_10, the pair (0, 1) in the order 1, 0
Check(cMath.norm(Theta10 - Theta[:, 1]) < 1e-8*cMath.norm(Theta[:, 0]), 'theta_01 = theta_10') #round-off of the derivative of the tangent
#theta_00 is the second-order part of the static response to the load K_0 e psi_0: u(e) + u(-e) = e^2 theta_00 + O(e^4)
e = 0.01/np.max(np.abs(Psi0[:, 0]))
K0psi = fem.GetStiffnessMatrix() @ Psi0[:, 0]
U = fem.ComputeNonlinearSnapshots(loadVectors=np.column_stack([e*K0psi, -e*K0psi]), loadSteps=1)
secondOrder = (U[:, 0] + U[:, 1])/e**2
Check(cMath.norm(secondOrder - Theta[:, 0]) < 1e-3*cMath.norm(Theta[:, 0]),
      'theta_00 against the static solutions: ' + str(cMath.norm(secondOrder - Theta[:, 0])/cMath.norm(Theta[:, 0])))

added = fem.EnrichBasis(Theta)
Psi1 = fem.modeBasis['matrix'].copy()
Check(np.array_equal(Psi1[:, :6], Psi0), 'the existing columns unchanged')
Check(added.shape[1] == 10 and np.max(np.abs(added.T @ M @ added - np.eye(10))) < 1e-12
      and np.max(np.abs(Psi0.T @ M @ added)) < 1e-12*np.sqrt(np.max(np.abs(Psi0.T @ M @ Psi0))), 'the new columns mass-orthonormal')
errorDerivatives = Error(Psi1)

#and the nonlinear snapshots of tip loads along y, z and at 45 degrees, two load steps each, the root clamped as in the basis
warned = exu.diagnostics.warnings.counts.get('FEM.snapshotsMoveClampedInterface', 0)
U = fem.ComputeNonlinearSnapshots(loadVectors=np.column_stack([TipLoad([0, 100, 0]), TipLoad([0, 0, 100]), TipLoad([0, 50*np.sqrt(2), 50*np.sqrt(2)])]))
Check(U.shape == (n, 6) and exu.diagnostics.warnings.counts.get('FEM.snapshotsMoveClampedInterface', 0) == warned,
      'two snapshots of each load, no warning')
#without interfaces the load is balanced by inertia relief, which moves the clamped root: a warning
suppressWarnings = exu.config.suppressWarnings
exu.config.suppressWarnings = testIsActive
fem.ComputeNonlinearSnapshots(interfaces=[], loadVectors=TipLoad([0, 100, 0]), loadSteps=1)
exu.config.suppressWarnings = suppressWarnings
Check(exu.diagnostics.warnings.counts.get('FEM.snapshotsMoveClampedInterface', 0) == warned + 1,
      'the warning for snapshots that move the clamped root')
added = fem.EnrichBasis(U, tolerance=1e-4)
Psi2 = fem.modeBasis['matrix']
Check(np.array_equal(Psi2[:, :16], Psi1) and np.max(np.abs(Psi2.T @ M @ Psi2 - np.diag(np.diag(Psi2.T @ M @ Psi2)))) < 1e-12,
      'the snapshots appended, mass-orthogonal')
errorEnriched = Error(Psi2)
Check(fem.EnrichBasis(Psi0[:, :2] - 0.5*Theta[:, :2]).shape[1] == 0 and fem.modeBasis['matrix'].shape[1] == Psi2.shape[1],
      'shapes in the span of the basis not appended')
exu.Print('femEnrichedBasisTest: the error of the tip displacement, linear basis', errorLinear, ', with the modal derivatives',
          errorDerivatives, ', and the snapshots', errorEnriched)
Check(errorLinear > 0.5 and errorDerivatives < 1e-2 and errorEnriched < 1e-3, 'the error decreasing with the enriched basis')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the snapshots of the tip interface turned: the tip nodes moved rigidly with the second-order rotation, the root clamped
fem.ComputeHurtyCraigBamptonModes([root, tip], 4, computationMode=HCBstaticModeSelection.RBE2, frame='firstInterface')
U = fem.ComputeNonlinearSnapshots(amplitudes=[0.02, 0.3], pairs=False, loadSteps=1)
relative = fem.GetNodePositionsAsArray()[tip] - np.mean(fem.GetNodePositionsAsArray()[tip], axis=0)
rigid = relative @ (RotationVector2RotationMatrix([0, 0, -0.3]) - np.eye(3)).T #the path -theta_z
inner = np.delete(free, np.searchsorted(free, tipRows.ravel()))
Check(U.shape == (n, 12) and np.max(np.abs(U[tipRows, 11] - rigid)) < 1e-15 and np.max(np.abs(U[3*np.array(root), 11])) == 0.
      and cMath.norm(evaluator.InternalForces(U[:, 11])[inner]) < 1e-8*cMath.norm(evaluator.InternalForces(U[:, 11])),
      'the tip turned by -0.3 rad about z in equilibrium')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#a free body: the free-free eigenmodes, the modal derivatives by inertia relief, the mean-axis conditions kept
fem.ComputeEigenmodes(2, excludeRigidBodyModes=6)
Theta = fem.ComputeModalDerivatives()
R = fem.GetRigidBodyDirections()
Check(Theta.shape[1] == 3 and np.max(np.abs(R.T @ M @ Theta)) < 1e-10*np.max(np.abs(M @ Theta)), 'R^T M theta = 0 for the free body')
fem.EnrichBasis(Theta)
Check(fem.modeBasis['matrix'].shape[1] == 5 and fem.CheckMeanAxisConditions() < 1e-10, 'the enriched free basis in the mean-axis frame')

result = failed + errorLinear + errorDerivatives + errorEnriched
exu.Print('solution of femEnrichedBasisTest=', result)
exu.sys['testResult'] = result
exu.sys['testTolerance'] = 1e-7 #Newton's method of the static states and the eigensolver, which differ on arm64 beyond 1e-9
