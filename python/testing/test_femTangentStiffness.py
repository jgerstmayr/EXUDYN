#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN test file
#
# Details:  The tangent stiffness and its derivative dK_T/du . u of a mesh from the MeshEvaluator, which
#           ComputeMassAndStiffnessMatrices(prestressState), ComputeGeometricStiffeningMatrices and
#           ComputeParametricStiffeningMatrices use, for all element types of CreateBlockMesh and
#           St. Venant-Kirchhoff: (1) the tangent at a random displacement against the central differences of
#           the residual of the solid elements of CreateSolidFEM and against the system-wide numerical Jacobian of
#           the static solver; (2) for linear
#           displacement fields u = G X and w = H X, which every element type represents exactly, the quadratic
#           forms w^T K_T(u) w and w^T (dK_T/du . u) w against the closed forms of the energy,
#           V (dE:C:dE + S(E):H^T H) with F = I + G, dE = sym(F^T H), and
#           V (2 sym(H):C:sym(G^T H) + (C:sym(G)):H^T H).
#
# Usage:    pytest python/testing/test_femTangentStiffness.py
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-10
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import numpy as np
import pytest

import exudyn as exu
from exudyn.utilities import MaterialSolidBasic
from exudyn.FEM import FEMmodel
from exudyn.FEM.nonlinear import CreateSolidFEM, MeshEvaluator
from exudyn.FEM.stiffening import _TangentDerivative

(E, nu, rho) = (1e3, 0.3, 1.)
lam = E*nu/((1+nu)*(1-2*nu))
mu = E/(2*(1+nu))
size = np.array([0.4, 0.3, 0.2])
elementTypes = ['Tet4', 'Tet10', 'Hex8', 'Hex20', 'Wedge6', 'Wedge15', 'Pyramid5']


def Mesh(elementType):
    fem = FEMmodel()
    fem.CreateBlockMesh(size=list(size), divisions=[2, 1, 1], elementType=elementType,
                        transformation=exu.HT(translation=[0.1, -0.2, 0.05]))
    material = MaterialSolidBasic(density=rho, youngsModulus=E, poissonsRatio=nu)
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    CreateSolidFEM(mbs, fem, material, linearKinematics=False)
    mbs.Assemble()
    X = np.array(fem.GetNodePositionsAsArray())
    assert mbs.systemData.ODE2Size() == X.size #the coordinates are the displacements of the mesh nodes, in order
    return MeshEvaluator(fem, material), SC, mbs, X


def Residual(mbs, u, numericalJacobian=False):
    """the ODE2 right-hand side at the displacements u, and the Jacobian of the static solver there"""
    initial = exu.ConfigurationType.Initial
    q0 = np.array(mbs.systemData.GetODE2Coordinates(initial))
    mbs.systemData.SetODE2Coordinates(q0 + u, configuration=initial)
    solver = exu.MainSolverStatic()
    settings = exu.SimulationSettings()
    settings.staticSolver.newton.numericalDifferentiation.doSystemWideDifferentiation = numericalJacobian
    solver.InitializeSolver(mbs, settings)
    n = mbs.systemData.ODE2Size()
    solver.ComputeODE2RHS(mbs)
    rhs = np.array(solver.GetSystemResidual())[:n]
    solver.ComputeJacobianODE2RHS(mbs, scalarFactor_ODE2=1, scalarFactor_ODE2_t=0, scalarFactor_ODE1=0)
    jacobian = np.array(solver.GetSystemJacobian())[:n, :n]
    solver.FinalizeSolver(mbs, settings)
    mbs.systemData.SetODE2Coordinates(q0, configuration=initial)
    return rhs, jacobian


def C(eps):
    """the stress of St. Venant-Kirchhoff for the strain eps"""
    return lam*np.trace(eps)*np.eye(3) + 2*mu*eps


def Sym(A):
    return 0.5*(A + A.T)


@pytest.mark.parametrize('elementType', elementTypes)
def test_tangentAgainstFiniteDifferences(elementType):
    evaluator, SC, mbs, X = Mesh(elementType)
    rng = np.random.default_rng(1)
    u = 0.02*rng.standard_normal(X.size)
    KT = evaluator.TangentStiffness(u).toarray()
    h = 1e-6
    KFD = np.zeros_like(KT)
    for j in range(X.size):
        dq = np.zeros(X.size)
        dq[j] = h
        KFD[:, j] = -(Residual(mbs, u + dq)[0] - Residual(mbs, u - dq)[0])/(2*h)
    scale = np.max(np.abs(KT))
    assert np.max(np.abs(KT - KFD)) < 1e-6*scale
    numericalJacobian = Residual(mbs, u, numericalJacobian=True)[1]
    assert np.max(np.abs(KT + numericalJacobian)) < 1e-5*scale
    assert np.max(np.abs(KT - KT.T)) < 1e-10*scale #hyperelastic: symmetric


@pytest.mark.parametrize('elementType', elementTypes)
def test_linearFieldsAgainstEnergy(elementType):
    evaluator, SC, mbs, X = Mesh(elementType)
    volume = np.prod(size)
    rng = np.random.default_rng(2)
    G = 0.1*rng.standard_normal((3, 3))
    H = rng.standard_normal((3, 3))
    u = (X @ G.T).flatten()
    w = (X @ H.T).flatten()

    F = np.eye(3) + G
    dE = Sym(F.T @ H)
    strain = 0.5*(F.T @ F - np.eye(3))
    tangentForm = volume*(np.sum(dE*C(dE)) + np.sum(C(strain)*(H.T @ H)))
    KT = evaluator.TangentStiffness(u)
    assert w @ (KT @ w) == pytest.approx(tangentForm, rel=1e-10)

    geometricForm = volume*(2*np.sum(Sym(H)*C(Sym(G.T @ H))) + np.sum(C(Sym(G))*(H.T @ H)))
    KG = _TangentDerivative(evaluator, u, np.max(size))
    assert w @ (KG @ w) == pytest.approx(geometricForm, rel=1e-8)
    assert np.max(np.abs((KG - KG.T).toarray())) < 1e-8*np.max(np.abs(KG.toarray()))
