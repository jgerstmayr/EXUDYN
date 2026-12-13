#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN test file
#
# Details:  ObjectConnectorCoordinateVector: the Jacobian of its linear and quadratic terms and of
#           its user functions - the Jacobian dense, as sparse triplets, or left out (central
#           differences of the constraint) - against finite differences of its equations, on position level and
#           with velocityLevel = True (by the velocities); the equations of the index 2 solvers
#           against the time derivative of the position level equations along the motion.
#
# Usage:    pytest python/testing/test_coordinateVectorConstraint.py
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-29
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import numpy as np
import pytest

import exudyn as exu
from exudyn.utilities import (NodePoint, MassPoint, MarkerNodeCoordinates, ObjectConnectorCoordinateVector)

X0 = np.array([[1., 0.5, 0.], [0., 2., -1.]])
X1 = np.array([[0.3, 0., 1.], [1., 1., 0.]])
Y0 = np.array([[0.4, 0., 0.2], [0., -0.7, 0.]])
Y1 = np.array([[0., 0.6, 0.], [0.5, 0., -0.3]])
offset = [0.1, -0.2]

def UFconstraint(mbs, t, itemNumber, q, q_t, velocityLevel):
    """the built-in equations, with the quadratic terms, as a user function"""
    v = q_t if velocityLevel else q
    return X1 @ v[3:] + Y1 @ v[3:]**2 - X0 @ v[:3] - Y0 @ v[:3]**2 - np.array(offset)

def UFjacobian(mbs, t, itemNumber, q, q_t, velocityLevel):
    v = q_t if velocityLevel else q
    return np.hstack((-X0 - 2*Y0*v[:3], X1 + 2*Y1*v[3:]))

def UFjacobianSparse(mbs, t, itemNumber, q, q_t, velocityLevel):
    J = UFjacobian(mbs, t, itemNumber, q, q_t, velocityLevel)
    rows, columns = np.nonzero(J)
    mc = exu.MatrixContainer()
    mc.SetWithSparseMatrix(np.array([rows, columns, J[rows, columns]]).T, numberOfRows=J.shape[0], numberOfColumns=J.shape[1],
                           useDenseMatrix=False)
    return mc

def Build(velocityLevel, userFunctions):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    nodes = [mbs.AddNode(NodePoint(referenceCoordinates=[0.1*i, 0.2, -0.1*i], initialCoordinates=[0.2, -0.1*i, 0.3],
                                   initialVelocities=[0.3, 0.1*i - 0.2, 0.5])) for i in range(2)]
    for n in nodes:
        mbs.AddObject(MassPoint(nodeNumber=n, mass=1))
    markers = [mbs.AddMarker(MarkerNodeCoordinates(nodeNumber=n)) for n in nodes]
    arguments = dict(markerNumbers=markers, scalingMarker0=X0, scalingMarker1=X1, quadraticTermMarker0=Y0,
                     quadraticTermMarker1=Y1, offset=offset, velocityLevel=velocityLevel)
    if userFunctions:
        arguments['constraintUserFunction'] = UFconstraint
    if userFunctions in ['dense', 'sparse']:
        arguments['jacobianUserFunction'] = UFjacobian if userFunctions == 'dense' else UFjacobianSparse
    mbs.AddObject(ObjectConnectorCoordinateVector(**arguments))
    mbs.Assemble()
    solver = exu.MainSolverImplicitSecondOrder()
    solver.InitializeSolver(mbs, exu.SimulationSettings())
    return mbs, solver

def Equations(mbs, solver, q, q_t, velocityLevel=False):
    mbs.systemData.SetODE2Coordinates(q)
    mbs.systemData.SetODE2Coordinates_t(q_t)
    solver.ComputeAlgebraicEquations(mbs, velocityLevel=velocityLevel)
    return np.array(solver.GetSystemResidual())[-2:]

def Jacobian(mbs, solver, q, q_t, byVelocities):
    mbs.systemData.SetODE2Coordinates(q)
    mbs.systemData.SetODE2Coordinates_t(q_t)
    jacobian0 = np.array(solver.GetSystemJacobian())
    solver.ComputeJacobianAE(mbs, scalarFactor_ODE2=0. if byVelocities else 1., scalarFactor_ODE2_t=1. if byVelocities else 0.)
    return (np.array(solver.GetSystemJacobian()) - jacobian0)[-2:, :6]

def State(mbs):
    return np.array(mbs.systemData.GetODE2Coordinates()), np.array(mbs.systemData.GetODE2Coordinates_t())


@pytest.mark.parametrize('userFunctions', [False, 'dense', 'sparse', 'numerical'])
@pytest.mark.parametrize('velocityLevel', [False, True])
def test_theJacobianIsTheNumericalOne(velocityLevel, userFunctions):
    """by the coordinates on position level, by the velocities with velocityLevel = True"""
    (mbs, solver) = Build(velocityLevel, userFunctions)
    (q, q_t) = State(mbs)
    jacobian = Jacobian(mbs, solver, q, q_t, velocityLevel)
    h = 1e-6
    E = np.eye(6)
    if velocityLevel:
        numerical = np.array([(Equations(mbs, solver, q, q_t + h*E[j]) - Equations(mbs, solver, q, q_t - h*E[j]))/(2*h) for j in range(6)]).T
    else:
        numerical = np.array([(Equations(mbs, solver, q + h*E[j], q_t) - Equations(mbs, solver, q - h*E[j], q_t))/(2*h) for j in range(6)]).T
    assert np.abs(numerical).max() > 0.5
    assert np.abs(jacobian - numerical).max() < 1e-8
    if userFunctions:
        qMarkers = q + np.array(mbs.systemData.GetODE2Coordinates(configuration=exu.ConfigurationType.Reference)) #with the reference
        exact = UFjacobian(mbs, 0, 0, qMarkers, q_t, velocityLevel)
        assert np.abs(jacobian - exact).max() < (1e-7 if userFunctions == 'numerical' else 1e-14)


def test_theIndex2EquationsAreTheTimeDerivative():
    """the velocity level equations of the index 2 solvers against d/dt of the position level ones along q + t*q_t"""
    (mbs, solver) = Build(False, False)
    (q, q_t) = State(mbs)
    h = 1e-6
    derivative = (Equations(mbs, solver, q + h*q_t, q_t) - Equations(mbs, solver, q - h*q_t, q_t))/(2*h)
    index2 = Equations(mbs, solver, q, q_t, velocityLevel=True)
    assert np.abs(derivative).max() > 0.1
    assert np.abs(index2 - derivative).max() < 1e-8
