#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Linearization about a steady motion with nonholonomic constraints: the Whipple bicycle of the benchmark
#           of Meijaard, Papadopoulos, Ruina and Schwab 2007 (the IFToMM uncontrolled bicycle), four rigid bodies,
#           three revolute joints and two ObjectJointRollingDisc, set to the upright straight-ahead run at speed v by
#           its initial velocities. The linearized equations about that motion follow from central differences of
#           the residuals the solver evaluates at the initial state: M, K = -dF/dq + d(C^T lambda0)/dq with the
#           reaction forces lambda0 of the steady motion, D = -dF/dv (gyroscopic terms), and the constraints
#           Gq dq + Gv dv = 0, the rolling constraints on velocity level. The descriptor system in (dq, dv, dlambda)
#           is reduced in two stages: the cyclic coordinates are left out (the position directions without
#           stiffness: the translations, the wheel rotations, the pitch left free by the contact on velocity level,
#           at v=0 also the heading), then the neighbouring steady motions (speed and heading), the null space of
#           the reduced pencil. The four eigenvalues left are compared with those of the benchmark matrices
#           M qdd + v C1 qd + (g K0 + v^2 K2) q = 0, q = [roll, steer], at seven speeds, and the weave and capsize
#           speeds are found by root finding. A short simulation shows the weave growing at 3 m/s and decaying at
#           5 m/s. The result is the number of checks that pass plus the sum of the real parts of the eigenvalues
#           and the two speeds.
#
# Author:   Johannes Gerstmayr
# Date:     2026-11-30
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
import exudyn.graphics as graphics
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform
import numpy as np
import scipy.linalg
from scipy.optimize import brentq

testIsActive = exu.sys.get('testIsActive', False)

#%%++++++++++++++++++++++++++++++++++++++++++++++++
#the benchmark bicycle, z upwards (Meijaard 2007: z downwards, hence the sign of the products of inertia xz)
wheelBase = 1.02
steerAxisTilt = 0.1*np.pi
gravity = [0, 0, -9.81]
(rR, mR, IRxx, IRyy) = (0.3, 2., 0.0603, 0.12)          #rear wheel; yy about its axis
(rF, mF, IFxx, IFyy) = (0.35, 3., 0.1405, 0.28)         #front wheel
(mB, comB) = (85., np.array([0.3, 0, 0.9]))             #rear body and rider
(mH, comH) = (4., np.array([0.9, 0, 0.7]))              #front frame, handlebar
inertiaB = np.array([[9.2, 0, -2.4], [0, 11, 0], [-2.4, 0, 2.8]])
inertiaH = np.array([[0.05892, 0, 0.00756], [0, 0.06, 0], [0.00756, 0, 0.00708]])
pRear = np.array([0, 0, rR])
pSteer = np.array([0.82188470506, 0, 0.85595086466])   #a point of the steer axis, which meets the ground at w+c=1.1
pFront = np.array([wheelBase, 0, rF])
steerAxis = [-cMath.sin(steerAxisTilt), 0, cMath.cos(steerAxisTilt)]

#Tait-Bryan angles: the wheel axis is the local z-axis, its rotation the last angle; the steady motion then has
#constant coordinate velocities and no accelerations (Euler parameters would have accelerations)
wheelRotation = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]]) #local z = global y
nodeType = exu.NodeType.RotationRxyz

def CreateBicycle(mbs, v, rollRate=0.):
    """the bicycle in the upright straight-ahead run at speed v, rotating with rollRate about the x-axis on the
    ground; returns the body numbers and a marker of the rear body"""
    def Velocity(p): return [v, -rollRate*p[2], 0]
    bodies = []
    for (p, r, m, Ixx, Iyy) in [(pRear, rR, mR, IRxx, IRyy), (pFront, rF, mF, IFxx, IFyy)]:
        bodies += [mbs.CreateRigidBody(referencePosition=p, referenceRotationMatrix=wheelRotation,
                                       initialVelocity=Velocity(p), initialAngularVelocity=[rollRate, v/r, 0],
                                       inertia=RigidBodyInertia(mass=m, inertiaTensor=np.diag([Ixx, Ixx, Iyy])),
                                       gravity=gravity, nodeType=nodeType)]
    for (p, m, inertia, color) in [(comB, mB, inertiaB, graphics.color.lightred), (comH, mH, inertiaH, graphics.color.lightgreen)]:
        bodies += [mbs.CreateRigidBody(referencePosition=p, initialVelocity=Velocity(p), initialAngularVelocity=[rollRate, 0, 0],
                                       inertia=RigidBodyInertia(mass=m, inertiaTensor=inertia), gravity=gravity,
                                       nodeType=nodeType, graphicsDataList=[graphics.Sphere(radius=0.05, color=color)])]
    (bR, bF, bB, bH) = bodies
    ground = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 0, 0], size=40, nTiles=40)])
    mbs.CreateRevoluteJoint(itemNumbers=[bR, bB], position=pRear, axis=[0, 1, 0])
    mbs.CreateRevoluteJoint(itemNumbers=[bF, bH], position=pFront, axis=[0, 1, 0])
    mbs.CreateRevoluteJoint(itemNumbers=[bB, bH], position=pSteer, axis=steerAxis)
    markerGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground))
    for (b, r) in [(bR, rR), (bF, rF)]:
        markerWheel = mbs.AddMarker(MarkerBodyRigid(bodyNumber=b))
        mbs.AddObject(ObjectJointRollingDisc(markerNumbers=[markerGround, markerWheel], discRadius=r, discAxis=[0, 0, 1],
                                             visualization=VObjectJointRollingDisc(discWidth=0.02)))
    return bodies

#%%++++++++++++++++++++++++++++++++++++++++++++++++
def LinearizeAboutInitialMotion(mbs, eps=1e-6):
    """the linearized equations about the motion given by the initial state, with central differences of the
    residuals of the solver: the ODE2 right hand side F(q,v), the constraints g(q,v) - at position or velocity level,
    as each item defines them - and the constraint Jacobian C^T; the reaction forces lambda0 of the motion by least
    squares from F = C^T lambda0, which assumes no accelerations in the coordinates (checked by the residual)"""
    simulationSettings = exu.SimulationSettings()
    simulationSettings.staticSolver.verboseMode = 0
    solver = exu.MainSolverStatic() #only to evaluate the residuals; nothing is solved
    solver.InitializeSolver(mbs, simulationSettings)
    (n, m) = (solver.GetODE2size(), solver.GetAEsize())
    current = exu.ConfigurationType.Current
    q0 = np.array(mbs.systemData.GetODE2Coordinates(current))
    v0 = np.array(mbs.systemData.GetODE2Coordinates_t(current))

    def SetState(q, v):
        mbs.systemData.SetODE2Coordinates(q, configuration=current)
        mbs.systemData.SetODE2Coordinates_t(v, configuration=current)
    def F(q, v):
        SetState(q, v)
        solver.ComputeODE2RHS(mbs)
        return np.array(solver.GetSystemResidual()[:n])
    def G(q, v):
        SetState(q, v)
        solver.ComputeAlgebraicEquations(mbs)
        return np.array(solver.GetSystemResidual()[n:])
    def CT(q, v):
        SetState(q, v)
        solver.ComputeJacobianODE2RHS(mbs, 0., 0., 0.) #sets the Jacobian to zero
        solver.ComputeJacobianAE(mbs, 1., 0., 0.)
        return np.array(solver.GetSystemJacobian())[:n, n:]
    def Derivative(function, ofVelocity):
        columns = []
        for i in range(n):
            d = np.zeros(n)
            d[i] = eps
            if ofVelocity: columns += [(function(q0, v0 + d) - function(q0, v0 - d))/(2*eps)]
            else:          columns += [(function(q0 + d, v0) - function(q0 - d, v0))/(2*eps)]
        return np.array(columns).T

    SetState(q0, v0)
    solver.ComputeMassMatrix(mbs)
    M = np.array(solver.GetSystemMassMatrix())[:n, :n]
    (F0, CT0, G0) = (F(q0, v0), CT(q0, v0), G(q0, v0))
    lambda0 = np.linalg.lstsq(CT0, F0, rcond=None)[0]
    lin = {'M': M, 'CT': CT0, 'lambda0': lambda0,
           'steadyResidual': np.max(np.abs(F0 - CT0 @ lambda0)), 'constraintResidual': np.max(np.abs(G0)),
           'K': -Derivative(F, False) + Derivative(lambda q, v: CT(q, v) @ lambda0, False),
           'D': -Derivative(F, True),
           'Gq': Derivative(G, False), 'Gv': Derivative(G, True)}
    SetState(q0, v0)
    solver.FinalizeSolver(mbs, simulationSettings)
    return lin

def SteadyMotionEigenvalues(lin, tolerance=1e-8):
    """the eigenvalues of the motion, without the cyclic coordinates and the neighbouring steady motions:
    M dv' + K dq + D dv + C^T dlambda = 0, dq' = dv, Gq dq + Gv dv = 0 as the pencil (A, E) in (dq, dv, dlambda);
    returns [eigenvalues, cyclic directions S]"""
    (M, K, D, CT, Gq, Gv) = (lin['M'], lin['K'], lin['D'], lin['CT'], lin['Gq'], lin['Gv'])
    (n, m) = CT.shape
    #1. the cyclic coordinates: the position directions s without stiffness, K s + C^T mu = 0 and Gq s = 0
    B = np.block([[K, CT], [Gq, np.zeros((m, m))]])
    (U, sv, Vh) = np.linalg.svd(B)
    S = scipy.linalg.orth(Vh[(sv > tolerance*sv[0]).sum():].T[:n])
    T = scipy.linalg.null_space(S.T)                   #the other coordinates dq = T y; y' = T^T dv
    nr = T.shape[1]
    E = scipy.linalg.block_diag(np.eye(nr), M, np.zeros((m, m)))
    A = np.block([[np.zeros((nr, nr)), T.T, np.zeros((nr, m))], [-K @ T, -D, -CT], [Gq @ T, Gv, np.zeros((m, m))]])
    #2. the neighbouring steady motions: the null space X0 of A (and Y0 of A^T), the zero eigenvalues; the other
    #eigenvectors fulfill Y0^T E x = 0, the pencil is restricted to them
    (U, sv, Vh) = np.linalg.svd(A)
    k = (sv < 1e-4*tolerance*sv[0]).sum()
    Y0 = U[:, len(sv)-k:]
    Q = scipy.linalg.null_space(Y0.T @ E)
    W = scipy.linalg.null_space(Y0.T)
    values = scipy.linalg.eigvals(W.T @ A @ Q, W.T @ E @ Q)
    values = values[np.isfinite(values) & (np.abs(values) < 1e4)] #the infinite ones of the constraints left out
    return [values[np.argsort(values.real + 1e-3*values.imag)], S]

def BicycleEigenvalues(v):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    CreateBicycle(mbs, v)
    mbs.Assemble()
    lin = LinearizeAboutInitialMotion(mbs)
    [values, S] = SteadyMotionEigenvalues(lin)
    return [values, S, lin]

#%%++++++++++++++++++++++++++++++++++++++++++++++++
#the reference: the benchmark matrices of Meijaard et al. 2007, q = [roll, steer]
M0 = np.array([[80.81722, 2.31941332208709], [2.31941332208709, 0.29784188199686]])
C1 = np.array([[0, 33.86641391492494], [-0.85035641456978, 1.68540397397560]])
K0 = np.array([[-80.95, -2.59951685249872], [-2.59951685249872, -0.80329488458618]])
K2 = np.array([[0, 76.59734589573222], [0, 2.65431523794604]])
def ReferenceEigenvalues(v):
    A = np.block([[np.zeros((2, 2)), np.eye(2)], [-np.linalg.solve(M0, 9.81*K0 + v**2*K2), -np.linalg.solve(M0, v*C1)]])
    values = np.linalg.eigvals(A)
    return values[np.argsort(values.real + 1e-3*values.imag)]
(weaveSpeedReference, capsizeSpeedReference) = (4.29238253634111, 6.02426201538837) #Meijaard 2007, Table 2

checks = []
u = 0.
for v in [0., 2., 4., 4.5, 5., 6., 7.]:
    [values, S, lin] = BicycleEigenvalues(v)
    reference = ReferenceEigenvalues(v)
    error = np.max(np.abs(values - reference))/np.max(np.abs(reference)) if len(values) == 4 else 1.
    exu.Print('v =', v, ': eigenvalues', np.round(values, 8), ', relative error', error)
    checks += [len(values) == 4 and error < 1e-8]
    #the steady motion: constraints fulfilled, no accelerations; the cyclic directions S contain the translations
    #and the wheel rotations, and at v=0 also the heading
    known = np.zeros((S.shape[0], 5))
    for (i, j) in enumerate([0, 1, 2]): known[j::6, i] = 1. #x, y, z of the four nodes
    (known[5, 3], known[11, 4]) = (1., 1.)                    #the rotation of the wheels, the last Tait-Bryan angle
    checks += [lin['constraintResidual'] < 1e-12 and lin['steadyResidual'] < 1e-9*np.max(np.abs(lin['lambda0'])),
               S.shape[1] == (7 if v == 0. else 6) and np.max(np.abs(known - S @ (S.T @ known))) < 1e-8]
    u += np.sum(values.real)

def WeaveRealPart(v):
    values = BicycleEigenvalues(v)[0]
    return max(values[np.abs(values.imag) > 1e-6].real)
def CapsizeEigenvalue(v):
    values = BicycleEigenvalues(v)[0]
    return max(values[np.abs(values.imag) <= 1e-6].real)
weaveSpeed = brentq(WeaveRealPart, 4., 4.5, xtol=1e-12)
capsizeSpeed = brentq(CapsizeEigenvalue, 5.5, 6.5, xtol=1e-12)
exu.Print('weave speed', weaveSpeed, '(reference', weaveSpeedReference, '), capsize speed', capsizeSpeed,
          '(reference', capsizeSpeedReference, ')')
checks += [abs(weaveSpeed - weaveSpeedReference) < 1e-8, abs(capsizeSpeed - capsizeSpeedReference) < 1e-8]
u += weaveSpeed + capsizeSpeed

#%%++++++++++++++++++++++++++++++++++++++++++++++++
#the nonlinear model, started with a small roll rate: the weave grows at 3 m/s and decays at 5 m/s
for (v, tEnd) in [(3., 2.), (5., 3.)]:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    bodies = CreateBicycle(mbs, v, rollRate=0.05)
    sRoll = mbs.AddSensor(SensorBody(bodyNumber=bodies[2], outputVariableType=exu.OutputVariableType.Rotation,
                                     storeInternal=True))
    mbs.Assemble()
    simulationSettings = exu.SimulationSettings()
    simulationSettings.timeIntegration.numberOfSteps = int(tEnd/0.005)
    simulationSettings.timeIntegration.endTime = tEnd
    simulationSettings.timeIntegration.verboseMode = 0
    simulationSettings.timeIntegration.newton.useModifiedNewton = True
    simulationSettings.solution.file.write = not testIsActive
    mbs.SolveDynamic(simulationSettings)
    data = mbs.GetSensorStoredData(sRoll)
    (rollStart, rollEnd) = (np.max(np.abs(data[data[:, 0] < 0.5, 1])), np.max(np.abs(data[data[:, 0] > tEnd-0.5, 1])))
    exu.Print('v =', v, ': largest roll angle in the first 0.5 s', rollStart, ', in the last 0.5 s', rollEnd)
    checks += [rollEnd > 5*rollStart if v < weaveSpeed else rollEnd < 0.5*rollStart]
    if not testIsActive and v == 5.:
        SC.visualizationSettings.openGL.light0.shadow = 0.3
        SC.visualizationSettings.view0.window.renderWindowSize = [1600, 1000]
        mbs.SolutionViewer()

exu.sys['testTolerance'] = 1e-8 #the eigenvalues come from central differences and LAPACK, whose last digits differ between compilers
checks = [bool(check) for check in checks]
u += sum(checks)
exu.Print('checks:', checks)
exu.Print('solution of bicycleLinearizationTest=', u)
exu.sys['testResult'] = u
