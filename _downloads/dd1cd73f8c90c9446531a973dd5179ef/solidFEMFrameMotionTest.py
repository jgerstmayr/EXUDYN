#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  ObjectSolidFEM in a moving frame: LoadDistributed with the FrameMotion field, the force density
#           -rho (aA + omega_t x r + omega x (omega x r) + 2 omega x v) of the acceleration of a point of the frame, the
#           Euler, the centrifugal and the Coriolis force. (1) Its derivatives by the coordinates and the velocities
#           against central differences of the right-hand side, on a deformed cube of TET10, and the field against a
#           user function of the same formula. (2) A thin annular disk of TET10 rotating about its axis, a quarter: the
#           radial and the hoop stress against the analytic plane-stress solution. (3) A steel cantilever of TET10
#           rotating about an axis through its clamped root (the Southwell relation omega^2 = omega_0^2 + S Omega^2): the
#           flapwise frequency of the prestressed beam, ComputeODE2Eigenvalues at the static equilibrium, against the
#           exact values of Hodges and Rutkowski (1981) for the Euler-Bernoulli beam, the in-plane frequency against
#           omega_flap^2 - Omega^2, and the complex eigenvalues with the gyroscopic matrix of the Coriolis force, which
#           stay purely imaginary. (4) The spin-up beam of Kane, Ryan and Banerjee (1987), the full mesh in the frame of
#           the hub with the frame motion set at the end of each step, against ObjectBeamGeometricallyExact2D in the
#           fixed frame, as in ffrfGeometricStiffeningTest.py. (5) A wrong number of parameters is refused. The result
#           is the number of failed checks plus a combination of the errors.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-10
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import numpy as np
from exudyn.FEM import FEMmodel
from exudyn.FEM.nonlinear import CreateSolidFEM
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform

testIsActive = exu.sys.get('testIsActive', False) #run alone: the spin-up plotted, the disk in the SolutionViewer

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('solidFEMFrameMotionTest: FAILED: ' + message)
        failed += 1

def StaticSettings():
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.staticSolver.verboseMode = 0
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    return settings

def Fix(mbs, mGround, node, k):
    mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=node, coordinate=k))]))

def FrameMotion(mbs, body, xA=[0, 0, 0], omega=[0, 0, 0], omega_t=[0, 0, 0], aA=[0, 0, 0]):
    """the inertia forces of the frame on the body: the point xA of the frame, its angular velocity and angular
    acceleration and the acceleration of xA, all in the frame"""
    return mbs.AddLoad(LoadDistributed(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=body)),
                                       distributedLoadType=exu.DistributedLoadType.FrameMotion,
                                       parameters=list(xA) + list(omega) + list(omega_t) + list(aA)))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) the derivatives against central differences of the right-hand side: a deformed free cube of one cell of TET10, a
#material of a very small stiffness, so that the field dominates, and random velocities for the Coriolis force
(xA, omega, omega_t, aA) = ([-0.2, 0.1, 0.3], [0.5, -0.3, 2.], [0.7, 1.1, -0.4], [0.2, -0.6, 0.9])
def UFframe(mbs, t, loadNumber, position, referencePosition, velocity, density, parameters):
    r = np.array(position) - np.array(xA)
    (w, w_t) = (np.array(omega), np.array(omega_t))
    return -(np.array(aA) + np.cross(w_t, r) + np.cross(w, np.cross(w, r)) + 2*np.cross(w, velocity)) #an acceleration

def Cube(userFunction):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    nMaterial = mbs.AddMaterial(MaterialSolidNeoHooke(density=50., youngsModulus=1e-6, poissonsRatio=0.3))
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[1, 1, 1], divisions=[1, 1, 1], elementType='Tet10')
    [oMesh, nodes] = CreateSolidFEM(mbs, fem, nMaterial, linearKinematics=False)
    rng = np.random.default_rng(1)
    for n in nodes:
        mbs.SetNodeParameter(n, 'initialCoordinates', list(0.03*rng.standard_normal(3)))
    if userFunction:
        mbs.AddLoad(LoadDistributed(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=oMesh)),
                                    distributedLoadType=exu.DistributedLoadType.UserFunction,
                                    loadUserFunction=UFframe, densityWeighted=True))
    else:
        FrameMotion(mbs, oMesh, xA, omega, omega_t, aA)
    mbs.Assemble()
    n = mbs.systemData.ODE2Size()
    mbs.systemData.SetODE2Coordinates_t(list(0.5*rng.standard_normal(n)))
    return SC, mbs, n

def Jacobians(mbs, n):
    """the analytic derivatives of the right-hand side by q and q_t, with the loads, their central differences and
    the right-hand side"""
    solver = exu.MainSolverStatic()
    solver.InitializeSolver(mbs, StaticSettings())
    solver.ComputeJacobianODE2RHS(mbs, scalarFactor_ODE2=1, scalarFactor_ODE2_t=0, scalarFactor_ODE1=0, computeLoadsJacobian=2)
    jacobianX = np.array(solver.GetSystemJacobian())[:n, :n]
    solver.ComputeJacobianODE2RHS(mbs, scalarFactor_ODE2=0, scalarFactor_ODE2_t=1, scalarFactor_ODE1=0, computeLoadsJacobian=2)
    jacobianV = np.array(solver.GetSystemJacobian())[:n, :n]
    def RHS():
        solver.ComputeODE2RHS(mbs)
        return np.array(solver.GetSystemResidual())[:n]
    differences = []
    for (Get, Set) in [(mbs.systemData.GetODE2Coordinates, mbs.systemData.SetODE2Coordinates),
                       (mbs.systemData.GetODE2Coordinates_t, mbs.systemData.SetODE2Coordinates_t)]:
        q0 = np.array(Get())
        D = np.zeros((n, n))
        h = 1e-6
        for k in range(n):
            q = q0.copy(); q[k] += h; Set(q); f1 = RHS()
            q = q0.copy(); q[k] -= h; Set(q); f0 = RHS()
            D[:, k] = (f1 - f0)/(2*h)
        Set(q0)
        differences += [D]
    return jacobianX, jacobianV, differences[0], differences[1], RHS()

(SC, mbs, n) = Cube(False)
(jacobianX, jacobianV, differenceX, differenceV, rhs) = Jacobians(mbs, n)
errorX = np.max(np.abs(jacobianX - differenceX))/np.max(np.abs(differenceX))
errorV = np.max(np.abs(jacobianV - differenceV))/np.max(np.abs(differenceV))
exu.Print('the derivatives of FrameMotion against the differences: by q', errorX, ', by q_t', errorV)
Check(errorX < 1e-7 and errorV < 1e-7, 'the derivatives of FrameMotion: ' + str([errorX, errorV]))
#the Coriolis part is skew: the mass-weighted -2 rho omega~
Check(np.max(np.abs(jacobianV + jacobianV.T)) < 1e-12*np.max(np.abs(jacobianV)), 'the derivative by the velocity is skew-symmetric')
(SC, mbs, n) = Cube(True)
rhsUser = Jacobians(mbs, n)[4]
errorUser = np.max(np.abs(rhs - rhsUser))/np.max(np.abs(rhs))
exu.Print('FrameMotion against the user function of the same field:', errorUser)
Check(errorUser < 1e-12, 'FrameMotion against the user function: ' + str(errorUser))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) a thin annular disk rotating about z, a quarter of TET10 with symmetry conditions, against the plane-stress solution
#sigma_r = (3 + nu)/8 rho Omega^2 (a^2 + b^2 - a^2 b^2/r^2 - r^2),
#sigma_t = (3 + nu)/8 rho Omega^2 (a^2 + b^2 + a^2 b^2/r^2 - (1 + 3 nu)/(3 + nu) r^2)
(E, nu) = (1000., 0.3)
(a, b, thickness, OmegaDisk, rhoDisk) = (1., 2., 0.05, 0.1, 1.)
SC = exu.SystemContainer()
mbs = SC.AddSystem()
nMaterial = mbs.AddMaterial(MaterialSolidBasic(density=rhoDisk, youngsModulus=E, poissonsRatio=nu))
fem = FEMmodel()
fem.CreateBlockMesh(size=[0.5*np.pi, thickness, b - a], divisions=[12, 1, 6], elementType='Tet10')
(symmetryY, symmetryX) = (fem.GetNodesInPlane([0, 0, 0], [1, 0, 0]), fem.GetNodesInPlane([0.5*np.pi, 0, 0], [1, 0, 0]))
block = fem.nodes['Position'].copy() #the block onto the quarter ring: x is the angle, z the radius, y the axis
radius = a + block[:, 2]
fem.nodes['Position'] = np.column_stack([radius*cMath.cos(block[:, 0]), radius*cMath.sin(block[:, 0]), block[:, 1]])
[oDisk, nodes] = CreateSolidFEM(mbs, fem, nMaterial, linearKinematics=True)
FrameMotion(mbs, oDisk, omega=[0, 0, OmegaDisk])
mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
for i in symmetryY:
    Fix(mbs, mGround, nodes[i], 1)
for i in symmetryX:
    Fix(mbs, mGround, nodes[i], 0)
Fix(mbs, mGround, nodes[symmetryY[0]], 2) #free in the thickness: plane stress
mbs.Assemble()
mbs.SolveStatic(StaticSettings())
position = fem.nodes['Position']
r = np.linalg.norm(position[:, 0:2], axis=1)
(c, s) = (position[:, 0]/r, position[:, 1]/r)
stress = np.array([mbs.GetObjectOutputSuperElement(oDisk, exu.OutputVariableType.StressLocal, k) for k in range(len(nodes))])
sigmaR = c*c*stress[:, 0] + s*s*stress[:, 1] + 2*c*s*stress[:, 5]
sigmaT = s*s*stress[:, 0] + c*c*stress[:, 1] - 2*c*s*stress[:, 5]
factor = rhoDisk*OmegaDisk**2*(3 + nu)/8
sigmaRAnalytic = factor*(a**2 + b**2 - a**2*b**2/r**2 - r**2)
sigmaTAnalytic = factor*(a**2 + b**2 + a**2*b**2/r**2 - (1 + 3*nu)/(3 + nu)*r**2)
scale = np.max(sigmaTAnalytic) #the hoop stress at the inner radius
(errorR, errorT) = (np.max(np.abs(sigmaR - sigmaRAnalytic))/scale, np.max(np.abs(sigmaT - sigmaTAnalytic))/scale)
exu.Print('the rotating disk: largest error of the radial stress', errorR, ', of the hoop stress', errorT,
          'of the largest hoop stress', scale)
Check(errorR < 0.015 and errorT < 0.006, 'the rotating disk against the plane-stress solution: ' + str([errorR, errorT]))

if not testIsActive: #the disk with the hoop stress
    SC.visualizationSettings.contour.outputVariable = exu.OutputVariableType.StressLocal
    SC.visualizationSettings.contour.outputVariableComponent = 1
    SC.visualizationSettings.bodies.deformationScaleFactor = 1000
    SC.visualizationSettings.nodes.show = False
    SC.visualizationSettings.connectors.show = False
    SC.renderer.Start()
    SC.renderer.DoIdleTasks()
    SC.renderer.Stop()

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) a square steel beam along x, 10 cells of TET10, clamped at x = 0 and rotating about z: the lowest frequencies of
#the beam stretched by the centrifugal force, in the rotating frame
(rho, E, nu) = (7800., 2.1e11, 0.3)
(L, h) = (1., 0.02)
(A, I) = (h**2, h**4/12)
base = np.sqrt(E*I/(rho*A*L**4)) #omega_1 = 3.516 base

def Beam(mbs, linearKinematics=False):
    """the clamped beam of TET10, the body, its nodes and the nodes of its tip"""
    nMaterial = mbs.AddMaterial(MaterialSolidBasic(density=rho, youngsModulus=E, poissonsRatio=nu))
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[L, h, h], divisions=[10, 1, 1], elementType='Tet10', transformation=exu.HT(translation=[0, -h/2, -h/2]))
    [oBeam, nodes] = CreateSolidFEM(mbs, fem, nMaterial, linearKinematics=linearKinematics)
    root = fem.GetNodesInPlane([0, 0, 0], [1, 0, 0])
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for i in root:
        for k in range(3):
            Fix(mbs, mGround, nodes[i], k)
    return oBeam, nodes, root, fem.GetNodesInPlane([L, 0, 0], [1, 0, 0])

def RotatingBeam(speed, complexEigenvalues=False):
    """the lowest in-plane (y) and flapwise (z) frequency of the beam at the angular velocity speed about z, and the
    largest real part of the eigenvalues"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    (oBeam, nodes, root, tip) = Beam(mbs)
    FrameMotion(mbs, oBeam, omega=[0, 0, speed])
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.staticSolver.verboseMode = 0
    if complexEigenvalues: #the gyroscopic matrix of the Coriolis force; the constraints by their null space
        [values, vectors] = mbs.ComputeODE2Eigenvalues(settings, computeAtStaticEquilibrium=True, computeComplexEigenvalues=True,
                                                       useAbsoluteValues=False)
        keep = np.nonzero(values.imag > 1e-3)[0]
        keep = keep[np.argsort(values[keep].imag)][:2]
        (frequencies, realPart) = (values[keep].imag, np.max(np.abs(values.real)))
        vectors = vectors[:3*len(nodes), keep]
    else:
        clamped = [mbs.GetNodeODE2Index(nodes[i]) + k for i in root for k in range(3)]
        [values, vectors] = mbs.ComputeODE2Eigenvalues(settings, computeAtStaticEquilibrium=True, numberOfEigenvalues=2, useSparseSolver=True,
                                                       constrainedCoordinates=clamped, ignoreAlgebraicEquations=True)
        (frequencies, realPart) = (np.sqrt(values), 0.)
    tipMotion = np.abs(vectors.reshape(-1, 3, vectors.shape[1])[tip]).sum(axis=0)
    flapwise = np.argmax(tipMotion[2])
    return (frequencies[1 - flapwise], frequencies[flapwise], realPart)

standstill = np.mean(RotatingBeam(0.)[0:2]) #the in-plane and flapwise frequency, equal up to the mesh
hodgesRutkowski = {0: 3.5160, 3: 4.7973, 6: 7.3604} #the flapwise omega_1/base of the Euler-Bernoulli beam
(southwellErrors, inPlaneErrors) = ([], [])
for speedRatio in [3, 6]:
    speed = speedRatio*base
    (inPlane, flapwise, realPart) = RotatingBeam(speed)
    southwell = (flapwise**2 - standstill**2)/speed**2
    southwellExact = (hodgesRutkowski[speedRatio]**2 - hodgesRutkowski[0]**2)/speedRatio**2
    southwellErrors.append(southwell/southwellExact - 1)
    inPlaneErrors.append(inPlane/np.sqrt(flapwise**2 - speed**2) - 1)
(inPlaneGyroscopic, flapwiseGyroscopic, realPart) = RotatingBeam(6*base, complexEigenvalues=True)
exu.Print('the rotating beam: the Southwell coefficient against Hodges and Rutkowski', southwellErrors,
          ', the in-plane frequency against omega_flap^2 - Omega^2', inPlaneErrors)
exu.Print('  with the Coriolis force at 6 base: in-plane', inPlaneGyroscopic/inPlane - 1, ', flapwise', flapwiseGyroscopic/flapwise - 1,
          ', largest real part', realPart)
#the solid of 10 cells is 1.4 percent stiffer than the Euler-Bernoulli beam; S within 1 percent
Check(np.all(np.abs(southwellErrors) < 0.02) and np.all(np.abs(inPlaneErrors) < 1e-3),
      'the rotating beam against Hodges and Rutkowski ' + str([southwellErrors, inPlaneErrors]))
#the Coriolis force couples the in-plane bending with the stretch and lowers it slightly; flapwise it does not act
Check(-2e-3 < inPlaneGyroscopic/inPlane - 1 < 0 and abs(flapwiseGyroscopic/flapwise - 1) < 1e-6 and realPart < 1e-6*base,
      'the gyroscopic eigenvalues ' + str([inPlaneGyroscopic/inPlane - 1, flapwiseGyroscopic/flapwise - 1, realPart]))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(4) the spin-up beam: Kane et al. spin their beam (omega_1 = 3.80 rad/s) up to 6 rad/s within 15 s; here in the ratios
#Omega_s/omega_1 and T_s omega_1 of their beam
omegaKane = 1.8751**2*np.sqrt(7e10*2e-7/(3000*4e-4*10**4))
(OmegaS, TS) = (6/omegaKane*3.516*base, 15*omegaKane/(3.516*base))
def Angle(t):
    """the angle of the hub, whose speed rises as Omega_s/T_s (t - T_s/(2 pi) sin(2 pi t/T_s)) up to T_s"""
    if t < TS:
        return OmegaS/TS*(t**2/2 + (TS/(2*np.pi))**2*(cMath.cos(2*np.pi*t/TS) - 1))
    return OmegaS*(t - TS/2)
def Speed(t):
    return OmegaS/TS*(t - TS/(2*np.pi)*cMath.sin(2*np.pi*t/TS)) if t < TS else OmegaS
def AngularAcceleration(t):
    return OmegaS/TS*(1 - cMath.cos(2*np.pi*t/TS)) if t < TS else 0.
def UFangle(mbs, t, itemNumber, offset):
    return Angle(t)

def SpinUp(model, endTime, numberOfSteps):
    """the times and the tip deflection in the rotating frame of 'beam' (ObjectBeamGeometricallyExact2D in the fixed
    frame) or 'solid' (ObjectSolidFEM in the frame of the hub)"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    if model == 'beam':
        nElements = 20
        nodes = [mbs.AddNode(Rigid2D(referenceCoordinates=[i*L/nElements, 0, 0])) for i in range(nElements + 1)]
        for i in range(nElements):
            mbs.AddObject(ObjectBeamGeometricallyExact2D(nodeNumbers=[nodes[i], nodes[i + 1]], length=L/nElements,
                                                         massPerLength=rho*A, crossSectionInertia=rho*I, bendingStiffness=E*I,
                                                         axialStiffness=E*A, shearStiffness=5/6*E/(2*(1 + nu))*A))
        mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
        for k in range(3):
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[0], coordinate=k))],
                                               offsetUserFunction=UFangle if k == 2 else 0))
        mTip = mbs.AddMarker(MarkerNodePosition(nodeNumber=nodes[-1]))
    else:
        (oBeam, nodes, root, tip) = Beam(mbs)
        load = FrameMotion(mbs, oBeam)
        mTip = mbs.AddMarker(MarkerSuperElementPosition(bodyNumber=oBeam, meshNodeNumbers=tip, weightingFactors=[1/len(tip)]*len(tip)))
        stepSize = endTime/numberOfSteps
        def PreStep(mbs, t): #the frame motion at the end of the step, where the implicit integrator fulfills the equations
            mbs.SetLoadParameter(load, 'parameters', [0, 0, 0, 0, 0, Speed(t + stepSize), 0, 0, AngularAcceleration(t + stepSize), 0, 0, 0])
            return True
        mbs.SetPreStepUserFunction(PreStep)
    sTip = mbs.AddSensor(SensorMarker(markerNumber=mTip, outputVariableType=exu.OutputVariableType.Position, storeInternal=True))
    mbs.Assemble()
    simulationSettings = exu.SimulationSettings()
    simulationSettings.timeIntegration.endTime = endTime
    simulationSettings.timeIntegration.numberOfSteps = numberOfSteps
    simulationSettings.timeIntegration.generalizedAlpha.spectralRadius = 0.8
    simulationSettings.timeIntegration.verboseMode = 0
    simulationSettings.timeIntegration.computeLoadsJacobian = 2 #the centrifugal and Euler stiffness, the Coriolis matrix
    simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    simulationSettings.solution.file.write = False
    simulationSettings.solution.sensors.writePeriod = endTime/numberOfSteps
    mbs.SolveDynamic(simulationSettings)
    data = mbs.GetSensorStoredData(sTip)
    if model == 'solid':
        return (data[:, 0], data[:, 2])
    angles = np.array([Angle(t) for t in data[:, 0]])
    return (data[:, 0], np.array([-cMath.sin(a)*x + cMath.cos(a)*y for (a, x, y) in zip(angles, data[:, 1], data[:, 2])]))

endTime = 4/3*TS #20 s of Kane et al.
(times, beam) = SpinUp('beam', endTime, 1000)
solid = SpinUp('solid', endTime, 1000)[1]
spinUpError = np.max(np.abs(solid - beam))/np.max(np.abs(beam))
exu.Print('the spin-up beam: the largest tip deflection', np.min(beam)/L, 'L of the beam,', np.min(solid)/L,
          'L of the solid in the rotating frame, error', spinUpError)
#the solid of 10 cells is 1.4 percent stiffer than the beam and deflects 3 percent less (20 cells and 2000 steps: 1.8 percent)
Check(spinUpError < 0.05 and 0.05 < -np.min(solid)/L < 0.065, 'the spin-up beam: the solid against the beam ' + str(spinUpError))

if not testIsActive:
    import matplotlib.pyplot as plt
    plt.figure('spin-up beam')
    plt.plot(times, beam, 'k-', label='ObjectBeamGeometricallyExact2D')
    plt.plot(times, solid, 'r--', label='ObjectSolidFEM in the rotating frame')
    plt.xlabel('time (s)')
    plt.ylabel('tip deflection in the rotating frame (m)')
    plt.legend()
    plt.grid()
    plt.show()

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(5) refused: FrameMotion with the 6 parameters of Centrifugal
SC = exu.SystemContainer()
mbs = SC.AddSystem()
(oBeam, nodes, root, tip) = Beam(mbs)
mbs.AddLoad(LoadDistributed(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=oBeam)), distributedLoadType=exu.DistributedLoadType.FrameMotion,
                            parameters=[0, 0, 0, 0, 0, 1]))
try:
    mbs.Assemble()
    Check(False, 'FrameMotion with 6 parameters is refused')
except Exception as error:
    Check('12 parameters' in str(error), 'the message of 6 parameters: ' + str(error))

exu.Print('solidFEMFrameMotionTest: failed checks =', failed)
result = failed + errorR + errorT + sum(southwellErrors) + spinUpError
exu.Print('solution of solidFEMFrameMotionTest=', result)
exu.sys['testResult'] = result
exu.sys['testTolerance'] = 1e-8 #the eigenvalues and the dense solves of numpy, whose BLAS kernels depend on the CPU: 2e-10
